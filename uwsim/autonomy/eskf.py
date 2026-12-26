"""Hata durumu Kalman filtresi (ESKF) -- IMU tabanlı seyir (M9).

Kaynak: Joan Solà, *Quaternion kinematics for the error-state Kalman
filter* (2017). Kuaterniyonun norm kısıtı yüzünden doğrudan 4 bileşenli bir
durum üzerinde Kalman çalıştırmak tutarsızdır (kovaryans kısıt yönünde
anlamsızlaşır). ESKF, **nominal** durumu doğrusal olmayan biçimde
ilerletir ve yalnızca küçük **hata** durumunu filtreler:

    nominal:  p (3), q (4), v (3), b_g (3), b_a (3)        -> 16
    hata:     δp (3), δθ (3), δv (3), δb_g (3), δb_a (3)   -> 15

Yönelim hatası **gövde çerçevesinde** (yerel) tutulur: `R = R̂·Exp(δθ)`.
Bu seçim ölçüm Jacobian'larını basitleştirir ve jiro bias'ıyla doğal
biçimde eşleşir.

**Neden bu, bir tamamlayıcı filtreden iyi.** Tamamlayıcı filtre kerteriz
ve yönelimi verir ama konum hatasının **ne kadar** olduğunu söylemez.
Yarışmada görev kararı konum belirsizliğine bağlıdır: hedefe gidip
gitmeye karar vermek için "nerede olduğumu ±2 m biliyorum" demek gerekir.
Kovaryans bu yüzden zorunludur -- ve kovaryansın doğru olduğunu iddia
edebilmek için NEES/NIS tutarlılık testi zorunludur (T29).

**Gözlemlenebilirlik dürüstlüğü.** Bu filtre her şeyi kestiremez ve
kestiremediğini saklamaz:

* Jiro bias'ı yalnızca **manevrada** gözlemlenebilir; hareketsiz araçta
  yaw bias'ı ile kerteriz hatası ayrışmaz (T31 bunu hem olumlu hem
  olumsuz yönde iddia eder).
* İvmeölçer bias'ının yatay bileşenleri roll/pitch ile karışır; yerçekimi
  referansı ikisini tam ayırmaz.
* DVL dip kilidi yoksa yatay konum **sürüklenir** ve kovaryans büyür;
  filtre bunu bastırmaz, raporlar (T30).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from uwsim.core.frames import quat_multiply, quat_normalize, rotation_matrix, skew

#: Hata durumu dilimleri.
IDX_P = slice(0, 3)
IDX_THETA = slice(3, 6)
IDX_V = slice(6, 9)
IDX_BG = slice(9, 12)
IDX_BA = slice(12, 15)
#: Manyetometre hard-iron sapması; yalnızca `estimate_mag_bias` açıkken.
IDX_BM = slice(15, 18)
N_ERROR = 15
#: Hard-iron kestirimi açıkken hata durumu boyu.
N_ERROR_MAG = 18


def idx_current(config) -> slice:
    """Yatay akıntı durumunun dilimi; akıntı kestirilmiyorsa boş dilim.

    Akıntı **en sona** eklenir ki `IDX_BM`nin sabit indisleri kaymasın:
    bir durum eklemek yüzünden kayıt sütunlarının yeri değişirse eski
    bütün ölçümler sessizce başka bir şeyi gösterir.
    """
    if not getattr(config, "estimate_current", False):
        return slice(0, 0)
    n = config.n_error
    return slice(n - 2, n)


ERROR_NAMES = (
    "dp_x",
    "dp_y",
    "dp_z",
    "dtheta_x",
    "dtheta_y",
    "dtheta_z",
    "dv_x",
    "dv_y",
    "dv_z",
    "dbg_x",
    "dbg_y",
    "dbg_z",
    "dba_x",
    "dba_y",
    "dba_z",
)


def exp_so3(theta) -> np.ndarray:
    """`Exp: so(3) -> SO(3)`, Rodrigues formülü.

    Küçük açıda Taylor'a düşer; `sin(φ)/φ` ifadesini doğrudan hesaplamak
    `φ -> 0`'da 0/0 verir.
    """
    t = np.asarray(theta, dtype=float).reshape(3)
    angle = float(np.linalg.norm(t))
    k = skew(t)
    if angle < 1e-8:
        return np.eye(3) + k + 0.5 * (k @ k)
    return (
        np.eye(3)
        + (np.sin(angle) / angle) * k
        + ((1.0 - np.cos(angle)) / (angle * angle)) * (k @ k)
    )


def tangent_basis(unit) -> np.ndarray:
    """Birim vektöre dik, ortonormal `(2, 3)` teğet taban.

    Yön vektörü ölçümlerini (manyetometre, yerçekimi) 2 boyutlu ele almak
    için gerekir. Taban seçimi keyfidir; NIS ve güncelleme sonucu seçimden
    bağımsızdır, çünkü izdüşüm uzayı aynıdır.
    """
    u = np.asarray(unit, dtype=float).reshape(3)
    norm = np.linalg.norm(u)
    if norm <= 0.0:
        raise ValueError("birim vektör sıfır olamaz")
    u = u / norm
    # En küçük bileşenli eksen, u'ya en dik olanıdır: sayısal olarak güvenli.
    seed = np.zeros(3)
    seed[int(np.argmin(np.abs(u)))] = 1.0
    t1 = np.cross(u, seed)
    t1 /= np.linalg.norm(t1)
    t2 = np.cross(u, t1)
    return np.vstack([t1, t2])


def quat_from_rotvec(theta) -> np.ndarray:
    """Döndürme vektöründen birim kuaterniyon `[w, x, y, z]`."""
    t = np.asarray(theta, dtype=float).reshape(3)
    angle = float(np.linalg.norm(t))
    if angle < 1e-12:
        return np.array([1.0, 0.5 * t[0], 0.5 * t[1], 0.5 * t[2]])
    axis = t / angle
    half = 0.5 * angle
    return np.concatenate([[np.cos(half)], np.sin(half) * axis])


@dataclass
class EskfConfig:
    """Gürültü yoğunlukları ve başlangıç belirsizlikleri.

    Yoğunluklar **beyan edilen** sensör gürültüsünden gelmelidir, uydurma
    ayar sayılarından değil: T29, beyan kasten bozulunca testin
    **başarısız olmasını** şart koşar. Yani bu alanlar sensör
    konfigürasyonuyla tutarlı tutulmak zorundadır.

    Attributes:
        gyro_density: Jiro açısal hız gürültü yoğunluğu (rad/s/√Hz).
        accel_density: İvmeölçer gürültü yoğunluğu (m/s²/√Hz).
        gyro_bias_density: Jiro bias rastgele yürüyüşü (rad/s²/√Hz).
        accel_bias_density: İvmeölçer bias rastgele yürüyüşü (m/s³/√Hz).
        p0_*: Başlangıç kovaryansının köşegen blokları (standart sapma).
        gravity: Yerçekimi büyüklüğü (m/s²); NED'de `g_n = [0, 0, +g]`.
        estimate_mag_bias: Manyetometre hard-iron sapmasını **duruma
            ekler** (15 -> 18 durum). Kapalıyken filtre birebir eski
            davranışı sürdürür; T29'un bütün ölçümleri o yola ait.
            Açıkken manyetometre güncellemesi normalize **edilmez**
            (3 serbestlik derecesi): vektörün boyu artık bilgi taşıyor,
            çünkü sapma tam olarak boyu bozan şeydir (karar 211).
        p0_mag_bias: Hard-iron başlangıç belirsizliği, alanla **aynı
            birimde** (nT). Karar 128'in birim tuzağı burada da geçerli.
        mag_bias_density: Hard-iron rastgele yürüyüşü (birim/√s).
            Sıcaklıkla ve itici akımıyla yavaş değişir.
        estimate_current: **Yatay akıntıyı duruma ekler** (+2 durum, en
            sonda). Gerekçesi modele dayalı ölü hesabın temel sorunu:
            `velocity_from_thrust` **suya göre** hız verir, yere göre
            değil, ve aradaki fark akıntıdır. Akıntı durum değilse model
            ölçümü sistematik olarak yanlıştır (0,3 m/s akıntı 10
            dakikada 180 m). DFKI FlatFish (arXiv:1805.08011) tam bunu
            yapıyor: iki yatay akıntı durumu, birinci mertebeden
            Gauss-Markov.

            **Gözlenebilirlik uyarısı.** Yalnız suya göre hız
            ölçülürken akıntı **gözlenemez**: akıntı hızı ile SINS hız
            hatası eşleşiktir. Çözülebilmesi için yere göre ikinci bir
            kaynak gerekir -- bizde optik akış (`akis.ground`) ya da
            şamandıra konumu. DFKI'nin kendi cümlesi: ADCP yokken akıntı
            model hızı ile DVL hızı **farkından** kestiriliyor.
        current_tau: Akıntının Gauss-Markov zaman sabiti (s). DFKI
            akıntı için ~1 saat (3600 s), sapma için ~yarım saat
            veriyor; NPS SANS III de "saatler mertebesinde" diyor.
        current_sigma: Akıntının kararlı hâl σ'sı (m/s). Süreç gürültüsü
            bundan ve `current_tau`dan türetilir: `2σ²/τ` yoğunluğu,
            yani durum rastgele yürüyüşe kaçmaz, sınırlı kalır.
        p0_current: Akıntının başlangıç belirsizliği (m/s).
    """

    gyro_density: float = 2.0e-4
    accel_density: float = 2.0e-3
    gyro_bias_density: float = 1.0e-5
    accel_bias_density: float = 1.0e-4
    p0_position: float = 1.0
    p0_attitude: float = np.deg2rad(5.0)
    p0_velocity: float = 0.1
    p0_gyro_bias: float = np.deg2rad(0.5)
    p0_accel_bias: float = 0.02
    gravity: float = 9.81
    estimate_mag_bias: bool = False
    p0_mag_bias: float = 500.0
    mag_bias_density: float = 1.0
    estimate_current: bool = False
    current_tau: float = 3600.0
    current_sigma: float = 0.25
    p0_current: float = 0.3

    @property
    def n_error(self) -> int:
        """Hata durumu boyu: 15; hard-iron +3, yatay akıntı +2."""
        n = N_ERROR_MAG if self.estimate_mag_bias else N_ERROR
        return n + 2 if self.estimate_current else n

    def initial_covariance(self) -> np.ndarray:
        d = np.concatenate(
            [
                np.full(3, self.p0_position**2),
                np.full(3, self.p0_attitude**2),
                np.full(3, self.p0_velocity**2),
                np.full(3, self.p0_gyro_bias**2),
                np.full(3, self.p0_accel_bias**2),
            ]
        )
        if self.estimate_mag_bias:
            d = np.concatenate([d, np.full(3, self.p0_mag_bias**2)])
        if self.estimate_current:
            d = np.concatenate([d, np.full(2, self.p0_current**2)])
        return np.diag(d)

    def process_noise(self, dt: float) -> np.ndarray:
        """Ayrık süreç gürültüsü `Q`.

        Beyaz gürültü `σ²·dt`, rastgele yürüyüş de `σ²·dt` ile ölçeklenir
        (Solà, ayrık biçim). `dt` ile ölçeklenmeyi atlamak, farklı IMU
        hızlarında farklı güven veren bir filtre demektir -- karar 59'un
        (`σ_sample = σ_c/√Δt`) kovaryans tarafı.
        """
        d = np.concatenate(
            [
                np.zeros(3),
                np.full(3, self.gyro_density**2 * dt),
                np.full(3, self.accel_density**2 * dt),
                np.full(3, self.gyro_bias_density**2 * dt),
                np.full(3, self.accel_bias_density**2 * dt),
            ]
        )
        if self.estimate_mag_bias:
            d = np.concatenate([d, np.full(3, self.mag_bias_density**2 * dt)])
        if self.estimate_current:
            # Gauss-Markov süreç gürültüsü: kararlı hâl σ'sı korunur.
            # `σ²·dt` yazmak rastgele yürüyüş olurdu ve akıntı sınırsız
            # büyürdü; `2σ²dt/τ` sönüm terimiyle birlikte varyansı
            # `σ²`de tutar (`velocity_aid`in bias ayrıklaştırmasıyla
            # aynı aile).
            q_c = 2.0 * self.current_sigma**2 * dt / self.current_tau
            d = np.concatenate([d, np.full(2, q_c)])
        return np.diag(d)


@dataclass
class NominalState:
    """ESKF'nin nominal (doğrusal olmayan) durumu."""

    p_n: np.ndarray = field(default_factory=lambda: np.zeros(3))
    q: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    v_n: np.ndarray = field(default_factory=lambda: np.zeros(3))
    b_g: np.ndarray = field(default_factory=lambda: np.zeros(3))
    b_a: np.ndarray = field(default_factory=lambda: np.zeros(3))
    #: Manyetometre hard-iron sapması (alanla aynı birimde). Yalnızca
    #: `estimate_mag_bias` açıkken güncellenir.
    b_m: np.ndarray = field(default_factory=lambda: np.zeros(3))
    #: Yatay akıntı (NED x-y, m/s). Yalnızca `estimate_current` açıkken
    #: güncellenir. Dikey akıntı kestirilmiyor (DFKI de kestirmiyor).
    c_n: np.ndarray = field(default_factory=lambda: np.zeros(2))

    def copy(self) -> NominalState:
        return NominalState(
            self.p_n.copy(),
            self.q.copy(),
            self.v_n.copy(),
            self.b_g.copy(),
            self.b_a.copy(),
            self.b_m.copy(),
            self.c_n.copy(),
        )

    @property
    def rotation(self) -> np.ndarray:
        return rotation_matrix(self.q)

    @property
    def v_b(self) -> np.ndarray:
        """Gövde çerçevesinde hız."""
        return self.rotation.T @ self.v_n


@dataclass
class UpdateReport:
    """Bir ölçüm güncellemesinin raporu.

    Attributes:
        name: Ölçüm kanalı.
        innovation: `z − h(x̂)`.
        nis: Normalized Innovation Squared, `rᵀS⁻¹r`.
        dof: Serbestlik derecesi (`len(innovation)`).
        accepted: Kapı testinden geçti mi.
    """

    name: str
    innovation: np.ndarray
    nis: float
    dof: int
    accepted: bool = True


class Eskf:
    """IMU tabanlı hata durumu Kalman filtresi.

    Kullanım (dış döngüde, `DirectEstimator` yerine):

        eskf.propagate(gyro, accel, dt)
        eskf.update_depth(z, sigma)
        eskf.update_dvl(v_b, sigma)
        estimate = eskf.state_estimate(t)
    """

    def __init__(self, config: EskfConfig | None = None, nominal: NominalState | None = None):
        self.config = config or EskfConfig()
        self.nominal = (nominal or NominalState()).copy()
        self._nominal0 = self.nominal.copy()
        self.p = self.config.initial_covariance()
        self.reports: list[UpdateReport] = []
        self.n_propagate = 0
        self.n_update = 0
        #: Kanal başına kapıda reddedilen güncelleme sayısı. **Raporlanmak
        #: zorundadır:** her DVL güncellemesini reddeden bir filtre,
        #: kanallarda DVL'si hiç olmayan bir filtreyle birebir aynı
        #: görünüyordu (karar 201). Sayaç olmadan kusur sessiz kalıyor.
        self.n_rejected: dict[str, int] = {}

    def reset(self, nominal: NominalState | None = None) -> None:
        """Determinizm için: koşu başında çağrılır (karar 73 ile aynı gerekçe)."""
        self.nominal = (nominal or self._nominal0).copy()
        if nominal is not None:
            self._nominal0 = self.nominal.copy()
        self.p = self.config.initial_covariance()
        self.reports = []
        self.n_propagate = 0
        self.n_update = 0
        self.n_rejected = {}

    @property
    def gravity_n(self) -> np.ndarray:
        """NED'de yerçekimi: `z` aşağı olduğundan **pozitif** z bileşeni."""
        return np.array([0.0, 0.0, self.config.gravity])

    # --- ilerletme ---------------------------------------------------------

    def propagate(self, gyro, accel, dt: float) -> None:
        """IMU ölçümüyle nominal durumu ve kovaryansı ilerletir.

        Nominal kinematik:

            ω = ω_ölçülen − b_g
            a_n = R(q)·(a_ölçülen − b_a) + g_n
            q ← q ⊗ Exp(ω·dt),   v ← v + a_n·dt,   p ← p + v·dt + ½a_n·dt²

        İvmeölçer **özgül kuvvet** ölçer (karar 57); yerçekimi bu yüzden
        eklenir, çıkarılmaz. İşareti ters çevirmek, hareketsiz araçta
        2g'lik bir ivme kestirmek demektir.
        """
        if dt <= 0.0:
            raise ValueError("dt pozitif olmalı")
        w = np.asarray(gyro, dtype=float).reshape(3) - self.nominal.b_g
        a_b = np.asarray(accel, dtype=float).reshape(3) - self.nominal.b_a
        rot = self.nominal.rotation
        a_n = rot @ a_b + self.gravity_n

        self.nominal.p_n = self.nominal.p_n + self.nominal.v_n * dt + 0.5 * a_n * dt * dt
        self.nominal.v_n = self.nominal.v_n + a_n * dt
        self.nominal.q = quat_normalize(quat_multiply(self.nominal.q, quat_from_rotvec(w * dt)))

        # Hata durumu geçiş matrisi (Solà, yerel yönelim hatası).
        f = np.eye(self.config.n_error)
        f[IDX_P, IDX_V] = np.eye(3) * dt
        f[IDX_THETA, IDX_THETA] = exp_so3(-w * dt)
        f[IDX_THETA, IDX_BG] = -np.eye(3) * dt
        f[IDX_V, IDX_THETA] = -rot @ skew(a_b) * dt
        f[IDX_V, IDX_BA] = -rot * dt
        idx_c = idx_current(self.config)
        if idx_c.stop > idx_c.start:
            # Akıntı birinci mertebeden sönümlü: `c ← exp(−dt/τ)·c`.
            # Nominal de sönmek zorunda, yoksa kovaryans sönerken
            # kestirim sabit kalır ve ikisi ayrışır.
            decay = float(np.exp(-dt / self.config.current_tau))
            self.nominal.c_n = decay * self.nominal.c_n
            f[idx_c, idx_c] = np.eye(2) * decay

        self.p = f @ self.p @ f.T + self.config.process_noise(dt)
        self.p = 0.5 * (self.p + self.p.T)
        self.n_propagate += 1

    # --- genel güncelleme --------------------------------------------------

    def _update(self, name, innovation, h, r_cov, gate: float | None) -> UpdateReport:
        """Tek bir Kalman güncellemesi, NIS kapısıyla.

        Kapı (`gate`, χ² eşiği) aykırı ölçümü **reddeder**. Reddetme
        sessiz değildir: rapor `accepted=False` ile kaydedilir. Aykırıları
        sessizce yutmak, filtre tutarlılığını ölçmeyi imkânsız kılar.
        """
        y = np.atleast_1d(np.asarray(innovation, dtype=float))
        h = np.atleast_2d(np.asarray(h, dtype=float))
        r_cov = np.atleast_2d(np.asarray(r_cov, dtype=float))
        s = h @ self.p @ h.T + r_cov
        nis = float(y @ np.linalg.solve(s, y))
        report = UpdateReport(name=name, innovation=y, nis=nis, dof=y.size)

        if gate is not None and nis > gate:
            report.accepted = False
            self.reports.append(report)
            self.n_rejected[name] = self.n_rejected.get(name, 0) + 1
            return report

        k = self.p @ h.T @ np.linalg.inv(s)
        delta = k @ y
        # Joseph biçimi: simetri ve pozitif tanımlılık sayısal olarak korunur.
        a = np.eye(self.config.n_error) - k @ h
        self.p = a @ self.p @ a.T + k @ r_cov @ k.T
        self.p = 0.5 * (self.p + self.p.T)
        self._inject(delta)
        self.reports.append(report)
        self.n_update += 1
        return report

    def inflate(self, index, sigma: float) -> None:
        """Bir durum bloğunun kovaryansını büyütür: `P[i,i] += σ²`.

        **Neden gerekli.** Filtre bir ölçümden uzun süre yoksun kalınca
        gerçek hata, sürecin gürültü modelinin öngördüğünden hızlı
        büyür: modellenmemiş dinamik, eğim kuplajı ve ölçek hatası
        `process_noise`'ta yoktur. Sonuç, ölçüm geri geldiğinde artığın
        beyan edilen `S`'e göre devasa görünmesi ve NIS kapısının
        **tam da sürüklenmeyi düzeltecek ölçümü** atmasıdır. Ölçüldü:
        kamera kilidi kesilip döndüğünde hız kanalının %49'u, GNSS'in
        %83'ü reddediliyordu; kapıyı tamamen kapatmak hatayı 7087 m'den
        721 m'ye düşürüyordu.

        Kapıyı kapatmak **çözüm değil** -- o zaman gerçek aykırı değerler
        de girer. Doğru olan filtreye "o boşlukta ne kadar kötüleştiğini
        bilmiyordun" demektir: belirsizliği boşluk kadar büyüt, kapı da
        kendiliğinden geçsin. Bu bir iyileştirme değil, beyanın
        düzeltilmesidir (karar 202'nin aynı ailesi).
        """
        if sigma <= 0.0:
            return
        if isinstance(index, slice):
            idx = np.arange(*index.indices(self.p.shape[0]))
        else:
            idx = np.atleast_1d(np.asarray(index, dtype=int)).reshape(-1)
        self.p[idx, idx] += float(sigma) ** 2
        self.p = 0.5 * (self.p + self.p.T)

    def _inject(self, delta: np.ndarray) -> None:
        """Hata durumunu nominale enjekte eder ve sıfırlar.

        Yönelim **sağdan** çarpılır (`q ← q ⊗ Exp(δθ)`), çünkü hata gövde
        çerçevesinde tanımlandı. Soldan çarpmak NED çerçevesinde bir hata
        varsaymak olur ve ölçüm Jacobian'larıyla tutarsız kalır.
        """
        self.nominal.p_n = self.nominal.p_n + delta[IDX_P]
        self.nominal.v_n = self.nominal.v_n + delta[IDX_V]
        self.nominal.b_g = self.nominal.b_g + delta[IDX_BG]
        self.nominal.b_a = self.nominal.b_a + delta[IDX_BA]
        if self.config.estimate_mag_bias:
            self.nominal.b_m = self.nominal.b_m + delta[IDX_BM]
        idx_c = idx_current(self.config)
        if idx_c.stop > idx_c.start:
            self.nominal.c_n = self.nominal.c_n + delta[idx_c]
        self.nominal.q = quat_normalize(
            quat_multiply(self.nominal.q, quat_from_rotvec(delta[IDX_THETA]))
        )

    # --- ölçümler ---------------------------------------------------------

    def update_depth(self, depth: float, sigma: float, gate: float | None = 25.0):
        """Basınç sensörü: `z = p_n[2]`."""
        h = np.zeros((1, self.config.n_error))
        h[0, 2] = 1.0
        return self._update("depth", [float(depth) - self.nominal.p_n[2]], h, [[sigma**2]], gate)

    def update_dvl(self, v_b, sigma, gate: float | None = 30.0, name: str = "dvl"):
        """DVL yer referanslı hız: `v_b = Rᵀ·v_n`.

        Jacobian. Yerel yönelim hatasıyla `R = R̂·Exp(δθ)` olduğundan

            Rᵀ v_n ≈ R̂ᵀv_n + [R̂ᵀv_n]×·δθ

        yani `H_δθ = [R̂ᵀ v_n]×` ve `H_δv = R̂ᵀ`. Yönelim terimini atlamak
        DVL'nin yönelimi düzeltme kabiliyetini yok eder -- hareket hâlinde
        DVL, kerteriz hatasını **görür**.

        `name` red sayacını ayırmak içindir: aynı Jacobian'ı kullanan
        farklı kaynaklar (gerçek DVL, görsel yardım, model tabanlı
        sözde-ölçüm) tek sayaçta toplanırsa hangisinin reddedildiği
        görünmez -- karar 201'in aynı gerekçesi.
        """
        rot = self.nominal.rotation
        predicted = rot.T @ self.nominal.v_n
        h = np.zeros((3, self.config.n_error))
        h[:, IDX_THETA] = skew(predicted)
        h[:, IDX_V] = rot.T
        sig = np.atleast_1d(np.asarray(sigma, dtype=float))
        r_cov = np.diag(np.full(3, sig[0] ** 2) if sig.size == 1 else sig**2)
        return self._update(name, np.asarray(v_b, dtype=float) - predicted, h, r_cov, gate)

    def update_water_velocity(self, v_b_water, sigma, gate: float | None = 30.0, name="model"):
        """**Suya göre** hız: `v_b_water = Rᵀ·(v_n − c_n)`.

        `update_dvl`den tek farkı akıntı terimi, ama o fark mimaridir.
        `velocity_from_thrust` aracın kendi modelinden hız üretir ve o
        hız **suya göredir**; onu yere göre hızmış gibi filtreye vermek,
        akıntıyı sessizce sıfır varsaymaktır. 0,3 m/s'lik bir akıntı
        10 dakikada 180 m eder -- yani varsayımın bedeli varış
        yarıçapının 45 katı.

        Jacobian, `update_dvl`in aynısı artı akıntı sütunları:

            H_δθ = [R̂ᵀ(v_n − c_n)]×,  H_δv = R̂ᵀ,  H_δc = −R̂ᵀ[:, 0:2]

        Akıntı yalnız yatay kestirildiği için son blok `Rᵀ`nin ilk iki
        **sütunu**dur, satırı değil: dikey akıntı durumda yok.

        **Akıntı durumu kapalıysa bu, `update_dvl`e indirger** ve o
        durumda model ölçümü akıntıyı yok sayar. Bu bilinçli: eski
        koşuların davranışı değişmesin (karar 211'in aynı kalıbı).
        """
        rot = self.nominal.rotation
        idx_c = idx_current(self.config)
        v_rel = self.nominal.v_n.copy()
        if idx_c.stop > idx_c.start:
            v_rel[0:2] = v_rel[0:2] - self.nominal.c_n
        predicted = rot.T @ v_rel
        h = np.zeros((3, self.config.n_error))
        h[:, IDX_THETA] = skew(predicted)
        h[:, IDX_V] = rot.T
        if idx_c.stop > idx_c.start:
            h[:, idx_c] = -rot.T[:, 0:2]
        sig = np.atleast_1d(np.asarray(sigma, dtype=float))
        r_cov = np.diag(np.full(3, sig[0] ** 2) if sig.size == 1 else sig**2)
        return self._update(name, np.asarray(v_b_water, dtype=float) - predicted, h, r_cov, gate)

    def update_magnetometer(self, field_b, field_n, sigma, gate: float | None = 20.0):
        """Manyetometre: `m_b = Rᵀ·m_n`. Yalnızca yönelimi düzeltir.

        Ham alan vektörü kullanılır, kerteriz **değil** (karar 91): eğim
        telafisi kestirimcinin işidir ve burada Jacobian üzerinden doğal
        olarak yapılır.

        **Ölçüm iki serbestlik derecelidir, üç değil.** Vektörün boyu
        bilgi taşımaz (hard iron boyu bozar), o yüzden hem ölçüm hem
        öngörü birim vektöre indirgenir. Birim küre üzerindeki bir nokta
        iki serbestlik derecesine sahiptir; ayrıca `H = [m̂]×` matrisinin
        sıfır uzayı tam olarak `m̂`dir, yani radyal yönde hiç bilgi yoktur.

        Üç bileşeni olduğu gibi vermek NIS'i bozar: normalize edilmiş iki
        vektör arasındaki yenilik neredeyse tamamen teğetseldir, radyal
        bileşen ~0 kalır ama `S` orada `R` kadar belirsizlik bekler.
        Ölçüm: NIS ortalaması dof 3 beklenirken **2.02** çıkıyordu ve
        filtre "karamsar" damgası alıyordu. Çözüm, yeniliği teğet düzleme
        izdüşürmek ve ölçümü açıkça 2 boyutlu ilan etmek.
        """
        rot = self.nominal.rotation
        reference = np.asarray(field_n, dtype=float).reshape(3)
        measured = np.asarray(field_b, dtype=float).reshape(3)
        ref_norm = np.linalg.norm(reference)
        meas_norm = np.linalg.norm(measured)
        if ref_norm <= 0.0 or meas_norm <= 0.0:
            raise ValueError("manyetik alan vektörü sıfır olamaz")
        predicted = rot.T @ (reference / ref_norm)
        unit = measured / meas_norm

        # Birim vektördeki açısal gürültü: σ/|m|. Gerçek bir manyetometrede
        # bu oran 1e-3 mertebesindedir (47 µT alanda ~50 nT gürültü).
        # 1e-5'in altı hiçbir cihazda görülmez ve **daima birim hatasıdır**:
        # alan vektörü "tutarlı herhangi bir birimde" kabul edildiği için
        # (nT ya da T) σ'yı yanlış birimde vermek kolaydır. Ölçüm: nT
        # cinsinden bir alana tesla cinsinden σ verdiğimde oran 1e-11 oldu,
        # güncelleme katı bir kısıta dönüştü, kovaryans tekilleşti ve NEES
        # 6e8'e çıktı. Filtre doğru davranıyordu; konfigürasyon yanlıştı.
        # Sessizce aşırı güvenen bir filtre yerine burada durulur.
        sig_check = np.atleast_1d(np.asarray(sigma, dtype=float))
        ratio = float(np.mean(sig_check))
        if ratio < 1e-5:
            raise ValueError(
                f"manyetometre açısal gürültüsü σ/|m| = {ratio:.3e}, 1e-5'ten küçük. "
                f"Gerçek bir cihazda bu oran ~1e-3'tür; bu değer neredeyse kesin bir "
                f"**birim hatasıdır** (alan nT, σ tesla cinsinden verilmiş olabilir). "
                f"Devam etmek kovaryansı tekilleştirir ve filtre aşırı güvenir."
            )

        if self.config.estimate_mag_bias:
            return self._update_magnetometer_with_bias(
                measured, reference, sig_check, gate, meas_norm
            )

        basis = tangent_basis(predicted)  # (2, 3)
        h = np.zeros((2, self.config.n_error))
        h[:, IDX_THETA] = basis @ skew(predicted)
        variance = (sig_check[0] ** 2) if sig_check.size == 1 else float(np.mean(sig_check**2))
        r_cov = np.eye(2) * variance
        innovation = basis @ (unit - predicted)
        return self._update("mag", innovation, h, r_cov, gate)

    def _update_magnetometer_with_bias(self, measured, reference, sigma, gate, meas_norm):
        """Hard-iron duruma dahilken manyetometre: `m_b = Rᵀ·m_n + b_m`.

        **Normalize edilmez ve ölçüm 3 serbestlik derecelidir.** Karar 91
        ölçümü 2 dof ilan etmişti, çünkü vektörün boyu yönelim hakkında
        bilgi taşımıyor. Sapma duruma girdiğinde durum değişiyor: boyu
        bozan şey **tam olarak** sapmadır, dolayısıyla boy artık `b_m`
        hakkında bilgi taşır. 2 dof'ta kalmak, sapmanın gözlemlenebilir
        olduğu yönü atmak olurdu.

        Gözlemlenebilirlik dönmeye bağlıdır: araç yöneldikçe `Rᵀ·m_n` bir
        koni tarar, `b_m` ise gövdede sabit kalır. Hiç dönmeyen bir araçta
        ikisi ayrıştırılamaz ve kovaryans büyümeye devam eder -- filtre
        bunu kendisi söyler, varsayım gerekmez.

        σ burada **alanın birimindedir** (nT), 2 dof yolundaki `σ/|m|`
        değil: orada ölçüm birim vektöre indirgendiği için σ da
        ölçeklenmek zorundaydı. İki yolun aynı σ'yı almasını sağlamak
        için 1'in altındaki değerler alan birimine geri ölçeklenir;
        gerçek bir manyetometrede nT cinsinden σ daima 1'in üstündedir.
        """
        rot = self.nominal.rotation
        rotated = rot.T @ np.asarray(reference, dtype=float).reshape(3)
        predicted = rotated + self.nominal.b_m
        h = np.zeros((3, self.config.n_error))
        h[:, IDX_THETA] = skew(rotated)
        h[:, IDX_BM] = np.eye(3)
        sig = np.atleast_1d(np.asarray(sigma, dtype=float))
        if float(np.max(sig)) < 1.0:
            sig = sig * float(meas_norm)
        r_cov = np.diag(np.full(3, sig[0] ** 2) if sig.size == 1 else sig**2)
        innovation = np.asarray(measured, dtype=float).reshape(3) - predicted
        return self._update("mag", innovation, h, r_cov, gate)

    def update_gnss(self, p_xy, sigma, gate: float | None = 25.0, name: str = "gnss"):
        """Yatay konum güncellemesi. Dikey bileşen **yok** (karar 90).

        `name` yalnızca raporlama içindir (hangi kanalın kaç güncellemesi
        reddedildi): yüzey şamandırası da aynı büyüklüğü ölçer ve aynı
        `H`yi kullanır, ama reddedilenleri GNSS'inkiyle aynı kovaya
        yazmak iki bağımsız kaynağı tek kaynak gibi gösterirdi.
        """
        h = np.zeros((2, self.config.n_error))
        h[0, 0] = 1.0
        h[1, 1] = 1.0
        sig = np.atleast_1d(np.asarray(sigma, dtype=float))
        r_cov = np.diag(np.full(2, sig[0] ** 2) if sig.size == 1 else sig[:2] ** 2)
        innovation = np.asarray(p_xy, dtype=float)[:2] - self.nominal.p_n[:2]
        return self._update(name, innovation, h, r_cov, gate)

    def update_zero_velocity(self, sigma: float = 0.01, gate: float | None = None):
        """Sıfır hız güncellemesi (ZUPT): araç durduğu **bilindiğinde**.

        Hareketsizken DVL dip kilidi kaybolabilir ve konum sürüklenir.
        Aracın durduğunu bağımsız olarak bilmek (ör. itki sıfır ve jiro
        sessiz) bir ölçüm değeri taşır. **Kötüye kullanılması kolaydır**:
        araç aslında hareket ederken uygulanırsa filtre tutarsızlaşır, o
        yüzden çağıran koşulu kanıtlamak zorundadır.
        """
        h = np.zeros((3, self.config.n_error))
        h[:, IDX_V] = np.eye(3)
        return self._update("zupt", -self.nominal.v_n, h, np.eye(3) * sigma**2, gate)

    # --- çıktılar ----------------------------------------------------------

    def sigma(self) -> np.ndarray:
        """Hata durumunun standart sapmaları (15, ya da 18)."""
        return np.sqrt(np.clip(np.diag(self.p), 0.0, None))

    def position_sigma(self) -> np.ndarray:
        return self.sigma()[IDX_P]

    def nees(self, true_p_n, true_q, true_v_n, true_b_g=None, true_b_a=None) -> float:
        """Normalized Estimation Error Squared -- **gerçek durum gerekir**.

        Yalnızca doğrulama içindir (T29); otonomi bunu çağırmaz, çünkü
        gerçek durumu görmez (T16). Yönelim hatası `Log(R̂ᵀR)` ile gövde
        çerçevesinde alınır -- enjeksiyonla aynı parametrizasyon.
        """
        from uwsim.core.frames import quat_multiply as qm

        error = np.zeros(self.config.n_error)
        error[IDX_P] = np.asarray(true_p_n, dtype=float) - self.nominal.p_n
        error[IDX_V] = np.asarray(true_v_n, dtype=float) - self.nominal.v_n
        q_hat = self.nominal.q
        q_err = qm(np.array([q_hat[0], -q_hat[1], -q_hat[2], -q_hat[3]]), true_q)
        error[IDX_THETA] = log_so3_from_quat(q_err)
        if true_b_g is not None:
            error[IDX_BG] = np.asarray(true_b_g, dtype=float) - self.nominal.b_g
        if true_b_a is not None:
            error[IDX_BA] = np.asarray(true_b_a, dtype=float) - self.nominal.b_a

        used = list(range(9))
        if true_b_g is not None:
            used += list(range(9, 12))
        if true_b_a is not None:
            used += list(range(12, 15))
        idx = np.array(used)
        return mahalanobis_squared(error[idx], self.p[np.ix_(idx, idx)])

    def reports_of(self, name: str) -> list[UpdateReport]:
        return [r for r in self.reports if r.name == name]


def mahalanobis_squared(error, cov) -> float:
    """`eᵀ P⁻¹ e`, **korelasyon biçimi** üzerinden hesaplanır.

    Doğrudan `np.linalg.solve(P, e)` çağırmak bu problemde çalışmaz.
    Kovaryansın birim aralığı çok geniş: yatay konumda σ = 0.5 m, pitch
    hatasında σ = 1.5e-4 rad. Yalnızca köşegenden gelen koşul sayısı
    `(0.5/1.5e-4)² ≈ 1.1e7`; ilintilerle birlikte 1e12'yi aşıyor ve çift
    duyarlıkta ters alma anlamsızlaşıyor.

    Ölçüm: ilk yazımda NEES'in **medyanı** 15.2 (serbestlik derecesinin
    tam kendisi, yani filtre doğru) ama ortalaması 1.3e3, tepe değeri
    6.4e8 çıkıyordu. Tutarlı bir filtre, sayısal bir kusur yüzünden
    "iyimser" damgası alıyordu.

    Çözüm, ölçekten arındırmak: `P = D·C·D` (D köşegen standart
    sapmalar, C ilinti matrisi) yazıp

        eᵀP⁻¹e = (D⁻¹e)ᵀ·C⁻¹·(D⁻¹e)

    hesaplamak. `C`nin köşegeni 1 olduğundan koşul sayısı yalnızca
    ilintilerden gelir ve Cholesky güvenlidir.
    """
    e = np.asarray(error, dtype=float).reshape(-1)
    p = np.asarray(cov, dtype=float)
    p = 0.5 * (p + p.T)
    d = np.sqrt(np.clip(np.diag(p), 1e-300, None))
    scaled = e / d
    corr = p / np.outer(d, d)
    # Köşegeni tam 1 yap: yuvarlama hatası Cholesky'yi düşürebilir.
    np.fill_diagonal(corr, 1.0)
    try:
        chol = np.linalg.cholesky(corr)
    except np.linalg.LinAlgError:  # pragma: no cover - teorik olarak olmamalı
        jitter = 1e-12 * np.eye(corr.shape[0])
        chol = np.linalg.cholesky(corr + jitter)
    y = np.linalg.solve(chol, scaled)
    return float(y @ y)


def log_so3_from_quat(q) -> np.ndarray:
    """Kuaterniyondan döndürme vektörü (`Log: SO(3) -> so(3)`)."""
    q = quat_normalize(q)
    w = float(np.clip(q[0], -1.0, 1.0))
    vec = np.asarray(q[1:4], dtype=float)
    norm = float(np.linalg.norm(vec))
    if norm < 1e-12:
        return 2.0 * vec
    angle = 2.0 * np.arctan2(norm, w)
    if angle > np.pi:
        angle -= 2.0 * np.pi
    return (angle / norm) * vec
