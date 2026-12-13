"""Dalga alanı: Airy doğrusal dalga teorisi, düzenli ve düzensiz (M12).

**Neden gerekli.** HANDOVER §6 madde 6 bunu "ölçülen en önemli eksik"
olarak işaretledi ve gerekçe yörüngesel itme değil, **derinlik ölçümü**:
yüzeye çıkış eşiği 0.35 m ve basınç dalgalanması okumayı eşiğin
%40-70'i kadar salıyor. Puanın 70'i (2 x 20 kare yüzeyi + 30 varış) o
karara bağlı. Ayrıca "dalga sadece yüzeyde" **yanlıştır**: periyot
uzadıkça derine işler (6 s periyotta 5 m'de yörüngesel hız seyir
hızının %25.7'si, 3 s'de %5.6).

**Model.** Airy (birinci mertebe) dalga, sonlu su derinliğinde. z NED'de
aşağı pozitif, ortalama su seviyesi z = 0, su derinliği `d`:

    theta = k(x·cosB + y·sinB) − w·t + fi
    eta       =  a·cos(theta)                                  (yukarı pozitif)
    u_yatay   =  a·w·cosh(k(d−z))/sinh(kd)·cos(theta)          (yayılma yönünde)
    w_yukari  =  a·w·sinh(k(d−z))/sinh(kd)·sin(theta)
    p_din/rg  =  a·cosh(k(d−z))/cosh(kd)·cos(theta)            (m su sütunu)
    w² = g·k·tanh(k·d)                                         (dağılım)

İvmeler bu ifadelerin zaman türevidir (doğrusal teoride yerel türev =
maddi türev; taşınım terimi ikinci mertebedir).

**Düzensiz deniz** aynı formülün N bileşenli üst üste binmesidir
(JONSWAP ya da Pierson-Moskowitz). Tek bileşen (N = 1) düzenli dalgadır;
iki ayrı uygulama yok, **aynı** dizi tabanlı uygulama. Bu, `current.py`
ile aynı tasarım kuralı: üniform akıntı orada bir özel hâldi, düzenli
dalga burada bir özel hâl.

**Geriye uyum.** `wave_from_env(env)` dalga tanımlı değilse `None` döner
ve bütün yardımcılar sıfır/aynı değeri verir; dalgasız bir koşu tek bir
ek işlem bile yapmaz. Mevcut konfigürasyonların hiçbirinde `waves`
bloğu yok, dolayısıyla hiçbir mevcut sonuç değişmez.

**Kapsam (iddia edilmeyenler).**
* Tek yönlü (uzun sırtlı) deniz: yönsel yayılma yok.
* İkinci mertebe etkiler yok: Stokes sürüklenmesi, set-down, kırılma.
  Sürüklenme ölçüldü ve önemsiz (10 s'de 0.07-0.23 m).
* z < 0 (ortalama seviyenin üstünde) sönüm çarpanları z = 0'da
  dondurulur. Doğrusal teori orayı tanımlamaz; uzatma uydurmak olurdu
  (M3'ün batmış hacim tablosunda da reddedilen şey).
* Su hattı doğrultma momenti hâlâ eksik (karar 32): batmış hacim
  tablosu fi = teta = 0'da üretiliyor. Dalga kuvveti doğru, yüzeydeki
  **yalpa cevabı** yaklaşık. Bu uyarı HANDOVER §6 madde 6'da yazılıydı
  ve ortadan kalkmadı; bkz. karar 221.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any, Protocol, runtime_checkable

import numpy as np

from uwsim.core.frames import cross3
from uwsim.physics.damping import damping_force
from uwsim.physics.hydrostatics import submerged_state

#: `k·d` bu eşiği geçince tanh(k·d) = 1 kabul edilir (hata < 1e-26) ve
#: derin su formu kullanılır. Eşik ayrıca cosh/sinh taşmasını önler:
#: cosh(30) ~ 5e12, cosh(710) taşar ve pyproject RuntimeWarning'i hataya
#: çeviriyor -- yani taşma sessiz değil, çökme olurdu.
DEEP_WATER_KD = 30.0


def wave_number(omega: float, water_depth: float, g: float = 9.81) -> float:
    """`w² = g·k·tanh(k·d)` dağılım bağıntısını k için çözer.

    Başlangıç tahmini Fenton-McKee yaklaşımı (`kd ~ y/sqrt(tanh y)`,
    `y = w²d/g`), ardından Newton. Derin suda (`y > DEEP_WATER_KD`)
    kapalı çözüm `k = w²/g`'dir ve iterasyon atlanır.

    Args:
        omega: Açısal frekans (rad/s).
        water_depth: Su derinliği (m); `inf` derin su demektir.
        g: Yerçekimi ivmesi (m/s²).
    """
    w = float(omega)
    if w <= 0.0:
        raise ValueError("omega pozitif olmalı")
    g = float(g)
    d = float(water_depth)
    if d <= 0.0:
        raise ValueError("water_depth pozitif olmalı")
    y = w * w * d / g
    if not math.isfinite(d) or y > DEEP_WATER_KD:
        return w * w / g

    kd = y / math.sqrt(math.tanh(y))
    for _ in range(60):
        th = math.tanh(kd)
        f = kd * th - y
        # d/d(kd) [kd·tanh(kd)] = tanh + kd·sech²
        df = th + kd * (1.0 - th * th)
        step = f / df
        kd -= step
        if abs(step) < 1e-14 * max(kd, 1.0):
            break
    else:  # pragma: no cover - 60 Newton adımında yakınsamamak kod hatası olurdu
        raise RuntimeError(f"dağılım bağıntısı yakınsamadı: w={w}, d={d}")
    return kd / d


@dataclass(frozen=True)
class WaveState:
    """Bir an ve bir konumda dalga alanının tamamı.

    Tek çağrıda hepsi döner, çünkü dört büyüklük de aynı `theta`, aynı
    sinüs/kosinüs ve aynı derinlik çarpanlarından çıkar. Ayrı ayrı
    sormak bir adımda aynı trigonometriyi dört kere hesaplamak olurdu;
    dt = 5 ms ve 24 bileşenle bu ölçülebilir bir yüktür.

    Attributes:
        elevation: Serbest yüzey yükselmesi eta (m), **yukarı pozitif**.
            NED'de yüzeyin z'si `−elevation`.
        velocity_n: Yörüngesel hız, NED (m/s).
        accel_n: Yörüngesel ivme, NED (m/s²).
        head: Dinamik basıncın su sütunu karşılığı (m): `p_din = rho·g·head`.
    """

    elevation: float
    velocity_n: np.ndarray
    accel_n: np.ndarray
    head: float


#: Dalgasız durumun tek, paylaşılan örneği (tahsis yapmamak için).
_ZERO_VEC = np.zeros(3)
_ZERO_VEC.setflags(write=False)
ZERO_WAVE = WaveState(elevation=0.0, velocity_n=_ZERO_VEC, accel_n=_ZERO_VEC, head=0.0)


@runtime_checkable
class WaveField(Protocol):
    """Dalga alanı arayüzü. Kendi alanını takmak için bu yeter."""

    def state(self, t: float, p_n) -> WaveState:
        """O an ve o NED konumunda dalga alanı."""
        ...

    def describe(self) -> dict[str, Any]:
        """Meta veriye yazılacak JSON uyumlu özet."""
        ...


@dataclass(frozen=True, eq=False)
class AiryWaves:
    """N bileşenli doğrusal dalga alanı (N = 1 düzenli dalga).

    Attributes:
        amplitude: Bileşen genlikleri a (m). Düzenli dalgada a = H/2.
        period: Bileşen periyotları T (s).
        direction: Yayılma yönü (rad, NED): 0 = +x (kuzey), pi/2 = +y (doğu).
            Skaler verilirse bütün bileşenlere uygulanır (uzun sırtlı deniz).
        phase: Bileşen fazları (rad).
        water_depth: Su derinliği (m); `inf` derin su.
        g: Yerçekimi ivmesi (m/s²).
        meta: `describe()`ın bastığı köken bilgisi (spektrum adı, tohum...).
    """

    amplitude: np.ndarray
    period: np.ndarray
    direction: np.ndarray = field(default_factory=lambda: np.zeros(1))
    phase: np.ndarray = field(default_factory=lambda: np.zeros(1))
    water_depth: float = float("inf")
    g: float = 9.81
    meta: Mapping[str, Any] = field(default_factory=dict)

    # --- türetilenler (post-init) ---
    omega: np.ndarray = field(init=False, repr=False)
    wavenumber: np.ndarray = field(init=False, repr=False)

    def __post_init__(self) -> None:
        amp = np.atleast_1d(np.asarray(self.amplitude, dtype=float)).reshape(-1)
        per = np.atleast_1d(np.asarray(self.period, dtype=float)).reshape(-1)
        n = amp.size
        if per.size != n:
            raise ValueError(f"amplitude {n} bileşen, period {per.size} bileşen")
        if n == 0:
            raise ValueError("en az bir bileşen gerekli")
        if np.any(amp < 0.0):
            raise ValueError("genlik negatif olamaz")
        if np.any(per <= 0.0):
            raise ValueError("periyot pozitif olmalı")
        if float(self.g) <= 0.0:
            raise ValueError("g pozitif olmalı")
        if float(self.water_depth) <= 0.0:
            raise ValueError("water_depth pozitif olmalı")

        def spread(name: str) -> np.ndarray:
            arr = np.atleast_1d(np.asarray(getattr(self, name), dtype=float)).reshape(-1)
            if arr.size == 1 and n > 1:
                arr = np.full(n, float(arr[0]))
            if arr.size != n:
                raise ValueError(f"{name} {arr.size} eleman, {n} bileşen var")
            return arr

        direction = spread("direction")
        phase = spread("phase")

        omega = 2.0 * math.pi / per
        k = np.array([wave_number(float(w), float(self.water_depth), float(self.g)) for w in omega])

        # Derinlik çarpanlarının z'den bağımsız parçaları bir kere hesaplanır.
        d = float(self.water_depth)
        deep = ~np.isfinite(d) | (k * d > DEEP_WATER_KD)
        inv_sinh = np.zeros_like(k)
        inv_cosh = np.zeros_like(k)
        shallow = ~deep
        if shallow.any():
            kd = k[shallow] * d
            inv_sinh[shallow] = 1.0 / np.sinh(kd)
            inv_cosh[shallow] = 1.0 / np.cosh(kd)

        for name, arr in (
            ("amplitude", amp),
            ("period", per),
            ("direction", direction),
            ("phase", phase),
            ("omega", omega),
            ("wavenumber", k),
            ("_kx", k * np.cos(direction)),
            ("_ky", k * np.sin(direction)),
            ("_cos_dir", np.cos(direction)),
            ("_sin_dir", np.sin(direction)),
            ("_deep", deep),
            ("_inv_sinh", inv_sinh),
            ("_inv_cosh", inv_cosh),
        ):
            arr = np.ascontiguousarray(arr)
            arr.setflags(write=False)
            object.__setattr__(self, name, arr)
        object.__setattr__(self, "water_depth", float(self.water_depth))
        object.__setattr__(self, "g", float(self.g))
        object.__setattr__(self, "meta", dict(self.meta))

    # --- kurucular ------------------------------------------------------

    @classmethod
    def regular(
        cls,
        *,
        height: float,
        period: float,
        direction: float = 0.0,
        phase: float = 0.0,
        water_depth: float = float("inf"),
        g: float = 9.81,
    ) -> AiryWaves:
        """Tek bileşenli düzenli dalga. `height` **tepe-dip** yüksekliği H."""
        return cls(
            amplitude=np.array([float(height) / 2.0]),
            period=np.array([float(period)]),
            direction=np.array([float(direction)]),
            phase=np.array([float(phase)]),
            water_depth=water_depth,
            g=g,
            meta={"kind": "regular", "height": float(height), "period": float(period)},
        )

    # --- alan -----------------------------------------------------------

    @property
    def n_components(self) -> int:
        return int(self.amplitude.size)

    @property
    def hs(self) -> float:
        """Bileşenlerden hesaplanan belirgin dalga yüksekliği `4·sqrt(m0)` (m)."""
        m0 = 0.5 * float(np.dot(self.amplitude, self.amplitude))
        return 4.0 * math.sqrt(m0)

    def wavelength(self) -> np.ndarray:
        """Bileşen dalga boyları (m)."""
        return 2.0 * math.pi / self.wavenumber

    def _factors(self, z: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(ch, sh, pf) derinlik çarpanları.

        `ch = cosh(k(d−z))/sinh(kd)`, `sh = sinh(k(d−z))/sinh(kd)`,
        `pf = cosh(k(d−z))/cosh(kd)`; derin suda üçü de `exp(−k·z)`.

        z, [0, d] aralığına kırpılır: yüzeyin üstünde doğrusal teori
        tanımsızdır (çarpanlar z = 0'da dondurulur), dipte dikey hız
        sıfırdır ve altı suyun dışıdır.
        """
        d = self.water_depth
        zc = max(float(z), 0.0)
        if math.isfinite(d):
            zc = min(zc, d)
        k = self.wavenumber
        deep = self._deep
        if deep.all():
            e = np.exp(-k * zc)
            return e, e, e
        ch = np.empty_like(k)
        sh = np.empty_like(k)
        pf = np.empty_like(k)
        if deep.any():
            e = np.exp(-k[deep] * zc)
            ch[deep] = e
            sh[deep] = e
            pf[deep] = e
        sl = ~deep
        a = k[sl] * (d - zc)
        ch[sl] = np.cosh(a) * self._inv_sinh[sl]
        sh[sl] = np.sinh(a) * self._inv_sinh[sl]
        pf[sl] = np.cosh(a) * self._inv_cosh[sl]
        return ch, sh, pf

    def elevation(self, t: float, p_n) -> float:
        """Serbest yüzey yükselmesi eta (m, yukarı pozitif).

        Yalnızca yatay konuma bağlıdır; derinlik çarpanı hesaplanmaz.
        """
        p = np.asarray(p_n, dtype=float).reshape(-1)
        theta = self._kx * p[0] + self._ky * p[1] - self.omega * float(t) + self.phase
        return float(np.dot(self.amplitude, np.cos(theta)))

    def state(self, t: float, p_n) -> WaveState:
        """O an ve o NED konumunda yükselme, hız, ivme ve basınç yüksekliği."""
        p = np.asarray(p_n, dtype=float).reshape(3)
        theta = self._kx * p[0] + self._ky * p[1] - self.omega * float(t) + self.phase
        cos_t = np.cos(theta)
        sin_t = np.sin(theta)
        ch, sh, pf = self._factors(p[2])

        aw = self.amplitude * self.omega
        aww = aw * self.omega
        u = aw * ch * cos_t  # yatay hız, yayılma yönünde
        w_up = aw * sh * sin_t  # dikey hız, yukarı pozitif
        du = aww * ch * sin_t  # du/dt
        dw_up = -aww * sh * cos_t  # dw_yukari/dt

        vel = np.array(
            [float(np.dot(u, self._cos_dir)), float(np.dot(u, self._sin_dir)), -float(w_up.sum())]
        )
        acc = np.array(
            [
                float(np.dot(du, self._cos_dir)),
                float(np.dot(du, self._sin_dir)),
                -float(dw_up.sum()),
            ]
        )
        return WaveState(
            elevation=float(np.dot(self.amplitude, cos_t)),
            velocity_n=vel,
            accel_n=acc,
            head=float(np.dot(self.amplitude * pf, cos_t)),
        )

    def describe(self) -> dict[str, Any]:
        """Meta veriye yazılacak özet (JSON uyumlu)."""
        out: dict[str, Any] = {
            "n_components": self.n_components,
            "hs": self.hs,
            "water_depth": None if not math.isfinite(self.water_depth) else self.water_depth,
            "direction_deg": [math.degrees(float(b)) for b in np.unique(self.direction)],
            "period_range": [float(self.period.min()), float(self.period.max())],
            "wavelength_range": [
                float(self.wavelength().min()),
                float(self.wavelength().max()),
            ],
        }
        out.update({k: v for k, v in self.meta.items()})
        return out


# --------------------------------------------------------------------------- #
# Spektrum
# --------------------------------------------------------------------------- #


def jonswap_density(omega, hs: float, tp: float, gamma: float = 3.3) -> np.ndarray:
    """JONSWAP tek yanlı değişinti yoğunluğu `S(w)` (m²·s/rad).

        S(w) = alfa·Hs²·wp⁴·w⁻⁵·exp(−1.25(wp/w)⁴)·gamma^r
        r    = exp(−(w−wp)²/(2·sigma²·wp²)),  sigma = 0.07 (w<=wp), 0.09 (w>wp)

    `alfa`, `m0 = (Hs/4)²` olacak şekilde normalleştirilmiş yaklaşık
    katsayıdır (Hasselmann). `gamma = 1` Pierson-Moskowitz'e indirger --
    ayrı bir fonksiyon değil, **aynı** fonksiyonun özel hâli.
    """
    w = np.atleast_1d(np.asarray(omega, dtype=float))
    if np.any(w <= 0.0):
        raise ValueError("omega pozitif olmalı")
    if hs <= 0.0 or tp <= 0.0:
        raise ValueError("hs ve tp pozitif olmalı")
    if gamma < 1.0:
        raise ValueError("gamma >= 1 olmalı (1 = Pierson-Moskowitz)")
    wp = 2.0 * math.pi / float(tp)
    alpha = 0.0624 / (0.230 + 0.0336 * gamma - 0.185 / (1.9 + gamma))
    sigma = np.where(w <= wp, 0.07, 0.09)
    r = np.exp(-((w - wp) ** 2) / (2.0 * sigma**2 * wp**2))
    return alpha * hs**2 * wp**4 * w**-5.0 * np.exp(-1.25 * (wp / w) ** 4) * gamma**r


def jonswap_waves(
    *,
    hs: float,
    tp: float,
    direction: float = 0.0,
    gamma: float = 3.3,
    n_components: int = 24,
    water_depth: float = float("inf"),
    g: float = 9.81,
    seed: int | None = 0,
    dither: bool = True,
    omega_lo: float = 0.4,
    omega_hi: float = 3.5,
) -> AiryWaves:
    """JONSWAP spektrumunu N bileşenli bir dalga alanına ayrıklaştırır.

    `a_i = sqrt(2·S(w_i)·dw)` ve fazlar tohumdan çekilir. İki bilinçli
    seçim var:

    1. **Genlikler Hs'yi birebir koruyacak şekilde ölçeklenir.** Sonlu
       bir frekans penceresinde `sum(a²/2)` kuyruk enerjisi kadar
       eksik çıkar; ölçeklemeden Hs beyan edilenden küçük olurdu ve
       "Hs = 0.5 m ile koştum" demek yanlış olurdu. Beyan ile gerçeğin
       eşleşmesi karar 202'nin kuralı; burada da geçerli.
    2. **Frekanslar banda göre titretilir** (`dither`). Eşit aralıklı
       frekanslar, deniz durumunu `2·pi/dw` saniyede **tekrar ettirir**
       (24 bileşen, 4 s tepe periyodu -> ~27 s): 600 s'lik bir görev
       aynı dalga trenini 20 kere görürdü. Titretme tohumla
       deterministiktir, yani tekrarlanabilirlik kaybedilmez.

    Args:
        hs: Belirgin dalga yüksekliği (m).
        tp: Tepe periyodu (s).
        direction: Yayılma yönü (rad, NED).
        gamma: JONSWAP tepe keskinliği; 1 = Pierson-Moskowitz.
        n_components: Bileşen sayısı.
        water_depth: Su derinliği (m); `inf` derin su.
        seed: Faz (ve titretme) tohumu. `None` ise sistem entropisi --
            determinizmi bozar, bu yüzden varsayılan değil.
        omega_lo, omega_hi: Pencerenin `wp` katı olarak sınırları.
    """
    n = int(n_components)
    if n < 1:
        raise ValueError("n_components >= 1 olmalı")
    if not 0.0 < omega_lo < omega_hi:
        raise ValueError("0 < omega_lo < omega_hi olmalı")
    wp = 2.0 * math.pi / float(tp)
    lo, hi = omega_lo * wp, omega_hi * wp
    dw = (hi - lo) / n
    rng = np.random.default_rng(seed)
    offset = rng.random(n) if dither else np.full(n, 0.5)
    w = lo + (np.arange(n) + offset) * dw

    amp = np.sqrt(2.0 * jonswap_density(w, hs, tp, gamma) * dw)
    m0 = 0.5 * float(np.dot(amp, amp))
    if m0 <= 0.0:  # pragma: no cover - S(w) > 0 olduğu için ulaşılmaz
        raise ValueError("spektrum ayrıklaştırması sıfır enerji verdi")
    amp = amp * (float(hs) / 4.0) / math.sqrt(m0)

    return AiryWaves(
        amplitude=amp,
        period=2.0 * math.pi / w,
        direction=np.full(n, float(direction)),
        phase=rng.uniform(0.0, 2.0 * math.pi, n),
        water_depth=water_depth,
        g=g,
        meta={
            "kind": "pierson_moskowitz" if gamma == 1.0 else "jonswap",
            "hs_declared": float(hs),
            "tp": float(tp),
            "gamma": float(gamma),
            "seed": seed,
            "dither": bool(dither),
        },
    )


# --------------------------------------------------------------------------- #
# Ortamdan okuma
# --------------------------------------------------------------------------- #


def wave_from_env(env) -> WaveField | None:
    """`env.extra["waves"]` varsa onu döner, yoksa `None`.

    `None` "dalga yok" demektir ve bütün yardımcılar o durumda sıfır
    döner -- `current.profile_from_env` ile aynı geriye uyum kalıbı.
    """
    return dict(getattr(env, "extra", {}) or {}).get("waves")


def wave_state(env, t: float, p_n) -> WaveState:
    """O an ve o konumda dalga alanı; dalga yoksa `ZERO_WAVE`."""
    wf = wave_from_env(env)
    if wf is None:
        return ZERO_WAVE
    return wf.state(t, p_n)


def wave_elevation(env, t: float, p_n) -> float:
    """Serbest yüzey yükselmesi (m, yukarı pozitif); dalga yoksa 0."""
    wf = wave_from_env(env)
    if wf is None:
        return 0.0
    elev = getattr(wf, "elevation", None)
    if elev is not None:
        return float(elev(t, p_n))
    return float(wf.state(t, p_n).elevation)


def surface_depth(env, t: float, p_n) -> float:
    """Serbest yüzeyin NED z'si (m): `−eta`. Dalga yoksa 0.

    Bir nokta `z < surface_depth(...)` ise sudan **çıkmıştır**. GPS
    anteninin kapısı budur: tepe altında kuru kalmak için daha yukarıda
    olmak gerekir.
    """
    return -wave_elevation(env, t, p_n)


def wave_velocity_n(env, t: float, p_n) -> np.ndarray:
    """Yörüngesel hız, NED (m/s); dalga yoksa sıfır vektör."""
    wf = wave_from_env(env)
    if wf is None:
        return _ZERO_VEC
    return wf.state(t, p_n).velocity_n


def fluid_velocity_n(env, t: float, p_n) -> np.ndarray:
    """Suyun NED hızı: akıntı + dalga yörüngesel hızı (m/s).

    Akıntı profili derinliğe, dalga tam konuma bağlıdır; ikisini tek
    yerde toplamak, "suya göre bağıl hız"ın tek bir tanımı olmasını
    sağlar. Dalga yoksa akıntının **aynı dizi nesnesi** döner, kopya
    değil (eski yol tek bir ek işlem bile yapmaz).
    """
    from uwsim.environment.current import current_at

    p = np.asarray(p_n, dtype=float).reshape(3)
    current = current_at(env, t, float(p[2]))
    wf = wave_from_env(env)
    if wf is None:
        return current
    return np.asarray(current, dtype=float).reshape(3) + wf.state(t, p).velocity_n


def wave_pressure_head(env, t: float, p_n) -> float:
    """Dinamik basıncın su sütunu karşılığı (m); dalga yoksa 0.

    Derinlik sensörünün gördüğü fazladan derinliktir: tepe altında
    basınç yüksek, çukur altında düşük. Yüzeye yakın `~eta`, derinde
    `exp(−k·z)` ile söner.
    """
    wf = wave_from_env(env)
    if wf is None:
        return 0.0
    return float(wf.state(t, p_n).head)


# --------------------------------------------------------------------------- #
# Kuvvet kaynağı
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class WaveForce:
    """Dalga kuvveti (`tau_ext`): Morison + bağıl batma.

    Üç parça, üçü de ayrı ayrı sorulabilir (`components`):

    1. **`buoyancy` -- bağıl batma.** Kaldırma, ortalama seviyeye göre
       değil **o andaki yüzeye** göre hesaplanır: `h_etkin = z + eta`.
       Yüzeyi kesen bir cisimde dalga kuvvetinin baskın parçası budur
       (Froude-Krylov'un hacim değişimi kısmı). Tam batmış hâlde tablo
       doyar ve bu terim **birebir sıfırdır**.
    2. **`inertia` -- Froude-Krylov + ek kütle.** `(rho·V_sub·I + M_A)·a_w`.
       `M_A·nu_dot` denklemin solunda **mutlak** ivmeyle duruyor; sağa
       `M_A·a_w` eklemek onu `M_A·(nu_dot − a_w)`, yani bağıl ivme
       yapar. `rho·V_sub·a_w` ise basınç gradyanı (FK) parçası.
    3. **`drag` -- sürükleme artışı.** Sönümün argümanı suya göre bağıl
       hızdır; dalga o hıza `v_w` ekler. Bu terim `D(nu_r − v_w)` ile
       `D(nu_r)` arasındaki **farktır**, yani `Damping` kaynağı
       değişmeden toplam doğru olur. Mevcut kuvvet kaynaklarına
       dokunmamanın bedeli bir çıkarma işlemi; karşılığı T6'dan T41'e
       kadar her sönüm testinin aynen geçerli kalması.

    `inertia` ve `drag`, ıslak hacim oranıyla (`V_sub/V_toplam`)
    ölçeklenir: yüzeyin üstündeki bir araca dalga kuvveti uygulamak
    fiziksel olmaz. Oran tablodan gelir; tablo yoksa 1'dir (araç her
    zaman tam batık kabul edilir, M0-M2 davranışı).

    **Dalga kuvveti momenti** `r_b × f` ile uygulanır (kaldırma merkezi).
    Dönel yörüngesel akış (dalga eğiminin yarattığı açısal zorlama)
    modellenmiyor; karar 221'in kapsam notu.
    """

    field: WaveField
    name: str = "wave"
    buoyancy: bool = True
    inertia: bool = True
    drag: bool = True

    def components(self, t: float, state, vehicle, env) -> dict[str, np.ndarray]:
        """Üç parçayı ayrı ayrı döner. Hata ayıklamanın ve T45'in aracı."""
        from uwsim.core.simulator import relative_velocity

        p_n = np.asarray(state.p_n, dtype=float).reshape(3)
        ws = self.field.state(float(t), p_n)
        r_t = np.asarray(state.rotation).T
        z = float(p_n[2])
        h_eff = z + ws.elevation
        v_sub, r_b = submerged_state(vehicle, h_eff)
        out: dict[str, np.ndarray] = {}

        if self.buoyancy:
            v_mean, rb_mean = submerged_state(vehicle, z)
            tau = np.zeros(6)
            if v_sub != v_mean or not np.array_equal(r_b, rb_mean):
                # Yalnızca kaldırma derinliğe bağlı; ağırlık terimi iki
                # hâlde birebir aynı olduğu için farkta düşer.
                f_new = r_t @ np.array([0.0, 0.0, -env.rho * env.g * v_sub])
                f_old = r_t @ np.array([0.0, 0.0, -env.rho * env.g * v_mean])
                tau[0:3] = f_new - f_old
                tau[3:6] = cross3(r_b, f_new) - cross3(rb_mean, f_old)
            out["buoyancy"] = tau

        # Islak hacim oranı: tablo yoksa araç her zaman tam batık (M0-M2).
        table = getattr(vehicle, "submerged_table", None)
        if table is None:
            wet = 1.0
        else:
            v_total = float(table.v_total)
            wet = float(v_sub / v_total) if v_total > 0.0 else 0.0

        if self.inertia:
            tau = np.zeros(6)
            if wet > 0.0:
                a_b = r_t @ ws.accel_n
                a6 = np.zeros(6)
                a6[0:3] = a_b
                tau = np.asarray(vehicle.m_a, dtype=float) @ a6 * wet
                f_fk = (env.rho * v_sub) * a_b
                tau[0:3] += f_fk
                tau[3:6] += cross3(r_b, f_fk)
            out["inertia"] = tau

        if self.drag:
            tau = np.zeros(6)
            if wet > 0.0:
                from uwsim.environment.current import current_at

                current = current_at(env, float(t), z)
                nu_r = relative_velocity(state.nu, state.q, current, r_mat=state.rotation)
                nu_rw = np.array(nu_r, dtype=float)
                nu_rw[0:3] -= r_t @ ws.velocity_n
                tau = wet * (
                    damping_force(vehicle.d_lin, vehicle.d_quad, nu_r)
                    - damping_force(vehicle.d_lin, vehicle.d_quad, nu_rw)
                )
            out["drag"] = tau

        return out

    def wrench(self, t: float, state, vehicle, env) -> np.ndarray:
        """tau_dalga (6,), gövde çerçevesinde."""
        parts = self.components(t, state, vehicle, env)
        if not parts:
            return np.zeros(6)
        return sum(parts.values())


def wave_force_from_env(env) -> WaveForce | None:
    """Ortamda dalga tanımlıysa kuvvet kaynağını üretir, yoksa `None`.

    `Simulator` bunu kurulumda çağırır: ortam dosyasında dalga varsa
    kuvvet **kendiliğinden** devreye girer. Gerekçe karar 219'da:
    derinlik sensörü ve GPS dalgayı ortamdan okuyup tepki verirken
    kuvvetin elle takılmasını beklemek, dalgalı bir denizde yüzen ama
    dalganın itmediği bir araç üretirdi -- sessiz ve yanıltıcı.
    """
    wf = wave_from_env(env)
    return None if wf is None else WaveForce(wf)


#: Ortam dosyasında tanınan spektrum adları.
SPECTRA = ("regular", "jonswap", "pierson_moskowitz")


def waves_from_values(
    values: Mapping[str, Any],
    options: Mapping[str, Any],
    *,
    g: float,
    flat_depth: float | None = None,
) -> AiryWaves:
    """Ortam dosyasından okunmuş SI değerlerle dalga alanı kurar.

    Birim dönüşümü ve varlık denetimi `loader.load_env_spec`ın işi;
    burada yalnızca **model** kurulur. Ayrımın nedeni örnekleme:
    `waves.hs` düz bir `Param` olduğu için Monte Carlo kampanyası ve
    duyarlılık çözümlemesi onu diğer parametreler gibi örnekleyebilir
    (karar 220); nesne o örneklenmiş değerden burada doğar.

    Su derinliği verilmezse zemin derinliği kullanılır, o da yoksa
    derin su kabul edilir. Dalganın derinliğini sahadan ayrı vermek,
    `sea.yaml`'ın zaten uyardığı ayrışmayı (saha 20 m, ortam başka)
    dalga tarafında tekrar etmek olurdu.
    """
    spectrum = str(options.get("spectrum", "jonswap")).lower()
    if spectrum not in SPECTRA:
        raise ValueError(f"bilinmeyen spektrum: {spectrum!r}; tanınanlar {SPECTRA}")

    depth = values.get("waves.water_depth")
    if depth is None:
        depth = float("inf") if flat_depth is None else float(flat_depth)
    direction = float(values.get("waves.direction", 0.0) or 0.0)

    if spectrum == "regular":
        missing = [k for k in ("waves.height", "waves.period") if values.get(k) is None]
        if missing:
            raise ValueError(f"spectrum=regular için zorunlu: {missing}")
        return AiryWaves.regular(
            height=float(values["waves.height"]),
            period=float(values["waves.period"]),
            direction=direction,
            phase=float(options.get("phase", 0.0) or 0.0),
            water_depth=float(depth),
            g=float(g),
        )

    missing = [k for k in ("waves.hs", "waves.tp") if values.get(k) is None]
    if missing:
        raise ValueError(f"spectrum={spectrum} için zorunlu: {missing}")
    gamma = 1.0 if spectrum == "pierson_moskowitz" else float(options.get("gamma", 3.3))
    return jonswap_waves(
        hs=float(values["waves.hs"]),
        tp=float(values["waves.tp"]),
        direction=direction,
        gamma=gamma,
        n_components=int(options.get("n_components", 24)),
        water_depth=float(depth),
        g=float(g),
        seed=options.get("seed", 0),
        dither=bool(options.get("dither", True)),
    )
