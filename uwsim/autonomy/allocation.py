"""Kısıtlı ters dağıtım -- kontrolcü tarafı (SIM_SPEC_2 3.3).

M4'te yalnızca `pseudo_inverse` ve `achievable_wrench` vardı ve
docstring'leri açıkça şöyle diyordu: *"İtici doyması ve ölü bant dikkate
alınmaz, bu yüzden ürettiği `f` fiziksel olarak ulaşılamaz olabilir."*
Bir kontrolcü bunu olduğu gibi kullanamaz. Çözülen problem:

    min ‖W·(B_thr·f − τ_cmd)‖² + λ‖f‖²
    s.t.  f_min,i ≤ f_i ≤ f_max,i
          f_i ∉ (−f_dead, +f_dead)        # ölü bant: dışbükey DEĞİL

**Ölü bant dışbükey değildir** ve bu bir yöntem kararı gerektirir. Seçim:
sınırlı en küçük kareler çözüldükten sonra ölü bant içindeki küçük
komutlar **sıfıra yuvarlanır** ve kalan artık bir kez daha dağıtılır. Bu,
ayrık bir seçim ağacı kurmaktan hem hızlı hem öngörülebilirdir; bedeli,
tam optimum olmamasıdır. Alternatif (her iticiyi "ölü bantta mı değil mi"
diye ikili seçmek) 2^n dal demektir ve 8 itici için 256 küçük problem.

**Artık sessizce yutulmaz.** Doyma durumunda istenen ile üretilen arasındaki
fark `tau_residual` olarak **bildirilir**; kontrolcü bunu görüp integral
terimini dondurabilmelidir (anti-windup). M4'teki "komut sessizce yok
sayılıyordu" kusurunun aynı sınıfı, bu yüzden açıkça raporlanır.

**Eksen ağırlıkları.** Örnek 8 iticili yerleşimde roll momenti üretme
kabiliyeti sınırlıdır. `weights` ile roll feda edilip derinlik ve kerteriz
korunur: ulaşılamaz bir eksende ısrar etmek, ulaşılabilir eksenleri de
bozar (en küçük kareler hatayı eksenler arasında paylaştırır).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from uwsim.physics.thrusters import NEUTRAL_PWM, ThrustCurve

#: Doymuş sayılmak için sınıra bu kadar yaklaşmak yeterli (N).
SATURATION_TOL = 1e-9


@dataclass(frozen=True)
class ThrusterLimits:
    """İtici başına itki sınırları ve ölü bant.

    Attributes:
        f_max: İleri itki sınırı (N), itici başına ya da skaler.
        f_min: Geri itki sınırı (N, **negatif**). Gerçek iticilerde geri
            itki ileriden küçüktür (tipik ~%80).
        f_dead: Ölü bant yarı genişliği (N). `|f| < f_dead` üretilemez.
        rate_limit: İtki komutu değişim sınırı (N/s) ya da None. Birinci
            derece gecikme (`T`) fizikseldir; bu ise elektriksel/komut
            tarafındaki ayrı bir sınırdır.
    """

    f_max: np.ndarray
    f_min: np.ndarray
    f_dead: float = 0.0
    rate_limit: float | None = None

    @classmethod
    def from_curve(cls, curve, voltage: float, n: int | None = None, **kwargs):
        """Sınırları **itki eğrisinden** okur, elle verilen bir sayıdan değil.

        Verilen gerilimde tablonun ulaştığı en büyük ileri ve en küçük geri
        itki alınır. Elle `f_max` yazmak, eğrinin söylediğinden fazlasını
        istemeye ve dağıtımın ulaşılamaz komut üretmesine yol açar.
        """
        row = np.asarray(curve.row_at(float(voltage)), dtype=float)
        f_hi, f_lo = float(row.max()), float(row.min())
        if f_hi <= 0.0 or f_lo >= 0.0:
            raise ValueError(
                f"{voltage} V'ta eğri iki yönlü itki vermiyor (max {f_hi}, min {f_lo})"
            )
        count = int(n) if n is not None else 1
        return cls(f_max=np.full(count, f_hi), f_min=np.full(count, f_lo), **kwargs)

    @classmethod
    def symmetric(cls, n: int, f_max: float, reverse_fraction: float = 0.8, **kwargs):
        """`f_max` ileri, `−reverse_fraction·f_max` geri."""
        return cls(
            f_max=np.full(int(n), float(f_max)),
            f_min=np.full(int(n), -float(reverse_fraction) * float(f_max)),
            **kwargs,
        )

    def __post_init__(self) -> None:
        f_max = np.atleast_1d(np.asarray(self.f_max, dtype=float))
        f_min = np.atleast_1d(np.asarray(self.f_min, dtype=float))
        if f_max.size != f_min.size:
            raise ValueError("f_max ve f_min aynı uzunlukta olmalı")
        if np.any(f_max <= 0.0):
            raise ValueError("f_max pozitif olmalı")
        if np.any(f_min >= 0.0):
            raise ValueError("f_min negatif olmalı (geri itki)")
        if self.f_dead < 0.0:
            raise ValueError("f_dead negatif olamaz")
        if np.any(self.f_dead >= f_max):
            raise ValueError("ölü bant ileri itki sınırından küçük olmalı")
        f_max.setflags(write=False)
        f_min.setflags(write=False)
        object.__setattr__(self, "f_max", f_max)
        object.__setattr__(self, "f_min", f_min)

    @property
    def n(self) -> int:
        return int(self.f_max.size)

    def clip(self, f) -> np.ndarray:
        return np.clip(np.asarray(f, dtype=float), self.f_min, self.f_max)

    def snap_deadband(self, f) -> np.ndarray:
        """Ölü bant içindeki komutları sıfıra yuvarlar."""
        out = np.asarray(f, dtype=float).copy()
        if self.f_dead > 0.0:
            out[np.abs(out) < self.f_dead] = 0.0
        return out


@dataclass
class AllocationResult:
    """Dağıtım sonucu -- artık dahil.

    Attributes:
        f: İtici itki komutları (N).
        tau_achieved: `B_thr · f`, gerçekten üretilen wrench.
        tau_residual: `tau_cmd − tau_achieved`. Sıfırdan farklıysa istenen
            wrench bu yerleşimle (ya da bu sınırlarla) üretilemiyor.
        saturated: İtici başına sınıra dayanma bayrağı.
        deadband_zeroed: Ölü bant yüzünden sıfırlanan iticiler.
        iterations: Aktif küme yinelemesi sayısı.
    """

    f: np.ndarray
    tau_achieved: np.ndarray
    tau_residual: np.ndarray
    saturated: np.ndarray
    deadband_zeroed: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))
    iterations: int = 0

    @property
    def any_saturated(self) -> bool:
        return bool(self.saturated.any())

    @property
    def residual_norm(self) -> float:
        return float(np.linalg.norm(self.tau_residual))

    def short_axes(self, rel_tol: float = 1e-3, abs_floor: float = 1e-2) -> np.ndarray:
        """Hangi eksenlerde komut **gerçekten** karşılanamadı (6,) bool.

        Anti-windup sinyali budur ve iki şeyi doğru yapmak zorundadır.

        **Bağıl eşik.** Mutlak bir eşik (`‖artık‖ > 1e-6`) kullanmak
        işe yaramaz: `λ‖f‖²` düzenlileştirmesi ulaşılabilir bir komutta
        bile artık bırakır (120 N'de ~3e-5 N). İlk yazımda eşik mutlaktı ve
        sonuç felaketti -- `freeze` oranı **1.000** çıktı, yani kapalı
        döngüdeki bütün integral terimleri baştan sona ölüydü. Derinlik
        tutma yine çalıştı, çünkü ileri besleme tam doğruydu; ileri
        beslemesi olmayan ileri hız halkası 0.8 m/s hedefinde 0.651'de
        kaldı ve kerteriz hatası kapanmadı.

        **Eksen başına.** Tek bir küresel bayrak eksenleri birbirine
        bağlar: ileri hız doyduğu için kerteriz integralinin donması
        fiziksel olarak anlamsızdır. Her halka yalnızca kendi ekseninin
        artığına bakar.
        """
        tau_cmd = self.tau_achieved + self.tau_residual
        threshold = np.maximum(rel_tol * np.abs(tau_cmd), abs_floor)
        return np.abs(self.tau_residual) > threshold

    @property
    def feasible(self) -> bool:
        """İstenen wrench tolerans içinde üretilebildi mi."""
        return self.residual_norm <= 1e-6 * max(
            1.0, float(np.linalg.norm(self.tau_achieved + self.tau_residual))
        )


def _weighted_lstsq(b: np.ndarray, tau: np.ndarray, w: np.ndarray, lam: float) -> np.ndarray:
    """`min ‖W(Bf − τ)‖² + λ‖f‖²` kısıtsız çözümü."""
    bw = w[:, None] * b
    tw = w * tau
    gram = bw.T @ bw
    if lam > 0.0:
        gram = gram + lam * np.eye(gram.shape[0])
    return np.linalg.lstsq(gram, bw.T @ tw, rcond=None)[0]


def allocate(
    b_thr,
    tau_cmd,
    limits: ThrusterLimits,
    weights=None,
    lam: float = 1e-6,
    max_iter: int = 12,
    handle_deadband: bool = True,
) -> AllocationResult:
    """Sınırlı, ölü bant farkında ters dağıtım.

    Aktif küme benzeri bir yineleme: kısıtsız çöz, sınırı aşanları sınıra
    sabitle, kalan serbest iticilerle artığı yeniden dağıt. Sonlu adımda
    durur (her yinelemede en az bir itici sabitlenir).

    Args:
        b_thr: (6, n) itki dağıtım matrisi.
        tau_cmd: İstenen wrench (6,).
        limits: İtici sınırları ve ölü bant.
        weights: Eksen ağırlıkları (6,). Ulaşılamaz bir ekseni küçük
            ağırlıkla feda etmek, ulaşılabilir eksenleri korur.
        lam: Tikhonov düzenlileştirmesi -- tekil yerleşimlerde çözümü
            sonlu tutar ve enerjiyi cezalandırır.
        handle_deadband: Ölü bant yuvarlaması uygulanıp artık yeniden
            dağıtılsın mı.

    Returns:
        `AllocationResult`.
    """
    b = np.asarray(b_thr, dtype=float)
    if b.ndim != 2 or b.shape[0] != 6:
        raise ValueError(f"b_thr (6, n) olmalı, {b.shape} geldi")
    n = b.shape[1]
    if n != limits.n:
        raise ValueError(f"b_thr {n} itici, limits {limits.n} itici")
    tau = np.asarray(tau_cmd, dtype=float).reshape(6)
    w = np.ones(6) if weights is None else np.asarray(weights, dtype=float).reshape(6)
    if np.any(w < 0.0):
        raise ValueError("ağırlıklar negatif olamaz")

    f = np.zeros(n)
    fixed = np.zeros(n, dtype=bool)
    iterations = 0

    for step in range(1, max_iter + 1):
        iterations = step
        free = ~fixed
        if not free.any():
            break
        residual = tau - b[:, fixed] @ f[fixed] if fixed.any() else tau
        f_free = _weighted_lstsq(b[:, free], residual, w, lam)
        trial = f.copy()
        trial[free] = f_free
        clipped = limits.clip(trial)
        newly = free & (np.abs(clipped - trial) > SATURATION_TOL)
        f = clipped
        if not newly.any():
            break
        fixed |= newly

    saturated = (f >= limits.f_max - SATURATION_TOL) | (f <= limits.f_min + SATURATION_TOL)
    zeroed = np.zeros(n, dtype=bool)

    if handle_deadband and limits.f_dead > 0.0:
        snapped = limits.snap_deadband(f)
        zeroed = (snapped == 0.0) & (f != 0.0)
        if zeroed.any():
            # Sıfırlananların katkısı kayboldu; kalan iticilerle artığı
            # bir kez daha dağıt (tam optimum değil, öngörülebilir).
            keep = ~zeroed
            residual = tau - b[:, zeroed] @ snapped[zeroed]
            if keep.any():
                f_keep = _weighted_lstsq(b[:, keep], residual, w, lam)
                snapped[keep] = np.clip(f_keep, limits.f_min[keep], limits.f_max[keep])
                # İkinci geçiş yeni ölü bant ihlali yaratabilir; bir kez daha
                # yuvarla ve orada dur (yineleme sonsuza gitmesin).
                snapped = limits.snap_deadband(snapped)
        f = snapped
        saturated = (f >= limits.f_max - SATURATION_TOL) | (f <= limits.f_min + SATURATION_TOL)

    achieved = b @ f
    return AllocationResult(
        f=f,
        tau_achieved=achieved,
        tau_residual=tau - achieved,
        saturated=saturated,
        deadband_zeroed=zeroed,
        iterations=iterations,
    )


def _invertible_branch(
    thrust: np.ndarray, pwm: np.ndarray, upward: bool
) -> tuple[np.ndarray, np.ndarray]:
    """Bir kolu kesin artan, tersi alınabilir bir eşlemeye indirger.

    Ölü bant tablonun içinde **sıfır itki platosu** olarak kodlanır (karar
    38 çevresi): örnek eğride 16 V'ta hem 1420 hem 1500 µs için itki 0'dır.
    Plato tek bir noktaya indirilmek zorundadır, yoksa `np.interp` platonun
    yanlış ucunu kullanır.

    Hangi uç? **Ölü bandın kenarı**, yani sıfır olmayan bölgeye en yakın
    nokta: yukarı kolda sıfır itkili en **büyük** PWM, aşağı kolda en
    **küçük**. Sebep fiziksel: 0⁺ itki isteyen bir komut, iticinin dönmeye
    başladığı PWM'i vermelidir, nötrü değil. İlk yazımda bu yapılmadığı
    için −5 N isteği −3.83 N üretiyordu (T19 gidiş-dönüş testi yakaladı).

    Monotonluk **PWM sırasında** denetlenir. İlk yazımda itkiye göre
    sıralandıktan sonra bakılıyordu; sıralama monotonluğu zorla sağladığı
    için denetim hiçbir şey yakalamıyordu (ve "artan değil" testi hata
    vermedi). İki kolda da itki PWM ile artmak zorundadır: aşağı kolda
    −40 -> 0, yukarı kolda 0 -> +51.
    """
    order = np.argsort(pwm, kind="stable")
    thrust, pwm = thrust[order], pwm[order]
    if np.any(np.diff(thrust) < 0.0):
        raise ValueError(
            "itki eğrisinin bir kolunda itki PWM ile azalıyor; eğri kesin artan "
            "değil ve tersi alınamaz (yanlış yönde itki üretme riski)"
        )
    zero = thrust == 0.0
    if zero.any():
        edge = pwm[zero].max() if upward else pwm[zero].min()
        keep = ~zero
        thrust = np.concatenate([thrust[keep], [0.0]])
        pwm = np.concatenate([pwm[keep], [edge]])
        order = np.argsort(pwm, kind="stable")
        thrust, pwm = thrust[order], pwm[order]
    if np.any(np.diff(thrust) <= 0.0):
        raise ValueError(
            "itki eğrisinin bir kolu kesin artan değil; ters alınamaz "
            "(sıfır platosu dışında yinelenen itki değeri var)"
        )
    return thrust, pwm


def pwm_from_thrust(curve: ThrustCurve, thrust, voltage: float) -> np.ndarray:
    """İstenen itkiyi PWM komutuna çevirir (itki eğrisinin tersi).

    Eğri ölü bant yüzünden **monoton değildir**: nötr PWM çevresinde sıfır
    itkili bir plato vardır. Bu yüzden iki kolda ayrı ayrı ters alınır:

    * `f > 0` -> nötrün üstündeki kol,
    * `f < 0` -> nötrün altındaki kol,
    * `f = 0` -> nötr PWM (itici durur).

    Her kolda itki kesin artan olmalıdır; değilse (ölçüm gürültüsü ya da
    hatalı tablo) hata verilir -- sessizce yanlış PWM üretmek, aracı ters
    yönde itmek demektir.

    Tablo dışı istek **sınıra kırpılır**: ölçülmemiş bölgede ekstrapolasyon
    yapmamak M4'ün kararıdır ve burada da korunur.
    """
    row = np.asarray(curve.row_at(float(voltage)), dtype=float)
    pwm = np.asarray(curve.pwm, dtype=float)
    want = np.atleast_1d(np.asarray(thrust, dtype=float))

    up = pwm >= NEUTRAL_PWM
    down = pwm <= NEUTRAL_PWM
    if up.sum() < 2 or down.sum() < 2:
        raise ValueError("itki eğrisi nötrün iki yanında en az iki nokta içermeli")

    f_up, p_up = _invertible_branch(row[up], pwm[up], upward=True)
    f_down, p_down = _invertible_branch(row[down], pwm[down], upward=False)

    out = np.full(want.size, NEUTRAL_PWM)
    pos = want > 0.0
    neg = want < 0.0
    if pos.any():
        out[pos] = np.interp(want[pos], f_up, p_up)
    if neg.any():
        out[neg] = np.interp(want[neg], f_down, p_down)
    return out


def achievable_set_report(b_thr, limits: ThrusterLimits, axes=("X", "Y", "Z", "K", "M", "N")):
    """Eksen başına tek yönde üretilebilen en büyük wrench (N, N·m).

    Hangi eksenin zayıf olduğunu ölçer: örnek 8 iticili yerleşimde roll (K)
    diğerlerinin yanında küçüktür. Kontrol kazançlarını ayarlamadan önce
    bakılacak ilk tablodur -- üretilemeyen bir momenti istemek, en küçük
    kareler yüzünden **diğer eksenleri de** bozar.
    """
    b = np.asarray(b_thr, dtype=float)
    report = {}

    def reachable(scale: float) -> bool:
        """`scale·u` sınırların içinde üretilebiliyor mu.

        Düzenlileştirme (`lam`) **kapatılır**: λ‖f‖² terimi ulaşılabilir bir
        wrench'te bile küçük bir artık bırakır ve artık, eksenin gram
        matrisi küçükken (roll: moment kolları ~0.2 m) göreli olarak büyük
        görünür. İlk yazımda bu yüzden rapor roll kabiliyetini 0.16 N·m
        sanmıştı; gerçek değer ~32 N·m. Ulaşılabilirlik sorusu
        düzenlileştirmesiz sorulmalı.
        """
        res = allocate(b, unit * scale, limits, lam=0.0, handle_deadband=False)
        return res.residual_norm <= 1e-7 * max(scale, 1.0)

    for i, axis in enumerate(axes):
        unit = np.zeros(6)
        unit[i] = 1.0
        if not reachable(1e-9):
            report[axis] = 0.0  # eksen hiç üretilemiyor (yerleşim yetersiz)
            continue
        lo, hi = 1e-9, 1.0
        for _ in range(80):
            if not reachable(hi):
                break
            lo, hi = hi, hi * 2.0
        else:  # pragma: no cover - 2^80'e ulaşmak imkânsız
            report[axis] = float("inf")
            continue
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if reachable(mid):
                lo = mid
            else:
                hi = mid
        report[axis] = lo
    return report
