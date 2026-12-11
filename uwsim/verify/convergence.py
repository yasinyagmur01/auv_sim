"""Yakınsama mertebesi çalışması.

Sabit adımlı RK4'ün global hatası `O(dt⁴)` olmalıdır. Adım boyu yarıya
indirildiğinde hata 16 kat küçülür; gözlenen mertebe

    p = log₂(e(dt) / e(dt/2))

ile ölçülür. 4'ten belirgin sapma, integratörde ya da türev fonksiyonunda
(ör. durumun bir bileşeninin adım içinde tutarsız güncellenmesi) bir sorun
olduğunu gösterir.

Referans çözüm bağımsız bir integratörden (`uwsim.verify.reference`) gelir,
en küçük adımın kendisinden değil; böylece mertebe ölçümü sınanan yöntemin
kendi hatasına dayanmaz.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from uwsim.core.state import State
from uwsim.verify.reference import quaternion_angle, solve_reference

#: Varsayılan adım dizisi: her biri bir öncekinin yarısı ve 2 s'yi tam böler.
#: Üst sınır doğruluk rejiminde kalacak kadar küçük, alt sınır referansın
#: kendi gürültü tabanının (≈1e-11) üstünde kalacak kadar büyük seçilmiştir.
DEFAULT_STEPS = (2e-2, 1e-2, 5e-3, 2.5e-3)


@dataclass(frozen=True)
class ConvergenceResult:
    """Adım boyuna göre hata ve gözlenen mertebe.

    Attributes:
        dts: Denenen adım boyları (s), azalan sırada.
        errors: Her adım için son durumdaki hata normu.
        orders: Ardışık adım çiftleri için gözlenen mertebe (len(dts) − 1).
        components: Bileşen bazında hatalar (konum, hız, açı).
    """

    dts: np.ndarray
    errors: np.ndarray
    orders: np.ndarray
    components: dict[str, np.ndarray]

    @property
    def observed_order(self) -> float:
        """Gözlenen mertebe: ardışık tahminlerin **ortancası**.

        Ne en büyük ne en küçük adım çifti tek başına güvenilirdir: en büyük
        adımda yüksek mertebeli terimler hâlâ etkili olduğu için mertebe
        4'ün altında görünür (ölçülen ≈3.2), en küçük adımda hata referansın
        kendi gürültü tabanına yaklaştığı için 4'ün üstünde görünür
        (ölçülen ≈5.9). Ortanca ikisine de dayanıklıdır.
        """
        return float(np.median(self.orders))

    @property
    def asymptotic_order(self) -> float:
        """En küçük iki adımın verdiği mertebe; gürültü tabanına duyarlıdır."""
        return float(self.orders[-1])

    @property
    def mean_order(self) -> float:
        return float(np.mean(self.orders))

    def summary(self) -> str:
        rows = [f"{'dt (s)':>10} {'hata':>12} {'mertebe':>9}"]
        for i, (dt, err) in enumerate(zip(self.dts, self.errors, strict=True)):
            order = "" if i == 0 else f"{self.orders[i - 1]:9.2f}"
            rows.append(f"{dt:10.1e} {err:12.3e} {order:>9}")
        rows.append(f"gözlenen mertebe (ortanca): {self.observed_order:.2f}")
        return "\n".join(rows)


def _final_error(result, x_ref) -> tuple[float, dict[str, float]]:
    """Son andaki hata: konum, hız ve açı normlarının birleşimi."""
    pos = float(np.linalg.norm(result.p_n[-1] - x_ref[0:3]))
    vel = float(np.linalg.norm(result.nu[-1] - x_ref[7:13]))
    ang = float(quaternion_angle(result.q[-1], x_ref[3:7])[0])
    return float(np.linalg.norm([pos, vel, ang])), {
        "position": pos,
        "velocity": vel,
        "angle": ang,
    }


def convergence_study(
    sim,
    state0: State,
    duration: float,
    dts=DEFAULT_STEPS,
    rtol: float = 1e-13,
    atol: float = 1e-14,
) -> ConvergenceResult:
    """Adım boyunu küçülterek gözlenen yakınsama mertebesini ölçer.

    Args:
        sim: `Simulator` örneği.
        state0: Başlangıç durumu.
        duration: Süre (s). Hatanın ölçülebilir ama kaotik olmayan
            büyüklükte kalacağı kadar kısa seçilmeli.
        dts: Adım boyları, azalan sırada; ardışık olanlar yarı yarıya olmalı.
        rtol, atol: Referans integratörün toleransı.

    Returns:
        `ConvergenceResult`.

    Raises:
        ValueError: İkiden az adım verilirse.
    """
    steps = np.asarray(sorted(dts, reverse=True), dtype=float)
    if steps.size < 2:
        raise ValueError("en az iki adım boyu gerekir")

    # Her adım boyu süreyi tam bölmeli. Bölmezse koşu `round(duration/dt)`
    # adımda biter ve son an `duration`dan farklı olur; o zaman iki farklı
    # ana ait durumlar karşılaştırılır ve mertebe ölçümü sessizce anlamsız
    # çıkar (gözlenen etki: mertebe 4 yerine ~2, hata 1e5 kat büyük).
    bad = [
        float(dt)
        for dt in steps
        if abs(round(duration / dt) * dt - duration) > 1e-12 * max(duration, 1.0)
    ]
    if bad:
        raise ValueError(f"adım boyu süreyi tam bölmeli; duration={duration} için {bad} bölmüyor")

    errors = np.zeros(steps.size)
    parts: dict[str, list[float]] = {"position": [], "velocity": [], "angle": []}
    for i, dt in enumerate(steps):
        result = sim.run(duration=duration, dt=float(dt), state0=state0, log_interval=duration)
        # Referans, koşunun **gerçekten** bittiği anda değerlendirilir.
        t_final = float(result.t[-1])
        _, x_ref, _ = solve_reference(sim, state0, t_final, t_eval=[t_final], rtol=rtol, atol=atol)
        errors[i], comp = _final_error(result, x_ref[-1])
        for key, value in comp.items():
            parts[key].append(value)

    ratios = steps[:-1] / steps[1:]
    orders = np.log(errors[:-1] / errors[1:]) / np.log(ratios)
    return ConvergenceResult(
        dts=steps,
        errors=errors,
        orders=orders,
        components={k: np.asarray(v) for k, v in parts.items()},
    )
