"""Altimetre / iskandil -- Oto İrtifa'nın girdisi (SIM_SPEC_2 2.3).

Şartname Madde 7.2.2 **Oto İrtifa**'yı zorunlu tutar; bu sensör o halkanın
girdisidir. Tek huzmeli bir echo sounder modellenir.

Gerçekçiliğin üç kaynağı:

1. **Huzme konisi.** Huzme bir koni içinde yayılır (yarı açı `half_angle`)
   ve ilk eko **en yakın** noktadan gelir. Araç eğikse ya da zemin eğimliyse
   bu, dikey mesafe **değildir**. Düz zeminde kapalı form:
   `r = h / cos(max(tilt − α, 0))` -- eksen dikeyden `α`'dan az eğikse koni
   dikeyi içerir ve dönüş tam olarak dikey mesafedir.
2. **Menzil kapısı.** `[min_range, max_range]` dışında ölçüm **yoktur**:
   `valid=False` döner. Sıfır ya da son değeri döndürmek en sinsi hata
   kaynağıdır (kontrolcü bunu gerçek bir ölçüm sanar).
3. **Kayıp dönüş.** Yumuşak çamurda ya da dik eğimde eko kaybolur;
   `dropout` olasılığıyla ölçüm düşer.

Ayrıca çözünürlük (`lsb`) ve ölçüm gürültüsü. Gürültü mesafeyle artar
(`noise_fraction`), çünkü akustik ölçümün hatası yol uzunluğuyla büyür.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.environment.seabed import NO_RETURN, seabed_from_env
from uwsim.sensors.base import quantize


@dataclass
class Altimeter:
    """Aşağı bakan tek huzmeli altimetre.

    Attributes:
        half_angle: Huzme yarı açısı (rad). 0 = ideal kalem huzme.
        direction: Huzme ekseni, gövde çerçevesinde (varsayılan aşağı = +z).
        min_range, max_range: Menzil kapısı (m).
        sigma: Sabit ölçüm gürültüsü (m).
        noise_fraction: Mesafeye oranlı ek gürültü (boyutsuz).
        dropout: Ölçüm başına kayıp dönüş olasılığı.
        lsb: Çözünürlük (m).
    """

    name: str = "altimeter"
    rate_hz: float = 10.0
    half_angle: float = 0.0
    direction: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 1.0]))
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    min_range: float = 0.3
    max_range: float = 50.0
    sigma: float = 0.0
    noise_fraction: float = 0.0
    dropout: float = 0.0
    lsb: float = 0.0
    latency: float = 0.0
    jitter: float = 0.0

    def __post_init__(self) -> None:
        self.direction = np.asarray(self.direction, dtype=float).reshape(3)
        self.position = np.asarray(self.position, dtype=float).reshape(3)
        if np.linalg.norm(self.direction) == 0.0:
            raise ValueError("huzme yönü sıfır olamaz")
        self.direction = self.direction / np.linalg.norm(self.direction)
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")
        if self.min_range < 0.0 or self.max_range <= self.min_range:
            raise ValueError("0 <= min_range < max_range olmalı")
        if not 0.0 <= self.dropout <= 1.0:
            raise ValueError("dropout [0, 1] aralığında olmalı")

    def true_range(self, truth, env) -> float:
        """Gürültüsüz gerçek eğik mesafe (m); dönüş yoksa `inf`."""
        seabed = seabed_from_env(env)
        if seabed is None:
            return NO_RETURN
        origin = np.asarray(truth.p_n, dtype=float) + truth.rotation @ self.position
        axis_n = truth.rotation @ self.direction
        return float(seabed.cone_range(origin, axis_n, self.half_angle))

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        r_true = self.true_range(truth, env)
        in_gate = np.isfinite(r_true) and self.min_range <= r_true <= self.max_range
        lost = self.dropout > 0.0 and bool(rng.random() < self.dropout)

        if not in_gate or lost:
            detail = NO_RETURN if not np.isfinite(r_true) else r_true
            return [
                Measurement(
                    self.name,
                    t,
                    [float(detail) if np.isfinite(detail) else self.max_range],
                    valid=False,
                    sigma=[0.0],
                )
            ]

        sigma = float(np.hypot(self.sigma, self.noise_fraction * r_true))
        r = r_true + (float(rng.normal(0.0, sigma)) if sigma > 0.0 else 0.0)
        r = float(quantize(max(r, 0.0), self.lsb))
        return [Measurement(self.name, t, [r], valid=True, sigma=[sigma])]
