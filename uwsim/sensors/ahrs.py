"""AHRS -- yönelim ve kerteriz referans sistemi.

Yarışma sınıfı araçların çoğunda ham IMU yerine (ya da yanında) **yönelim
çıktısı veren** bir modül bulunur: dahili bir füzyon filtresi IMU +
manyetometreyi birleştirip doğrudan roll/pitch/yaw verir. Bu sensör onu
modeller.

**Neden ayrı bir sensör olarak var.** M8'de kontrol katmanı, kestirimciden
**bağımsız** olarak sınanmak zorundadır: kontrolcü ile kestirimci aynı anda
devreye girerse bir salınımın hangisinden geldiği ayırt edilemez. Çözüm
"kontrolcüye gerçek durumu vermek" **değildir** -- bu T16'yı ihlal eder ve
mimariyi bozar. Çözüm **ideal sensör** kullanmaktır: gürültüsüz, gecikmesiz
bir AHRS, yığın hâlâ yalnızca veri yolunu görürken mükemmel yönelim verir.
M9b'de ESKF devreye girince bu sensör çıkarılır ve M8'in bütün testleri
yeniden koşulur (T32).

Hata modeli:

* **Açı gürültüsü** (rad), eksen başına.
* **Kerteriz bias'ı** (rad): manyetik sapma hatasının karşılığı. Roll/pitch
  bias'ından ayrı tutulur, çünkü kerteriz hatası manyetiktir ve çok daha
  büyüktür (derecelerce), roll/pitch ise yerçekimi referanslıdır (onda bir
  derece).
* **Bant genişliği**: dahili filtre hızlı dönüşleri geciktirir; birinci
  derece gecikme olarak `tau_filter` ile modellenir.

Dahili füzyonun **kendi** hataları (manyetik bozulmada kerteriz kayması,
hızlı manevrada yönelim hatası) modellenmez: o, modellemek istediğimiz
şeyin ta kendisidir ve M9'da ESKF ile açıkça kurulur. Bu sensörü "gerçek
AHRS" sanmak hata olur; adı gereği bir **referans** sistemidir.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.sensors.base import white_sigma


@dataclass
class Ahrs:
    """Yönelim (ve açısal hız) çıktısı veren füzyon modülü.

    Attributes:
        angle_sigma: Roll/pitch açı gürültüsü (rad, örnek başına).
        heading_sigma: Kerteriz gürültüsü (rad, örnek başına).
        heading_bias: Kerteriz sabit hatası (rad) -- manyetik sapma artığı.
        rate_density: Açısal hız gürültü yoğunluğu (`rad/s/√Hz`).
        tau_filter: Dahili filtrenin zaman sabiti (s). 0 = ideal.
    """

    name: str = "ahrs"
    rate_hz: float = 50.0
    angle_sigma: float = 0.0
    heading_sigma: float = 0.0
    heading_bias: float = 0.0
    rate_density: float = 0.0
    tau_filter: float = 0.0
    latency: float = 0.0
    jitter: float = 0.0
    _filtered: np.ndarray | None = field(init=False, repr=False, default=None)

    def __post_init__(self) -> None:
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")
        if self.tau_filter < 0.0:
            raise ValueError("tau_filter negatif olamaz")
        self.reset()

    def reset(self) -> None:
        self._filtered = None

    @property
    def dt(self) -> float:
        return 1.0 / float(self.rate_hz)

    @property
    def ideal(self) -> bool:
        """Hiç hata taşımıyor mu (M8'in izole kontrol testleri için)."""
        return (
            self.angle_sigma == 0.0
            and self.heading_sigma == 0.0
            and self.heading_bias == 0.0
            and self.rate_density == 0.0
            and self.tau_filter == 0.0
            and self.latency == 0.0
        )

    def _filter(self, euler: np.ndarray) -> np.ndarray:
        """Birinci derece gecikme. Kerteriz sarmalı doğru ele alınır.

        Açıları doğrudan filtrelemek ±π geçişinde 2π'lik bir sıçrama üretir;
        fark `wrap_angle` ile sarılarak filtrelenir.
        """
        if self.tau_filter <= 0.0:
            return euler
        if self._filtered is None:
            self._filtered = euler.copy()
            return self._filtered
        alpha = self.dt / (self.tau_filter + self.dt)
        delta = euler - self._filtered
        delta[2] = wrap_angle(delta[2])
        self._filtered = self._filtered + alpha * delta
        self._filtered[2] = wrap_angle(self._filtered[2])
        return self._filtered

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        euler = np.asarray(truth.euler, dtype=float).copy()
        euler = self._filter(euler).copy()
        euler[2] = wrap_angle(euler[2] + self.heading_bias)

        sigma = np.array([self.angle_sigma, self.angle_sigma, self.heading_sigma])
        if sigma.any():
            euler = euler + rng.normal(0.0, 1.0, 3) * sigma
            euler[2] = wrap_angle(euler[2])

        rate = np.asarray(truth.omega_b, dtype=float).copy()
        sigma_rate = white_sigma(self.rate_density, self.dt) if self.rate_density else 0.0
        if sigma_rate:
            rate = rate + rng.normal(0.0, sigma_rate, 3)

        return [
            Measurement(f"{self.name}.euler", t, euler, sigma=sigma),
            Measurement(f"{self.name}.rate", t, rate, sigma=np.full(3, sigma_rate)),
        ]


def wrap_angle(angle):
    """Açıyı `(−π, π]` aralığına sarar.

    Kerteriz kontrolünün temel yardımcısı: 350° ile 10° arasındaki fark
    −20°dir, +340° değil. Bu sarma yapılmazsa kontrolcü uzun yoldan döner.
    """
    a = np.asarray(angle, dtype=float)
    out = -(np.mod(-a + np.pi, 2.0 * np.pi) - np.pi)
    return float(out) if np.ndim(angle) == 0 else out
