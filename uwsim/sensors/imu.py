"""IMU: jiroskop + ivmeölçer (SIM_SPEC_2 2.1).

**İvmeölçer ivme değil özgül kuvvet ölçer.** Gövde orijininde:

    f_b = v̇_b + ω_b × v_b − R(q)ᵀ · g_n ,    g_n = [0, 0, g]  (NED, z aşağı)

Hareketsiz ve yatay bir araçta `f_b = [0, 0, −g]`: gövde z ekseni aşağı
baktığı için "yukarı" yönü −z'dir ve ivmeölçer yerçekimine karşı tepkiyi
ölçer. Bu işaret en sık yapılan hatadır; `test_t15_sensor_noise.py` onu
hareketsiz araçta doğrudan sınar.

IMU gövde orijninde değilse (`position = r_imu ≠ 0`) kol etkisi eklenir:

    f_imu = f_b + ω̇_b × r_imu + ω_b × (ω_b × r_imu)

`ω̇_b` türev fonksiyonundan gelir (`TruthView.nu_dot`); **sayısal türev
alınmaz**, çünkü sayısal türev gürültüyü yükseltir ve modelin kendi
bilgisini çöpe atar.

Hata modeli (her iki üçlü için):

    ölçüm = (I + diag(scale) + misalignment) · (gerçek + bias) + beyaz gürültü

`bias` rastgele yürür (bias instability); yürüyüş **yalnızca dış döngüde**,
örnek başına bir kez ilerletilir. Ardından doyma ve kuantizasyon uygulanır.

**Datasheet dönüşümü.** Datasheet ARW'yi `°/√h`, VRW'yi `m/s/√h` verir.
Buradaki `noise_density` alanları **SI kökünde** beklenir
(`rad/s/√Hz`, `m/s²/√Hz`); dönüşüm için `deg_per_sqrt_hour_to_si`
kullanılır. Örnek başına sapma `σ_c/√Δt`'dir ve bu dönüşüm
`white_sigma` içinde tek bir yerde yapılır.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.core.frames import cross3
from uwsim.sensors.base import (
    AxisErrors,
    BiasRandomWalk,
    quantize,
    saturate,
    white_sigma,
)


@dataclass
class TriadErrors:
    """Üç eksenli bir atalet sensörünün hata modeli.

    Attributes:
        noise_density: Beyaz gürültü yoğunluğu, SI kökünde (jiro:
            `rad/s/√Hz`, ivmeölçer: `m/s²/√Hz`).
        bias_density: Bias rastgele yürüyüş yoğunluğu (jiro: `rad/s/√s`).
        bias0: Başlangıç bias'ı (sabit kısım, kalibrasyon artığı).
        axes: Ölçek faktörü ve eksen hizalanmasızlığı.
        limit: Doyma sınırı (simetrik) ya da None.
        lsb: Kuantizasyon adımı ya da 0.
    """

    noise_density: float = 0.0
    bias_density: float = 0.0
    bias0: np.ndarray = field(default_factory=lambda: np.zeros(3))
    axes: AxisErrors = field(default_factory=AxisErrors)
    limit: float | None = None
    lsb: float = 0.0

    def __post_init__(self) -> None:
        self.bias0 = np.asarray(self.bias0, dtype=float).reshape(3)
        if self.noise_density < 0.0 or self.bias_density < 0.0:
            raise ValueError("gürültü yoğunlukları negatif olamaz")


@dataclass
class Imu:
    """Jiroskop + ivmeölçer, tek bir örnekleme oranında.

    İki ayrı ölçüm yayınlar: `<ad>.gyro` (rad/s) ve `<ad>.accel` (m/s²).
    Beyan edilen `sigma`, beyaz gürültünün örnek başına sapmasıdır; bias
    belirsizliği **beyan edilmez** (gerçek bir IMU da etmez) ve bu,
    kestirimcinin bias'ı durum olarak taşımak zorunda olmasının sebebidir.
    """

    name: str = "imu"
    rate_hz: float = 200.0
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    gyro: TriadErrors = field(default_factory=TriadErrors)
    accel: TriadErrors = field(default_factory=TriadErrors)
    latency: float = 0.0
    jitter: float = 0.0
    _gyro_bias: BiasRandomWalk = field(init=False, repr=False)
    _accel_bias: BiasRandomWalk = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self.position = np.asarray(self.position, dtype=float).reshape(3)
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")
        self._gyro_bias = BiasRandomWalk(self.gyro.bias_density, 3, self.gyro.bias0)
        self._accel_bias = BiasRandomWalk(self.accel.bias_density, 3, self.accel.bias0)

    def reset(self) -> None:
        """Bias durumunu başlangıç değerine döndürür (determinizm için)."""
        self._gyro_bias = BiasRandomWalk(self.gyro.bias_density, 3, self.gyro.bias0)
        self._accel_bias = BiasRandomWalk(self.accel.bias_density, 3, self.accel.bias0)

    @property
    def dt(self) -> float:
        return 1.0 / float(self.rate_hz)

    def specific_force(self, truth, env) -> np.ndarray:
        """Gerçek özgül kuvvet, IMU konumunda (m/s²).

        Varsayımlar: gövde rijit, IMU gövdeye sıkı bağlı, titreşim yok.
        """
        nu_dot = np.asarray(truth.nu_dot, dtype=float)
        omega = np.asarray(truth.omega_b, dtype=float)
        v_b = np.asarray(truth.v_b, dtype=float)
        g_b = truth.rotation.T @ np.array([0.0, 0.0, float(env.g)])
        f_b = nu_dot[0:3] + cross3(omega, v_b) - g_b
        r = self.position
        if r.any():
            omega_dot = nu_dot[3:6]
            f_b = f_b + cross3(omega_dot, r) + cross3(omega, cross3(omega, r))
        return f_b

    def _corrupt(self, truth_vec, errors: TriadErrors, bias: BiasRandomWalk, rng) -> np.ndarray:
        b = bias.advance(self.dt, rng)
        out = errors.axes.apply(np.asarray(truth_vec, dtype=float) + b)
        if errors.noise_density > 0.0:
            out = out + rng.normal(0.0, white_sigma(errors.noise_density, self.dt), 3)
        return quantize(saturate(out, errors.limit), errors.lsb)

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        sigma_g = white_sigma(self.gyro.noise_density, self.dt) if self.gyro.noise_density else 0.0
        sigma_a = (
            white_sigma(self.accel.noise_density, self.dt) if self.accel.noise_density else 0.0
        )
        gyro = self._corrupt(truth.omega_b, self.gyro, self._gyro_bias, rng)
        accel = self._corrupt(self.specific_force(truth, env), self.accel, self._accel_bias, rng)
        return [
            Measurement(f"{self.name}.gyro", t, gyro, sigma=np.full(3, sigma_g)),
            Measurement(f"{self.name}.accel", t, accel, sigma=np.full(3, sigma_a)),
        ]

    @property
    def gyro_bias(self) -> np.ndarray:
        """O andaki gerçek jiro bias'ı -- yalnızca çözümleme ve T31 için."""
        return self._gyro_bias.value.copy()

    @property
    def accel_bias(self) -> np.ndarray:
        """O andaki gerçek ivmeölçer bias'ı -- yalnızca çözümleme için."""
        return self._accel_bias.value.copy()
