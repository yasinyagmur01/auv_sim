"""Derinlik (basınç) sensörü (SIM_SPEC_2 2.2).

    p_m   = p_atm + ρ_true·g·(z_sensor + η_din) + ½·ρ_true·u_r²·k_dyn + b_p + n_p
    z_est = (p_m − p_atm) / (ρ_assumed · g)

Dört ayrı hata kaynağı vardır ve dördü de gerçektir:

1. **ρ uyumsuzluğu.** Araç `ρ_assumed = 1000` ile programlanıp denizde
   (`ρ_true = 1025`) koşarsa derinliği sistematik olarak **%2.5 yanlış**
   okur; 10 m'de 25 cm. Tamamen yazılımsal bir hata, sahada fark edilmesi
   zor, ve kare içinde yüzeye çıkma puanını etkileyecek büyüklükte.
   Simülasyonun yakalaması gereken tam olarak budur.
2. **Dinamik basınç.** Sensör portu akışa bakıyorsa `½ρu²` eklenir; 1 m/s'de
   ~5 cm. `k_dyn = 0` ideal statik port, `k_dyn = 1` tam durma noktası.
   Bağıl hız kullanılır (akıntı içinde sürüklenen araç basınç görmez).
3. **Sensör konumu.** Sensör gövde orijninde değilse (`position`) araç
   eğildiğinde okunan derinlik değişir: `z_sensor = (p_n + R·r)[2]`.
4. **Dalga basıncı** (M12). Dalga altındaki basınç dalgalanması okumayı
   `η_din = a·cosh(k(d−z))/cosh(kd)·cos(θ)` kadar sallar: tepe altında
   daha derin, çukur altında daha sığ okunur. Yüzeye yakın bu terim
   ~`η`, derine doğru sönüyor ama **hızlı sönmüyor**: düzenli
   H = 0.5 m, T = 4 s dalgasında 0.15 m'de ±0.24 m, 5 m'de ±0.07 m
   (düzensiz denizde bu, tek tek tepelere göre değişir; Hs yalnızca
   dağılımın ölçeğidir). Yüzeye çıkış eşiği
   0.35 m olduğu için bu, eşiğin %70'i kadar bir salınımdır ve puanın
   70'i o karara bağlıdır (HANDOVER §6 madde 6, karar 222).

Çıktı iki ölçümdür: `<ad>` (m, araç yazılımının gördüğü derinlik) ve
`<ad>.pressure` (Pa, ham sensör çıktısı). İkisini ayrı yayınlamak,
ρ uyumsuzluğunun hangi katmanda doğduğunu görünür kılar.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.core.simulator import relative_velocity
from uwsim.environment.waves import fluid_velocity_n, wave_pressure_head
from uwsim.sensors.base import BiasRandomWalk, quantize, white_sigma

#: Standart atmosfer basıncı (Pa). Mutlak basınç sensörü bunu ölçer ve
#: araç yazılımı çıkarır; yanlış atmosfer varsayımı sabit bir ofset üretir.
P_ATM = 101325.0


@dataclass
class DepthSensor:
    """Basınç tabanlı derinlik sensörü.

    Attributes:
        rho_assumed: Araç yazılımının **varsaydığı** su yoğunluğu. None ise
            ortamın gerçek değeri kullanılır (ideal kalibrasyon).
        p_atm_assumed: Araç yazılımının varsaydığı atmosfer basıncı.
        noise_density: Basınç gürültü yoğunluğu (`Pa/√Hz`).
        bias_pa: Sabit basınç ofseti (Pa).
        bias_density: Ofsetin rastgele yürüyüşü (`Pa/√s`) -- sıcaklık sürüklenmesi.
        k_dyn: Dinamik basınç katsayısı (0 = ideal statik port).
        lsb_pa: Basınç kuantizasyon adımı (Pa).
        position: Sensörün gövde çerçevesindeki konumu (m).
    """

    name: str = "depth"
    rate_hz: float = 20.0
    rho_assumed: float | None = None
    p_atm_assumed: float = P_ATM
    noise_density: float = 0.0
    bias_pa: float = 0.0
    bias_density: float = 0.0
    k_dyn: float = 0.0
    lsb_pa: float = 0.0
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    latency: float = 0.0
    jitter: float = 0.0
    _bias: BiasRandomWalk = field(init=False, repr=False)

    def __post_init__(self) -> None:
        self.position = np.asarray(self.position, dtype=float).reshape(3)
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")
        if self.rho_assumed is not None and self.rho_assumed <= 0.0:
            raise ValueError("rho_assumed pozitif olmalı")
        self._bias = BiasRandomWalk(self.bias_density, 1, [self.bias_pa])

    def reset(self) -> None:
        self._bias = BiasRandomWalk(self.bias_density, 1, [self.bias_pa])

    @property
    def dt(self) -> float:
        return 1.0 / float(self.rate_hz)

    def sensor_position(self, truth) -> np.ndarray:
        """Sensörün NED konumu (m). Dalga basıncı yatay konuma da bağlı."""
        p_n = np.asarray(truth.p_n, dtype=float).reshape(3)
        if not self.position.any():
            return p_n
        return p_n + truth.rotation @ self.position

    def sensor_depth(self, truth) -> float:
        """Sensörün bulunduğu noktanın gerçek derinliği (m)."""
        if not self.position.any():
            return float(truth.depth)
        return float(self.sensor_position(truth)[2])

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        p_sensor = self.sensor_position(truth)
        z_true = float(p_sensor[2])
        rho_true = float(env.rho)
        g = float(env.g)

        p = P_ATM + rho_true * g * z_true
        # Dalganın dinamik basıncı: ortam dalgasızsa birebir sıfırdır.
        head = wave_pressure_head(env, t, p_sensor)
        if head:
            p += rho_true * g * head
        if self.k_dyn:
            fluid = fluid_velocity_n(env, t, p_sensor)
            nu_r = relative_velocity(truth.nu, truth.q, fluid, r_mat=truth.rotation)
            speed = float(np.linalg.norm(nu_r[0:3]))
            p += 0.5 * rho_true * speed * speed * self.k_dyn
        p += float(self._bias.advance(self.dt, rng)[0])
        sigma_p = white_sigma(self.noise_density, self.dt) if self.noise_density else 0.0
        if sigma_p:
            p += float(rng.normal(0.0, sigma_p))
        p = float(quantize(p, self.lsb_pa))

        rho_assumed = rho_true if self.rho_assumed is None else float(self.rho_assumed)
        z_meas = (p - self.p_atm_assumed) / (rho_assumed * g)
        sigma_z = sigma_p / (rho_assumed * g)

        return [
            Measurement(self.name, t, [z_meas], sigma=[sigma_z]),
            Measurement(f"{self.name}.pressure", t, [p], sigma=[sigma_p]),
        ]

    def depth_bias_from_density(self, env, z_true: float) -> float:
        """ρ uyumsuzluğunun o derinlikte yarattığı sistematik hata (m).

        Çözümleme ve test içindir: `z_meas − z_true = z_true·(ρ_true/ρ_var − 1)`
        (gürültü, ofset ve dinamik basınç yoksa).
        """
        rho_assumed = float(env.rho) if self.rho_assumed is None else float(self.rho_assumed)
        return float(z_true) * (float(env.rho) / rho_assumed - 1.0)
