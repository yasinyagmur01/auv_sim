"""Manyetometre -- Oto Kerteriz'in girdisi (SIM_SPEC_2 2.6).

Şartname Madde 7.2.2 **Oto Kerteriz**'i zorunlu tutar. Manyetometre ham
manyetik alan vektörünü gövde çerçevesinde ölçer:

    m_b = S_soft · (R(q)ᵀ · m_n + b_hard) + n_m

Kerteriz **bu modülde hesaplanmaz**: eğim telafisi (tilt compensation)
yönelim bilgisi gerektirir ve yönelim kestirimcinin işidir. Ham vektör
yayınlanır; dönüştürmeyi yığın yapar. Bu bilinçli bir sınır: sensörün
kendi çıktısını yorumlaması, kestirimcinin hatasını sensöre taşır.

Üç gerçek bozucu:

1. **Hard iron** (`b_hard`): araçtaki kalıcı mıknatıslanma -- gövde
   çerçevesinde **sabit** bir ofset. Kalibrasyonla çıkarılır, artığı kalır.
2. **Soft iron** (`S_soft`): demir parçaların alanı büküp ölçeklemesi --
   gövde çerçevesinde sabit bir **matris**.
3. **İtici akımı.** İticiler çalışırken çektiği akım manyetik alan üretir;
   etkisi akımla (yaklaşık itkinin büyüklüğüyle) orantılıdır ve **kerterizi
   komutla ilintili** hâle getirir. Bu, en can sıkıcı gerçek hatadır: araç
   döndüğü anda pusula de kayar. `current_coupling` ile modellenir ve
   katsayı ölçümle bulunmalıdır (`source: YER TUTUCU`).

Alan vektörü `m_n` ortamdan ya da (declination, inclination, strength)
üçlüsünden kurulur. Manyetik sapma (declination) gerçek kuzey ile manyetik
kuzey arasındaki açıdır; yarışma sahası için haritadan okunur.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.sensors.base import white_sigma

#: Türkiye kıyıları için tipik büyüklükler (yer tutucu; sahada ölçülecek).
DEFAULT_FIELD_NT = 47000.0
DEFAULT_INCLINATION = math.radians(57.0)
DEFAULT_DECLINATION = math.radians(5.5)


def field_ned(
    strength: float = DEFAULT_FIELD_NT,
    inclination: float = DEFAULT_INCLINATION,
    declination: float = DEFAULT_DECLINATION,
) -> np.ndarray:
    """NED'de manyetik alan vektörü.

    Args:
        strength: Toplam alan şiddeti (nT ya da herhangi bir tutarlı birim).
        inclination: Eğim açısı (rad); kuzey yarımkürede pozitif = aşağı.
        declination: Sapma açısı (rad); manyetik kuzeyin gerçek kuzeyden
            doğuya sapması.

    NED'de z aşağı olduğu için pozitif eğim pozitif z bileşeni verir.
    """
    ci, si = math.cos(inclination), math.sin(inclination)
    return float(strength) * np.array([ci * math.cos(declination), ci * math.sin(declination), si])


@dataclass
class Magnetometer:
    """Üç eksenli manyetometre.

    Attributes:
        field_n: NED'de alan vektörü. None ise `field_ned()` varsayılanı.
        hard_iron: Gövde çerçevesinde sabit ofset (alanla aynı birimde).
        soft_iron: 3x3 çarpan matrisi. None ise birim matris.
        noise_density: Beyaz gürültü yoğunluğu (`birim/√Hz`).
        current_coupling: İtici itkisinin toplam büyüklüğü başına alan
            bozulması (gövde çerçevesinde vektör, `birim/N`).
    """

    name: str = "mag"
    rate_hz: float = 20.0
    field_n: np.ndarray | None = None
    hard_iron: np.ndarray = field(default_factory=lambda: np.zeros(3))
    soft_iron: np.ndarray | None = None
    noise_density: float = 0.0
    current_coupling: np.ndarray = field(default_factory=lambda: np.zeros(3))
    latency: float = 0.0
    jitter: float = 0.0

    def __post_init__(self) -> None:
        self.field_n = (
            field_ned()
            if self.field_n is None
            else np.asarray(self.field_n, dtype=float).reshape(3)
        )
        self.hard_iron = np.asarray(self.hard_iron, dtype=float).reshape(3)
        self.current_coupling = np.asarray(self.current_coupling, dtype=float).reshape(3)
        self.soft_iron = (
            np.eye(3) if self.soft_iron is None else np.asarray(self.soft_iron, float).reshape(3, 3)
        )
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")

    @property
    def dt(self) -> float:
        return 1.0 / float(self.rate_hz)

    @property
    def strength(self) -> float:
        return float(np.linalg.norm(self.field_n))

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        m_b = truth.rotation.T @ np.asarray(self.field_n, dtype=float)
        if self.current_coupling.any():
            load = float(np.sum(np.abs(np.asarray(truth.f_thr, dtype=float))))
            m_b = m_b + self.current_coupling * load
        out = self.soft_iron @ (m_b + self.hard_iron)
        sigma = white_sigma(self.noise_density, self.dt) if self.noise_density else 0.0
        if sigma:
            out = out + rng.normal(0.0, sigma, 3)
        return [Measurement(f"{self.name}.field", t, out, sigma=np.full(3, sigma))]
