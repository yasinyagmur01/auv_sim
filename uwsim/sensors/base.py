"""`SensorSource` protokolü, RNG disiplini ve gürültü yardımcıları.

`ForceSource`'un aynası (SIM_SPEC 11, SIM_SPEC_2 Bölüm 2): sensörler bir
listeye eklenen bileşenlerdir, `uwsim` çekirdeğinde satır değiştirmeden
takılıp çıkarılır.

**RNG disiplini (SIM_SPEC_2 1.2).** Gürültü yalnızca dış döngüde, örnek
başına bir kez çekilir; `derivative()` saf kalır. Her sensörün kendi akışı
vardır ve akış **sensör adının hash'inden** türetilir, listedeki sırasından
değil -- böylece listeye yeni bir sensör eklemek var olanların gürültüsünü
kaydırmaz (determinizm kırılmaz, eski koşular yeniden üretilebilir).

**Datasheet dönüşümü.** Datasheet'ler gürültüyü spektral yoğunluk olarak
verir (jiro için ARW `°/√h`, ivmeölçer için VRW `m/s/√h`). Örnek başına
standart sapma `σ_sample = σ_c / √Δt`'dir ve bu dönüşüm `white_sigma`
içinde **tek bir yerde** yapılır. Yanlış yapılırsa gürültü örnekleme
oranıyla sessizce ölçeklenir ve kestirimci oranı değiştirince bozulur
(T15 bunu iki farklı oranda sınar).
"""

from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from typing import Protocol

import numpy as np

from uwsim.core.bus import Measurement


class SensorSource(Protocol):
    """Belirli bir oranda ölçüm üreten bileşen.

    `sample` gerçek durumu okur ama **veri yoluna yalnızca `Measurement`
    koyar**; otonomi yığını gerçek durumu hiç görmez (T16).
    """

    name: str
    rate_hz: float

    def sample(self, t: float, state, vehicle, env, rng) -> list[Measurement]:
        """O andaki ölçüm(ler). Boş liste dönebilir (ör. kilit yok)."""
        ...


def sensor_rng(seed: int | None, name: str) -> np.random.Generator:
    """Sensör adından türetilmiş bağımsız RNG akışı.

    Ad hash'i kullanılır, liste sırası değil: yeni bir sensör eklemek var
    olanların akışını kaydırmaz. `seed=None` ise gürültü yine deterministik
    olur (tohum 0); "rastgele tohum" diye bir şey yoktur, çünkü determinizm
    SIM_SPEC 2.3'te pazarlık edilemez.
    """
    digest = hashlib.sha256(name.encode("utf-8")).digest()[:8]
    tag = int.from_bytes(digest, "big")
    return np.random.default_rng(np.random.SeedSequence([int(seed or 0), tag]))


def white_sigma(density: float, dt: float) -> float:
    """Spektral yoğunluktan örnek başına standart sapma: `σ_c / √Δt`.

    Args:
        density: Gürültü yoğunluğu, SI kökünde (jiro: rad/s/√Hz,
            ivmeölçer: m/s²/√Hz). Datasheet `°/√h` veriyorsa önce
            `deg_per_sqrt_hour_to_si` ile çevir.
        dt: Örnekleme aralığı (s).

    Bu fonksiyon, bütün sensörlerin beyaz gürültüsünün geçtiği **tek**
    yerdir. İki farklı oranla örneklenen aynı sensörün aynı fiziksel
    gürültüyü taşıdığı T15 ile sınanır.
    """
    if dt <= 0:
        raise ValueError("dt pozitif olmalı")
    return float(density) / np.sqrt(float(dt))


def random_walk_sigma(density: float, dt: float) -> float:
    """Rastgele yürüyüş (bias instability) için adım başına sapma: `σ_rw · √Δt`.

    Args:
        density: Bias rastgele yürüyüş yoğunluğu (ör. rad/s/√s).
        dt: Adım aralığı (s).
    """
    if dt <= 0:
        raise ValueError("dt pozitif olmalı")
    return float(density) * np.sqrt(float(dt))


def deg_per_sqrt_hour_to_si(value: float) -> float:
    """Jiro ARW: `°/√h` -> `rad/s/√Hz`.

    `1 °/√h = (π/180) / 60 rad/s/√Hz` (√h = 60 √s).
    """
    return float(value) * (np.pi / 180.0) / 60.0


@dataclass
class BiasRandomWalk:
    """Rastgele yürüyen bias (jiro/ivmeölçer bias kararsızlığı).

    Durumu kendisi taşır ve **yalnızca dış döngüde** ilerletilir; türev
    fonksiyonuna hiç girmez.
    """

    density: float
    size: int = 3
    initial: np.ndarray | None = None
    value: np.ndarray = field(init=False)

    def __post_init__(self) -> None:
        if self.initial is None:
            self.value = np.zeros(int(self.size))
        else:
            self.value = np.asarray(self.initial, dtype=float).reshape(int(self.size)).copy()

    def advance(self, dt: float, rng: np.random.Generator) -> np.ndarray:
        """Bias'ı bir adım ilerletir ve yeni değerini döner."""
        if self.density > 0.0:
            self.value = self.value + rng.normal(
                0.0, random_walk_sigma(self.density, dt), self.value.size
            )
        return self.value

    def reset(self) -> None:
        self.value = np.zeros(self.value.size)


def quantize(value, lsb: float):
    """En küçük anlamlı basamağa yuvarlama. `lsb <= 0` ise değişiklik yok."""
    if lsb is None or lsb <= 0.0:
        return value
    return np.round(np.asarray(value, dtype=float) / lsb) * lsb


def saturate(value, limit):
    """Simetrik doyma. `limit` None ise değişiklik yok."""
    if limit is None:
        return value
    lim = np.abs(np.asarray(limit, dtype=float))
    return np.clip(np.asarray(value, dtype=float), -lim, lim)


@dataclass(frozen=True)
class AxisErrors:
    """Üç eksenli bir sensörün deterministik eksen hataları.

    `measured = (I + scale + misalignment) · true + bias + gürültü`

    `scale` köşegen (ölçek faktörü hatası), `misalignment` köşegen dışı
    (eksen hizalanmasızlığı). İkisi bir matriste toplanır; ayrı tutulmaları
    yalnızca konfigürasyonun okunurluğu içindir.
    """

    scale: np.ndarray = field(default_factory=lambda: np.zeros(3))
    misalignment: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))

    def matrix(self) -> np.ndarray:
        """`I + diag(scale) + misalignment`."""
        s = np.asarray(self.scale, dtype=float).reshape(3)
        m = np.asarray(self.misalignment, dtype=float).reshape(3, 3)
        return np.eye(3) + np.diag(s) + m

    def apply(self, vec) -> np.ndarray:
        return self.matrix() @ np.asarray(vec, dtype=float).reshape(3)
