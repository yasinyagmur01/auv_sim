"""Akıntı alanı: derinliğe bağlı profil ve zamanla değişim (M12).

M0–M4'te akıntı NED'de **sabit ve üniform**du (karar 31). Gerçek bir
limanda akıntı derinlikle değişir (yüzeyde rüzgâr sürüklemesi, dipte
sürtünme) ve zamanla salınır.

**Geriye uyum ödün verilmez.** `UniformCurrent` tam olarak eski
davranıştır ve `env.extra`da profil yoksa kod eski yolu kullanır --
yeni bir dal değil, **aynı** dal. T41 mevcut T6'nın birebir geçtiğini
doğrular: üniform akıntı bir özel hâl olarak korunur, yeniden
uygulanmaz.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol, runtime_checkable

import numpy as np


@runtime_checkable
class CurrentProfile(Protocol):
    """NED'de akıntı hızı veren bileşen."""

    def velocity(self, t: float, depth: float) -> np.ndarray:
        """`v_c_n` (3,) -- NED'de akıntı hızı (m/s)."""
        ...


@dataclass(frozen=True)
class UniformCurrent:
    """Sabit ve üniform akıntı: M0–M4 davranışının birebir karşılığı."""

    current_n: np.ndarray

    def __post_init__(self) -> None:
        vec = np.array(np.asarray(self.current_n, dtype=float).reshape(3))
        vec.setflags(write=False)
        object.__setattr__(self, "current_n", vec)

    def velocity(self, t: float, depth: float) -> np.ndarray:
        return self.current_n


@dataclass(frozen=True)
class ShearCurrent:
    """Derinliğe bağlı kayma profili.

    `v(h) = v_yüzey · (1 − h/H)^p + v_dip · (h/H)^p` biçiminde değil;
    daha yaygın ve daha az parametreli olan **güç yasası** kullanılır:

        `v(h) = v_dip + (v_yüzey − v_dip) · (1 − h/H)^p`

    `p = 1` doğrusal, `p = 1/7` klasik sınır tabakası profili. `h > H`
    için dip değeri sabit kalır (ekstrapolasyon yok: tablonun dışında
    uydurmak, M3'ün batmış hacim tablosunda da reddedilen şey).
    """

    surface: np.ndarray
    bottom: np.ndarray
    depth_scale: float
    exponent: float = 1.0

    def __post_init__(self) -> None:
        for name in ("surface", "bottom"):
            vec = np.array(np.asarray(getattr(self, name), dtype=float).reshape(3))
            vec.setflags(write=False)
            object.__setattr__(self, name, vec)
        if self.depth_scale <= 0.0:
            raise ValueError("depth_scale pozitif olmalı")
        if self.exponent <= 0.0:
            raise ValueError("exponent pozitif olmalı")

    def velocity(self, t: float, depth: float) -> np.ndarray:
        ratio = min(1.0, max(0.0, float(depth) / self.depth_scale))
        weight = (1.0 - ratio) ** self.exponent
        return self.bottom + (self.surface - self.bottom) * weight


@dataclass(frozen=True)
class GustCurrent:
    """Zamanla salınan akıntı (gust).

    `v(t, h) = taban(t, h) · (1 + a·sin(2π f t + φ))`. Çarpımsal biçim
    seçildi çünkü akıntı yön değiştirmeden şiddet değiştirir; toplamsal
    bir gust sıfır akıntıda bile akıntı üretirdi.
    """

    base: CurrentProfile
    amplitude: float = 0.2
    frequency: float = 0.05
    phase: float = 0.0

    def __post_init__(self) -> None:
        if not 0.0 <= self.amplitude < 1.0:
            raise ValueError("amplitude [0, 1) aralığında olmalı; 1 ve üstü akıntıyı ters çevirir")

    def velocity(self, t: float, depth: float) -> np.ndarray:
        factor = 1.0 + self.amplitude * math.sin(
            2.0 * math.pi * self.frequency * float(t) + self.phase
        )
        return self.base.velocity(t, depth) * factor


def profile_from_env(env) -> CurrentProfile | None:
    """`env.extra["current_profile"]` varsa onu döner, yoksa `None`.

    `None` dönmesi "akıntı yok" demek **değil**: çağıran o durumda
    `env.current_n`'i kullanır, yani eski yol. Bu, geriye uyumun
    uygulanma biçimi.
    """
    return dict(getattr(env, "extra", {}) or {}).get("current_profile")


def current_at(env, t: float, depth: float) -> np.ndarray:
    """O an ve o derinlikte akıntı (m/s).

    Profil yoksa `env.current_n` döner -- **aynı dizi nesnesi**, kopya
    değil, böylece eski yol tek bir ek işlem bile yapmaz.
    """
    profile = profile_from_env(env)
    if profile is None:
        return env.current_n
    return np.asarray(profile.velocity(t, depth), dtype=float).reshape(3)
