"""Zemin geometrisi: düz, eğimli ve yükseklik haritası (SIM_SPEC_2 5.2).

`EnvParams.altitude()` zeminden **dikey** yüksekliği verir ve docstring'i
zeminin düz varsayıldığını yazar. Akustik sensörler (altimetre, DVL) ise
**ışın boyunca** mesafe ölçer; eğimli zeminde bu ikisi farklıdır ve fark
şartname Madde 4.2.1'in (eğimli/engebeli zemin) doğrudan sonucudur.

Bu modül o farkı taşıyacak arayüzü M6b'de kurar: sensörler `ray_range` ve
`cone_range` üzerinden ölçer, zemin modelinin düz mü eğimli mi olduğunu
bilmezler. M12 eğimli zemini ekleyince sensör kodu değişmez.

İşaret kuralı: NED, z aşağı pozitif. Zemin derinliği `depth_at(x, y)`
pozitif bir sayıdır; araç ondan yukarıdaysa irtifa pozitiftir.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

import numpy as np

#: Işın zemine hiç değmiyorsa dönen değer.
NO_RETURN = float("inf")

#: Koni taramasında kullanılan yön sayısı (analitik çözümü olmayan zeminler).
_CONE_SAMPLES = 24


class Seabed(Protocol):
    """Zemin modeli."""

    def depth_at(self, x: float, y: float) -> float:
        """Verilen yatay konumda zemin derinliği (m, NED +z)."""
        ...

    def ray_range(self, origin_n, direction_n) -> float:
        """Işın boyunca zemine mesafe (m); değmiyorsa `inf`."""
        ...


def _unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float).reshape(3)
    n = float(np.linalg.norm(v))
    if n == 0.0:
        raise ValueError("yön vektörü sıfır olamaz")
    return v / n


def _cone_directions(axis_n, half_angle: float, n: int = _CONE_SAMPLES) -> np.ndarray:
    """Koni yüzeyindeki ve ekseni içeren yönler (deterministik).

    Yalnızca eksen + koni **yüzeyi** taranır: düz ve tek eğimli zeminlerde
    en kısa dönüş daima bu kümede olur (iç bölgede yerel bir minimum yoktur).
    Girintili bir zeminde bu bir yaklaşımdır ve `cone_range` docstring'inde
    böyle belirtilmiştir.
    """
    axis = _unit(axis_n)
    if half_angle <= 0.0:
        return axis.reshape(1, 3)
    # Eksene dik iki birim vektör.
    tmp = np.array([1.0, 0.0, 0.0])
    if abs(float(axis @ tmp)) > 0.9:
        tmp = np.array([0.0, 1.0, 0.0])
    e1 = _unit(np.cross(axis, tmp))
    e2 = np.cross(axis, e1)
    phi = np.arange(n) * (2.0 * math.pi / n)
    rim = (
        math.cos(half_angle) * axis[None, :]
        + math.sin(half_angle) * (np.cos(phi)[:, None] * e1[None, :])
        + math.sin(half_angle) * (np.sin(phi)[:, None] * e2[None, :])
    )
    return np.vstack([axis.reshape(1, 3), rim])


class SeabedBase:
    """`cone_range` için genel (taramalı) uygulama."""

    def cone_range(self, origin_n, axis_n, half_angle: float = 0.0) -> float:
        """Koni içindeki **en kısa** dönüş (ilk eko).

        Echo sounder huzmesi bir koni içinde yayılır ve ilk dönüş en yakın
        noktadan gelir; eğimli zeminde bu dikey mesafe **değildir**.

        Girintili (çok değerli) zeminlerde taramalı uygulama bir
        yaklaşımdır: eksen ve koni yüzeyi taranır.
        """
        best = NO_RETURN
        for d in _cone_directions(axis_n, float(half_angle)):
            r = self.ray_range(origin_n, d)
            if r < best:
                best = r
        return best

    def altitude(self, p_n) -> float:
        """Dikey irtifa (m): zemin derinliği − z."""
        p = np.asarray(p_n, dtype=float).reshape(3)
        return float(self.depth_at(p[0], p[1]) - p[2])


@dataclass(frozen=True)
class FlatSeabed(SeabedBase):
    """Sabit derinlikte düz zemin.

    `cone_range` analitik olarak çözülür: düzleme mesafe `h / d_z` olduğundan
    en kısa dönüş `d_z`'nin koni içindeki **en büyük** değerinde elde edilir,
    yani eksen eğimi `tilt` ve koni yarı açısı `α` için
    `h / cos(max(tilt − α, 0))`. Eksen dikeyden `α`'dan az eğikse koni
    dikeyi içerir ve en kısa dönüş tam olarak dikey mesafedir.
    """

    depth: float

    def __post_init__(self) -> None:
        if not np.isfinite(self.depth):
            raise ValueError("zemin derinliği sonlu olmalı")

    def depth_at(self, x: float, y: float) -> float:
        return float(self.depth)

    def ray_range(self, origin_n, direction_n) -> float:
        o = np.asarray(origin_n, dtype=float).reshape(3)
        d = _unit(direction_n)
        h = float(self.depth) - float(o[2])
        if d[2] <= 0.0:
            return NO_RETURN  # ışın yukarı bakıyor
        if h < 0.0:
            return NO_RETURN  # araç zeminin altında
        return h / d[2]

    def cone_range(self, origin_n, axis_n, half_angle: float = 0.0) -> float:
        o = np.asarray(origin_n, dtype=float).reshape(3)
        axis = _unit(axis_n)
        h = float(self.depth) - float(o[2])
        if h < 0.0:
            return NO_RETURN
        tilt = math.acos(float(np.clip(axis[2], -1.0, 1.0)))
        best_tilt = max(tilt - float(half_angle), 0.0)
        if best_tilt >= math.pi / 2.0:
            return NO_RETURN
        return h / math.cos(best_tilt)


@dataclass(frozen=True)
class SlopedSeabed(SeabedBase):
    """Düzlemsel eğimli zemin (M12).

    `depth = depth0 + grad·(x − x0, y − y0)`. `gradient` birim yatay mesafe
    başına derinlik artışıdır (pozitif = kuzeye/doğuya doğru derinleşir).
    """

    depth0: float
    gradient: np.ndarray
    origin_xy: np.ndarray = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        grad = np.asarray(self.gradient, dtype=float).reshape(2)
        org = (
            np.zeros(2)
            if self.origin_xy is None
            else np.asarray(self.origin_xy, dtype=float).reshape(2)
        )
        grad.setflags(write=False)
        org.setflags(write=False)
        object.__setattr__(self, "gradient", grad)
        object.__setattr__(self, "origin_xy", org)

    def depth_at(self, x: float, y: float) -> float:
        dx = float(x) - float(self.origin_xy[0])
        dy = float(y) - float(self.origin_xy[1])
        return float(self.depth0 + self.gradient[0] * dx + self.gradient[1] * dy)

    def ray_range(self, origin_n, direction_n) -> float:
        """Düzlem-ışın kesişimi (kapalı form).

        Zemin düzlemi: `z = d0 + gx·(x−x0) + gy·(y−y0)`. Işın
        `p(s) = o + s·d`. Kesişim `s`'de lineerdir.
        """
        o = np.asarray(origin_n, dtype=float).reshape(3)
        d = _unit(direction_n)
        gx, gy = float(self.gradient[0]), float(self.gradient[1])
        num = self.depth_at(o[0], o[1]) - o[2]
        den = d[2] - gx * d[0] - gy * d[1]
        if abs(den) < 1e-15:
            return NO_RETURN  # ışın zemine paralel
        s = num / den
        return float(s) if s > 0.0 else NO_RETURN

    @property
    def normal(self) -> np.ndarray:
        """Zemine **dik** birim vektör, zeminden araca doğru (NED).

        Düzlem `gx·x + gy·y − z + c = 0` olduğundan normal
        `(−gx, −gy, 1)/√(1+|g|²)`; eğim sıfırken tam olarak dikey.
        """
        gx, gy = float(self.gradient[0]), float(self.gradient[1])
        vec = np.array([-gx, -gy, 1.0])
        return vec / math.sqrt(1.0 + gx * gx + gy * gy)

    def cone_range(self, origin_n, axis_n, half_angle: float = 0.0) -> float:
        """Koni içindeki en kısa dönüş -- **kapalı form**.

        Düz zeminin analitik çözümünün (`FlatSeabed.cone_range`) eğimli
        genellemesi. Mesafe `r = h_dik / (d·n)` olduğundan en kısa dönüş
        `d·n`'in koni içindeki **en büyük** değerinde elde edilir: eksen
        ile normal arasındaki açı `φ` ise ulaşılabilecek en küçük açı
        `max(φ − α, 0)` ve

            `r = h_dik / cos(max(φ − α, 0))`.

        Taban sınıfının taramalı uygulaması bir yaklaşımdır ve bu
        kapalı formdan 1.7e-4 bağıl farkla ayrılıyordu; o fark eğimi
        sıfırlayınca düz zemine **birebir** indirgeme iddiasını
        bozuyordu (T40). Girintili (çok değerli) zeminler için tarama
        hâlâ doğru araç; düzlem için değil.
        """
        o = np.asarray(origin_n, dtype=float).reshape(3)
        axis = _unit(axis_n)
        normal = self.normal
        # Dikey boşluk -> dik mesafe: normalin z bileşeniyle ölçeklenir.
        gap = self.depth_at(o[0], o[1]) - o[2]
        if gap < 0.0:
            return NO_RETURN  # araç zeminin altında
        perpendicular = gap * float(normal[2])
        angle = math.acos(float(np.clip(np.dot(axis, normal), -1.0, 1.0)))
        best = max(angle - float(half_angle), 0.0)
        if best >= math.pi / 2.0:
            return NO_RETURN
        return perpendicular / math.cos(best)


def seabed_from_env(env) -> Seabed | None:
    """Ortamdan zemin modeli üretir.

    `env.extra["seabed_model"]` varsa o kullanılır (M12); yoksa
    `env.flat_depth` tanımlıysa düz zemin; o da yoksa None (zemin yok).
    """
    model = dict(getattr(env, "extra", {}) or {}).get("seabed_model")
    if model is not None:
        return model
    if getattr(env, "flat_depth", None) is None:
        return None
    return FlatSeabed(float(env.flat_depth))
