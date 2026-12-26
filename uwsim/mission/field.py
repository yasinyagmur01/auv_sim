"""Saha geometrisi: kareler, varış noktası, sınırlar.

Şartname bazı ölçüleri sonradan açıklayacak. Bilinmeyen her değer
`source: "TBD — şartname"` ile işaretlenir ve **tahmin edilmiş olduğu
görünür kalır**; sessizce makul bir sayı koymak, o sayının ölçülmüş gibi
rapora girmesine yol açar.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

#: Sınır kararındaki varsayılan histerezis (m). Sınırda gürültü yüzünden
#: "içinde / dışında" kararının titremesini engeller.
DEFAULT_HYSTERESIS = 0.25


@dataclass(frozen=True)
class Square:
    """Eksenleri döndürülebilir kare bölge.

    Kenar uzunluğu `size`; merkez `(x, y)`; `heading` karenin yerel x
    ekseninin NED kuzeyinden sapması (rad).
    """

    name: str
    x: float
    y: float
    size: float
    heading: float = 0.0
    hysteresis: float = DEFAULT_HYSTERESIS
    source: str = "TBD — şartname"

    def __post_init__(self) -> None:
        if self.size <= 0.0:
            raise ValueError(f"{self.name}: kenar uzunluğu pozitif olmalı")
        if self.hysteresis < 0.0:
            raise ValueError(f"{self.name}: histerezis negatif olamaz")
        if self.hysteresis >= self.size / 2.0:
            raise ValueError(
                f"{self.name}: histerezis {self.hysteresis} m, yarım kenardan "
                f"({self.size / 2.0} m) küçük olmalı; yoksa kareye girmek imkânsız"
            )

    @property
    def center(self) -> np.ndarray:
        return np.array([self.x, self.y], dtype=float)

    def local(self, point) -> np.ndarray:
        """Noktayı karenin yerel çerçevesine döndürür."""
        rel = np.asarray(point, dtype=float)[:2] - self.center
        c, s = math.cos(-self.heading), math.sin(-self.heading)
        return np.array([c * rel[0] - s * rel[1], s * rel[0] + c * rel[1]])

    def signed_distance(self, point) -> float:
        """Kare sınırına işaretli mesafe: içeride negatif, dışarıda pozitif.

        Chebyshev (sonsuz norm) metriği: kare için doğru olan budur.
        Öklit uzaklığı köşelerde yanlış karar verir.
        """
        local = np.abs(self.local(point))
        return float(np.max(local) - self.size / 2.0)

    def clamp(self, point) -> np.ndarray:
        """Noktaya en yakın, karenin içinde ya da sınırında kalan nokta (NED)."""
        x, y = np.clip(self.local(point), -self.size / 2.0, self.size / 2.0)
        c, s = math.cos(self.heading), math.sin(self.heading)
        return self.center + np.array([c * x - s * y, s * x + c * y])

    def inside(self, point, previously_inside: bool = False) -> bool:
        """Histerezisli içeride/dışarıda kararı.

        Girmek için `−h`, çıkmak için `+h` eşiği: sınırda gürültülü bir
        konum kestirimi kararı titretmez. Histerezis olmadan sınırda
        duran bir araç durum makinesini saniyede onlarca kez
        tetikleyebilir.
        """
        distance = self.signed_distance(point)
        return distance < self.hysteresis if previously_inside else distance < -self.hysteresis

    def corners(self) -> np.ndarray:
        """Dört köşe, NED'de; `(4, 2)`."""
        half = self.size / 2.0
        local = np.array([[+half, +half], [+half, -half], [-half, -half], [-half, +half]])
        c, s = math.cos(self.heading), math.sin(self.heading)
        rot = np.array([[c, -s], [s, c]])
        return (local @ rot.T) + self.center


@dataclass(frozen=True)
class FieldGeometry:
    """Yarışma sahası."""

    name: str
    squares: tuple[Square, ...]
    arrival: np.ndarray
    start: np.ndarray
    bottom_depth: float
    bounds: tuple[float, float, float, float]  # x_min, x_max, y_min, y_max
    sources: dict[str, str] = field(default_factory=dict)

    def square(self, name: str) -> Square:
        for sq in self.squares:
            if sq.name == name:
                return sq
        raise KeyError(f"kare bulunamadı: {name!r} (var olanlar: {[s.name for s in self.squares]})")

    def within_bounds(self, point) -> bool:
        x, y = np.asarray(point, dtype=float)[:2]
        x_min, x_max, y_min, y_max = self.bounds
        return bool(x_min <= x <= x_max and y_min <= y <= y_max)

    def unknown_values(self) -> tuple[str, ...]:
        """`TBD` ile işaretli alanların listesi.

        Rapor bu listeyi basar; saha ölçüleri açıklanınca neyin
        güncellenmesi gerektiği tek yerden görünür.
        """
        out = [key for key, src in self.sources.items() if "TBD" in src]
        out += [f"squares.{sq.name}" for sq in self.squares if "TBD" in sq.source]
        return tuple(sorted(out))


def load_field(path: str | Path) -> FieldGeometry:
    """Saha YAML'ını okur."""
    raw: dict[str, Any] = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    squares = tuple(
        Square(
            name=str(node["name"]),
            x=float(node["x"]),
            y=float(node["y"]),
            size=float(node["size"]),
            heading=math.radians(float(node.get("heading_deg", 0.0))),
            hysteresis=float(node.get("hysteresis", DEFAULT_HYSTERESIS)),
            source=str(node.get("source", "TBD — şartname")),
        )
        for node in raw["squares"]
    )
    bounds = raw["bounds"]
    return FieldGeometry(
        name=str(raw.get("name", Path(path).stem)),
        squares=squares,
        arrival=np.array([float(raw["arrival"]["x"]), float(raw["arrival"]["y"])]),
        start=np.array([float(raw["start"]["x"]), float(raw["start"]["y"])]),
        bottom_depth=float(raw["bottom_depth"]),
        bounds=(
            float(bounds["x_min"]),
            float(bounds["x_max"]),
            float(bounds["y_min"]),
            float(bounds["y_max"]),
        ),
        sources={str(k): str(v) for k, v in (raw.get("sources") or {}).items()},
    )
