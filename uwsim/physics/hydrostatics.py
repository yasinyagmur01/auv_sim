"""Hidrostatik: ağırlık, kaldırma ve τ_hs (SIM_SPEC 4.6).

İşaret kuralı (SIM_SPEC Bölüm 3): yerçekimi NED'de `[0, 0, +W]`, kaldırma
NED'de `[0, 0, −B]`. Bütün dış kuvvetler denklemin sağ tarafında toplam kuvvet
olarak yazılır.

Tam batmış hâlde `V_sub = V_total` ve `r_b = r_b0` sabittir. Yüzeye yakın
(M3) `V_sub(h)` ve `r_b(h)` bir tablodan lineer interpolasyonla okunur;
tablo `tools/submerged_volume_table.py` ile çevrimdışı üretilir.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from uwsim.core.frames import cross3, rotation_matrix


@dataclass(frozen=True, eq=False)
class SubmergedTable:
    """`V_sub(h)` ve `r_b(h)` tablosu, lineer interpolasyonla.

    `h`, referans noktasının derinliğidir (NED z); batmış bölge `z_b > −h`
    kabulüyle üretilmiştir.

    Varsayımlar (SIM_SPEC 4.6):
        * Tablo φ = θ = 0 için üretilmiştir; küçük roll/pitch açılarında
          geçerli kabul edilir. Büyük açılarda sonuç fizikseldir ama doğru
          değildir -- araç yana yatmışken su hattı farklı bir kesit keser.
        * Tablo sınırlarının dışında uç değerler kullanılır (derinde tam
          batık, yüzeyin üstünde sıfır hacim).
        * Hacim yalnızca sızdırmaz hacimleri ve katı parçaları içerir.
    """

    h: np.ndarray
    v_sub: np.ndarray
    r_b: np.ndarray

    def __post_init__(self) -> None:
        h = np.asarray(self.h, dtype=float).reshape(-1)
        v = np.asarray(self.v_sub, dtype=float).reshape(-1)
        rb = np.asarray(self.r_b, dtype=float).reshape(-1, 3)
        if not (len(h) == len(v) == len(rb)):
            raise ValueError("tablo sütunlarının uzunlukları eşit olmalı")
        if len(h) < 2:
            raise ValueError("tabloda en az iki dilim olmalı")
        if np.any(np.diff(h) <= 0):
            raise ValueError("tablodaki h sütunu kesin artan olmalı")
        if np.any(v < 0):
            raise ValueError("batmış hacim negatif olamaz")
        for name, arr in (("h", h), ("v_sub", v), ("r_b", rb)):
            arr.setflags(write=False)
            object.__setattr__(self, name, arr)

    @property
    def v_total(self) -> float:
        """Tablodaki en büyük hacim (tam batık)."""
        return float(self.v_sub[-1])

    def lookup(self, depth: float) -> tuple[float, np.ndarray]:
        """Verilen derinlik için (V_sub, r_b). Tablo dışında uçlara kırpılır."""
        d = float(depth)
        v = float(np.interp(d, self.h, self.v_sub))
        rb = np.array([float(np.interp(d, self.h, self.r_b[:, i])) for i in range(3)])
        return v, rb

    @classmethod
    def from_rows(cls, rows) -> SubmergedTable:
        """(n, 5) dizi: `h_m, v_sub_m3, rb_x, rb_y, rb_z`."""
        rows = np.asarray(rows, dtype=float)
        if rows.ndim != 2 or rows.shape[1] != 5:
            raise ValueError(f"tablo (n, 5) olmalı, {rows.shape} geldi")
        order = np.argsort(rows[:, 0])
        rows = rows[order]
        return cls(h=rows[:, 0], v_sub=rows[:, 1], r_b=rows[:, 2:5])

    @classmethod
    def from_csv(cls, path: str | Path) -> SubmergedTable:
        """`tools/submerged_volume_table.py` çıktısını okur."""
        path = Path(path)
        if not path.is_file():
            raise FileNotFoundError(f"batmış hacim tablosu yok: {path}")
        with path.open("r", encoding="utf-8", newline="") as fh:
            lines = [ln for ln in fh if not ln.lstrip().startswith("#")]
        reader = csv.reader(lines)
        header = next(reader)
        expected = ["h_m", "v_sub_m3", "rb_x", "rb_y", "rb_z"]
        if [c.strip() for c in header] != expected:
            raise ValueError(f"{path}: sütunlar {expected} olmalı, {header} geldi")
        return cls.from_rows([[float(v) for v in row] for row in reader if row])


def weight(mass: float, g: float) -> float:
    """W = m·g (N)."""
    return float(mass) * float(g)


def buoyancy(rho: float, g: float, v_sub: float) -> float:
    """B = ρ·g·V_sub (N).

    Varsayım: `V_sub` yalnızca sızdırmaz hacimleri ve katı parçaları içerir.
    Su dolan boşluklar sayılmaz (SIM_SPEC 4.6, sızdırmazlık uyarısı).
    """
    return float(rho) * float(g) * float(v_sub)


def hydrostatic_wrench_raw(
    q, mass: float, v_sub: float, r_g, r_b, rho: float, g: float, r_mat=None
):
    """τ_hs (6×1): ağırlık ve kaldırmanın kuvvet + moment toplamı.

        f_g_b = R(q)ᵀ · [0, 0,  W]
        f_b_b = R(q)ᵀ · [0, 0, −B]
        τ_hs  = [ f_g_b + f_b_b ; r_g × f_g_b + r_b × f_b_b ]

    Args:
        q: Birim kuaterniyon [qw, qx, qy, qz], gövde -> NED.
        mass: Kütle (kg).
        v_sub: Batmış hacim (m³).
        r_g: Ağırlık merkezi, gövde çerçevesi (m).
        r_b: Kaldırma merkezi, gövde çerçevesi (m).
        rho: Su yoğunluğu (kg/m³).
        g: Yerçekimi ivmesi (m/s²).
        r_mat: Hazır R(q); verilirse yeniden hesaplanmaz (adım döngüsü için).

    Varsayımlar:
        * `q` birim kuaterniyondur.
        * Araç tam batmıştır; serbest yüzey etkisi yoktur.
        * Basıncın derinlikle değişimi hacmi değiştirmez (gövde sıkışmaz).
    """
    r_t = (rotation_matrix(q) if r_mat is None else np.asarray(r_mat)).T
    r_g = np.asarray(r_g, dtype=float).reshape(3)
    r_b = np.asarray(r_b, dtype=float).reshape(3)
    f_g_b = r_t @ np.array([0.0, 0.0, weight(mass, g)])
    f_b_b = r_t @ np.array([0.0, 0.0, -buoyancy(rho, g, v_sub)])

    out = np.zeros(6)
    out[0:3] = f_g_b + f_b_b
    out[3:6] = cross3(r_g, f_g_b) + cross3(r_b, f_b_b)
    return out


def submerged_state(vehicle, depth: float | None) -> tuple[float, np.ndarray]:
    """Verilen derinlik için (V_sub, r_b).

    Araçta batmış hacim tablosu varsa ve derinlik biliniyorsa tablodan
    interpolasyonla okunur; yoksa tam batmış kabul edilir.
    """
    table = getattr(vehicle, "submerged_table", None)
    if table is None or depth is None:
        return vehicle.volume, vehicle.r_b
    return table.lookup(depth)


def hydrostatic_wrench(
    q,
    vehicle,
    env,
    depth: float | None = None,
    v_sub: float | None = None,
    r_b=None,
    r_mat=None,
) -> np.ndarray:
    """`VehicleParams` + `EnvParams` ile τ_hs.

    `v_sub` / `r_b` açıkça verilmezse: araçta batmış hacim tablosu varsa ve
    `depth` biliniyorsa tablodan okunur, aksi hâlde araç tam batmış kabul
    edilir.
    """
    if v_sub is None or r_b is None:
        v_tab, rb_tab = submerged_state(vehicle, depth)
        v_sub = v_tab if v_sub is None else v_sub
        r_b = rb_tab if r_b is None else r_b
    return hydrostatic_wrench_raw(
        q, vehicle.mass, v_sub, vehicle.r_g, r_b, env.rho, env.g, r_mat=r_mat
    )
