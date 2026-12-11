"""STL -> V_sub(h), r_b(h) tablosu üreten çevrimdışı araç (SIM_SPEC 8.2).

Geometri kuralı (SIM_SPEC Bölüm 3 ve 4.6):
    * Gövde çerçevesinde z **aşağı** pozitiftir, orijin aracın referans noktası.
    * `h`, referans noktasının derinliğidir (NED z). Su yüzeyi dünya z = 0'dadır.
    * Gövde üzerindeki `z_b` noktası dünya z = h + z_b'dedir, yani
      **batmış bölge `z_b > −h`**'dir.
    * Tablo φ = θ = 0 için üretilir; küçük roll/pitch açılarında geçerli
      kabul edilir (SIM_SPEC 4.6 varsayımı).

İki yol vardır:
    * **Mesh yolu** (`mesh_table`): kapalı (watertight) STL'i her su seviyesinde
      yatay düzlemle keser, trimesh ile hacim ve hacim merkezi hesaplar.
    * **Analitik yol** (`box_table`, `horizontal_cylinder_table`): STL olmadan
      çalışır, mesh yolunu doğrulamak için referans üretir (T7b).

Kullanım:
    python tools/submerged_volume_table.py --stl hull.stl --out table.csv
    python tools/submerged_volume_table.py --box 0.6 0.4 0.2 --out box.csv
    python tools/submerged_volume_table.py --cylinder 0.1 0.8 --out cyl.csv
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

#: CSV sütun adları (SIM_SPEC 8.2).
COLUMNS = ("h_m", "v_sub_m3", "rb_x", "rb_y", "rb_z")

#: Varsayılan dilim sayısı.
DEFAULT_SLICES = 201


class MeshError(ValueError):
    """Mesh kapalı değil ya da okunamadı."""


# --------------------------------------------------------------------------- #
# Analitik şekiller (STL olmadan çalışır; mesh yolunun referansı)
# --------------------------------------------------------------------------- #


def box_submerged(h: float, length: float, width: float, height: float):
    """Referans noktasında merkezlenmiş dikdörtgen prizma için (V_sub, r_b).

    Gövde z'si `−height/2 .. +height/2` aralığındadır. Batmış dilim
    `z_b > −h` bölgesidir.
    """
    half = height / 2.0
    top = -min(h, half)  # batmış bölgenin üst sınırı (gövde z'si)
    top = max(top, -half)
    if top >= half:
        return 0.0, np.zeros(3)
    v_sub = length * width * (half - top)
    return v_sub, np.array([0.0, 0.0, 0.5 * (top + half)])


def horizontal_cylinder_submerged(h: float, radius: float, length: float):
    """Gövde x ekseni boyunca yatay silindir için (V_sub, r_b).

    Kesit, y-z düzleminde orijinde merkezlenmiş `radius` yarıçaplı dairedir.
    Batmış alan, `z_b = −h` kirişinin altında (z_b büyük tarafta) kalan daire
    parçasıdır:

        A = R²·arccos(c/R) − c·√(R² − c²),   c = −h
        z̄ = (2/3)·(R² − c²)^{3/2} / A
    """
    c = -float(h)
    r = float(radius)
    if c <= -r:
        return float(np.pi * r * r * length), np.zeros(3)
    if c >= r:
        return 0.0, np.zeros(3)
    root = np.sqrt(max(r * r - c * c, 0.0))
    area = r * r * np.arccos(np.clip(c / r, -1.0, 1.0)) - c * root
    if area <= 0.0:
        return 0.0, np.zeros(3)
    z_bar = (2.0 / 3.0) * root**3 / area
    return float(area * length), np.array([0.0, 0.0, float(z_bar)])


def _h_grid(half_height: float, n: int, margin: float = 1.1) -> np.ndarray:
    span = half_height * margin
    return np.linspace(-span, span, int(n))


def box_table(length: float, width: float, height: float, n: int = DEFAULT_SLICES):
    """Analitik kutu tablosu: (n, 5) dizi, sütunlar `COLUMNS`."""
    rows = []
    for h in _h_grid(height / 2.0, n):
        v, rb = box_submerged(h, length, width, height)
        rows.append([h, v, *rb])
    return np.asarray(rows, dtype=float)


def horizontal_cylinder_table(radius: float, length: float, n: int = DEFAULT_SLICES):
    """Analitik yatay silindir tablosu: (n, 5) dizi."""
    rows = []
    for h in _h_grid(radius, n):
        v, rb = horizontal_cylinder_submerged(h, radius, length)
        rows.append([h, v, *rb])
    return np.asarray(rows, dtype=float)


# --------------------------------------------------------------------------- #
# Mesh yolu
# --------------------------------------------------------------------------- #


def load_mesh(path: str | Path):
    """STL'i okur ve kapalı (watertight) olduğunu doğrular."""
    try:
        import trimesh
    except ImportError as exc:  # pragma: no cover
        raise MeshError(
            "mesh yolu için trimesh gerekli: python -m pip install 'uwsim[mesh]'"
        ) from exc

    mesh = trimesh.load_mesh(str(path))
    if not isinstance(mesh, trimesh.Trimesh):
        raise MeshError(f"{path}: tek bir yüzey mesh'i bekleniyordu")
    if not mesh.is_watertight:
        raise MeshError(
            f"{path}: mesh kapalı (watertight) değil; hacim hesaplanamaz. "
            f"CAD'de kabuk yerine katı gövde dışa aktar."
        )
    return mesh


def mesh_submerged(mesh, h: float):
    """Bir su seviyesi için (V_sub, r_b); mesh'i `z_b = −h` düzlemiyle keser."""
    c = -float(h)
    if c <= float(mesh.bounds[0][2]):  # düzlem gövdenin tamamen altında -> tam batık
        return float(abs(mesh.volume)), np.asarray(mesh.center_mass, dtype=float)
    if c >= float(mesh.bounds[1][2]):  # tamamen suyun üstünde
        return 0.0, np.zeros(3)

    sliced = mesh.slice_plane(plane_origin=[0.0, 0.0, c], plane_normal=[0.0, 0.0, 1.0], cap=True)
    if sliced is None or len(sliced.faces) == 0:
        return 0.0, np.zeros(3)
    volume = float(abs(sliced.volume))
    if volume <= 0.0:
        return 0.0, np.zeros(3)
    return volume, np.asarray(sliced.center_mass, dtype=float)


def mesh_table(mesh, n: int = DEFAULT_SLICES, h_values=None):
    """Mesh'ten (n, 5) tablo üretir. `h_values` verilmezse gövde sınırlarından türetilir."""
    if h_values is None:
        z_lo, z_hi = float(mesh.bounds[0][2]), float(mesh.bounds[1][2])
        pad = 0.05 * max(z_hi - z_lo, 1e-9)
        h_values = np.linspace(-(z_hi + pad), -(z_lo - pad), int(n))
    rows = []
    for h in np.asarray(h_values, dtype=float):
        v, rb = mesh_submerged(mesh, float(h))
        rows.append([h, v, *rb])
    return np.asarray(rows, dtype=float)


# --------------------------------------------------------------------------- #
# CSV
# --------------------------------------------------------------------------- #


def write_table(path: str | Path, rows) -> Path:
    """Tabloyu `h_m, v_sub_m3, rb_x, rb_y, rb_z` sütunlarıyla CSV'ye yazar."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = np.asarray(rows, dtype=float)
    if rows.ndim != 2 or rows.shape[1] != 5:
        raise ValueError(f"tablo (n, 5) olmalı, {rows.shape} geldi")
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write("# source: sim (tools/submerged_volume_table.py)\n")
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(COLUMNS)
        for row in rows:
            w.writerow([f"{v:.17g}" for v in row])
    return path


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="V_sub(h), r_b(h) tablosu üret")
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--stl", help="kapalı gövde STL yolu")
    src.add_argument("--box", nargs=3, type=float, metavar=("L", "W", "H"), help="analitik kutu")
    src.add_argument(
        "--cylinder", nargs=2, type=float, metavar=("R", "L"), help="analitik yatay silindir"
    )
    p.add_argument("--out", required=True, help="çıktı CSV yolu")
    p.add_argument("--slices", type=int, default=DEFAULT_SLICES, help="dilim sayısı")
    args = p.parse_args(argv)

    if args.stl:
        rows = mesh_table(load_mesh(args.stl), n=args.slices)
    elif args.box:
        rows = box_table(*args.box, n=args.slices)
    else:
        rows = horizontal_cylinder_table(*args.cylinder, n=args.slices)

    out = write_table(args.out, rows)
    print(f"yazıldı: {out}  ({len(rows)} dilim, V_max = {rows[:, 1].max():.6f} m^3)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
