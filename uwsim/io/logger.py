"""Koşu çıktısı: CSV + meta veri.

Her çıktı dosyasının meta verisinde `source: sim` alanı bulunur
(SIM_SPEC 1, Şartname Madde 7.3.1 ve 7.3.2.3: Komuta Kontrol ekranında simüle
veri tespiti maç puanını sıfırlar). CSV'nin ilk satırı da `# source: sim` ile
başlar, böylece dosya tek başına taşındığında bile kaynağı belli olur.

**Determinizm.** Çıktı dosyaları duvar saati zamanı içermez; aynı
konfigürasyon + aynı seed iki koşuda bit bit aynı dosyaları üretir (T12).
Koşunun ne zaman yapıldığı dosya sisteminin mtime'ından okunur.
"""

from __future__ import annotations

import csv
import hashlib
import json
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import numpy as np

from uwsim import SOURCE_TAG, __version__
from uwsim.core.simulator import WRENCH_LABELS, SimResult

#: Durum sütunları (CSV sırası).
STATE_COLUMNS = (
    "x",
    "y",
    "z",
    "qw",
    "qx",
    "qy",
    "qz",
    "u",
    "v",
    "w",
    "p",
    "q",
    "r",
)
NU_DOT_COLUMNS = ("du", "dv", "dw", "dp", "dq", "dr")

#: Kayan nokta biçimi: `repr` ile birebir gidiş-dönüş sağlar, platformdan
#: bağımsız olarak aynı metni verir.
_FMT = "{:.17g}"


def _fmt(x: float) -> str:
    return _FMT.format(float(x))


def thruster_columns(result: SimResult) -> list[str]:
    """İtici itki sütunları (`f_<ad>`); itici yoksa boş liste."""
    n = int(result.states.shape[1]) - len(STATE_COLUMNS)
    if n <= 0:
        return []
    names = result.thruster_names or tuple(f"t{i}" for i in range(n))
    return [f"f_{names[i]}" for i in range(n)]


def columns(result: SimResult) -> list[str]:
    """CSV sütun adları: durum, itici itkileri, ivme, toplam kuvvet ve döküm."""
    cols = ["t", *STATE_COLUMNS, *thruster_columns(result), *NU_DOT_COLUMNS]
    cols += [f"tau_total_{a}" for a in WRENCH_LABELS]
    for name in sorted(result.forces):
        cols += [f"tau_{name}_{a}" for a in WRENCH_LABELS]
    return cols


def write_csv(path: str | Path, result: SimResult) -> Path:
    """Koşuyu CSV'ye yazar (kuvvet dökümü dahil) ve yolu döner."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    names = sorted(result.forces)
    total = result.total

    with path.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write(f"# source: {SOURCE_TAG}\n")
        writer = csv.writer(fh, lineterminator="\n")
        writer.writerow(columns(result))
        for i in range(len(result.t)):
            row = [_fmt(result.t[i])]
            row += [_fmt(v) for v in result.states[i]]
            row += [_fmt(v) for v in result.nu_dot[i]]
            row += [_fmt(v) for v in total[i]]
            for name in names:
                row += [_fmt(v) for v in result.forces[name][i]]
            writer.writerow(row)
    return path


def build_metadata(
    result: SimResult,
    vehicle,
    env,
    seed: int | None = None,
    extra: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Çıktının meta verisi. `source: sim` alanı zorunludur."""
    meta: dict[str, Any] = {
        "source": SOURCE_TAG,
        "uwsim_version": __version__,
        "vehicle": {"name": vehicle.name, "config_hash": vehicle.config_hash},
        "environment": {
            "name": env.name,
            "config_hash": env.config_hash,
            "rho": env.rho,
            "g": env.g,
            "current_n": list(map(float, env.current_n)),
            "flat_depth": env.flat_depth,
        },
        "run": {
            "integrator": "rk4",
            "dt": result.dt,
            "log_interval": result.log_interval,
            "duration": float(result.t[-1] - result.t[0]) if len(result.t) else 0.0,
            "n_rows": int(len(result.t)),
            "dof_mask": [bool(b) for b in result.dof_mask],
            "seed": seed,
        },
        "force_sources": sorted(result.forces),
        "thrusters": list(result.thruster_names),
        "columns": columns(result),
    }
    if extra:
        meta["extra"] = dict(extra)
    meta["run_id"] = _run_id(meta)
    return meta


def _run_id(meta: Mapping[str, Any]) -> str:
    """Koşuyu tanımlayan deterministik kimlik (duvar saati içermez)."""
    blob = json.dumps(meta, sort_keys=True, ensure_ascii=False, default=str)
    return hashlib.sha256(blob.encode("utf-8")).hexdigest()[:16]


def write_metadata(path: str | Path, meta: Mapping[str, Any]) -> Path:
    """Meta veriyi JSON olarak yazar."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        json.dump(meta, fh, ensure_ascii=False, indent=2, sort_keys=True)
        fh.write("\n")
    return path


def write_run(
    csv_path: str | Path,
    result: SimResult,
    vehicle,
    env,
    seed: int | None = None,
    extra: Mapping[str, Any] | None = None,
) -> tuple[Path, Path]:
    """CSV + yanındaki `.meta.json` dosyasını yazar; (csv, meta) yollarını döner."""
    csv_path = Path(csv_path)
    meta_path = csv_path.with_suffix(csv_path.suffix + ".meta.json")
    write_csv(csv_path, result)
    write_metadata(meta_path, build_metadata(result, vehicle, env, seed=seed, extra=extra))
    return csv_path, meta_path


def read_csv(path: str | Path) -> tuple[list[str], np.ndarray]:
    """Yazılan CSV'yi geri okur (testler ve çizim betikleri için)."""
    path = Path(path)
    with path.open("r", encoding="utf-8", newline="") as fh:
        lines = [ln for ln in fh if not ln.startswith("#")]
    header = next(csv.reader(lines[:1]))
    data = np.array([[float(v) for v in row] for row in csv.reader(lines[1:])], dtype=float)
    return header, data
