"""Ortak test yardımcıları."""

from __future__ import annotations

from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return REPO_ROOT


@pytest.fixture(scope="session")
def example_vehicle_path(repo_root: Path) -> Path:
    return repo_root / "configs" / "vehicles" / "example_auv.yaml"


@pytest.fixture(scope="session")
def pool_env_path(repo_root: Path) -> Path:
    return repo_root / "configs" / "environments" / "pool.yaml"


@pytest.fixture(scope="session")
def harbor_env_path(repo_root: Path) -> Path:
    return repo_root / "configs" / "environments" / "harbor.yaml"


#: Test araçları için şablon. Kuadratik sönüm doğrudan verilir (cd/area yerine),
#: böylece d_quad su yoğunluğundan bağımsız kalır ve analitik beklenti netleşir.
VEHICLE_TEMPLATE = """\
name: {name}
inertia_about: origin
mass:    {{value: {mass}, unit: kg, source: "test"}}
inertia: {{value: [[0.45,0,0],[0,0.80,0],[0,0,0.85]], unit: kg*m^2, source: "test"}}
r_g:     {{value: {r_g}, unit: m, source: "test"}}
volume:  {{value: {volume}, unit: m^3, source: "test"}}
r_b:     {{value: [0, 0, {bg}], unit: m, source: "test"}}
added_mass_diag:
  {{value: [6.0, 12.0, 15.0, 0.12, 0.15, 0.10], unit: dimensionless, source: "test"}}
damping:
  linear_diag: {{value: {d_lin}, unit: dimensionless, source: "test"}}
  quadratic:
    surge: {{value: 35.0, unit: dimensionless, source: "test"}}
    sway:  {{value: 55.0, unit: dimensionless, source: "test"}}
    heave: {{value: {d_quad_heave}, unit: dimensionless, source: "test"}}
    roll_pitch_yaw: {{value: {d_quad_rpy}, unit: dimensionless, source: "test"}}
submerged_table: {submerged_table}
thrusters:
  units:
    - {{name: v1, position: [0, 0, 0], direction: [0, 0, 1]}}
"""

ENV_TEMPLATE = """\
name: {name}
rho: {{value: {rho}, unit: kg/m^3, source: "test"}}
g:   {{value: {g}, unit: m/s^2, source: "test"}}
current_n: {{value: {current}, unit: m/s, source: "test"}}
seabed: {{flat_depth: {{value: 20.0, unit: m, source: "test"}}}}
{extra}"""


def write_vehicle(
    tmp_path,
    name="test_auv",
    mass=23.0,
    volume=0.024,
    bg=-0.03,
    d_lin="[0, 0, 0, 0, 0, 0]",
    d_quad_heave=84.0,
    d_quad_rpy="[0.5, 0.6, 0.6]",
    r_g="[0, 0, 0]",
    submerged_table="null",
):
    """Test araç YAML'ı yazar ve yolunu döner."""
    path = tmp_path / f"{name}.yaml"
    path.write_text(
        VEHICLE_TEMPLATE.format(
            name=name,
            mass=mass,
            volume=volume,
            bg=bg,
            d_lin=d_lin,
            d_quad_heave=d_quad_heave,
            d_quad_rpy=d_quad_rpy,
            r_g=r_g,
            submerged_table=submerged_table,
        ),
        encoding="utf-8",
    )
    return path


def write_env(tmp_path, name="test_env", rho=1000.0, g=9.81, current="[0.0, 0.0, 0.0]", extra=""):
    """Test ortam YAML'ı yazar ve yolunu döner.

    `extra`, dosyanın sonuna eklenen ham YAML (ör. `waves:` bloğu).
    """
    path = tmp_path / f"{name}.yaml"
    path.write_text(
        ENV_TEMPLATE.format(name=name, rho=rho, g=g, current=current, extra=extra),
        encoding="utf-8",
    )
    return path


def write_box_table(tmp_path, length=0.6, width=0.4, height=0.2, n=401, name="box_table.csv"):
    """Analitik kutu için batmış hacim tablosu CSV'si yazar ve yolunu döner."""
    import sys

    sys.path.insert(0, str(REPO_ROOT / "tools"))
    from submerged_volume_table import box_table, write_table

    return write_table(tmp_path / name, box_table(length, width, height, n=n))
