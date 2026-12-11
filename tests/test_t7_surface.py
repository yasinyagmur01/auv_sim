"""T7a / T7b — Yüzey ve batmış hacim tablosu (SIM_SPEC Bölüm 9).

T7a: B_total > W, yüzeye yakın başla -> denge `ρ·V_sub(h) = m`, %1 içinde.
T7b: analitik kutu/silindir -> tablo hacmi analitik formülle %0.5 içinde.

Kabulün ötesinde, tablonun **ne yapmadığı** da bir testle sabitlenir: tablo
φ = θ = 0 için üretildiğinden su hattı alanından doğan doğrultma momentini
(waterplane / metasantrik etki) vermez.
"""

from __future__ import annotations

import sys

import numpy as np
import pytest

from tests.conftest import REPO_ROOT, write_box_table, write_env, write_vehicle
from uwsim.core.simulator import HEAVE_ONLY, Simulator
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.hydrostatics import SubmergedTable

sys.path.insert(0, str(REPO_ROOT / "tools"))
from submerged_volume_table import (  # noqa: E402
    box_submerged,
    box_table,
    horizontal_cylinder_submerged,
    horizontal_cylinder_table,
    mesh_table,
)

DT = 1e-3
RHO = 1000.0
MASS = 23.0
BOX = (0.6, 0.4, 0.2)  # L, W, H -> V_total = 0.048 m^3, su hattı alanı 0.24 m^2
#: Dengeye hızlı oturması için belirgin dikey sönüm.
D_LIN_HEAVE = "[4.0, 6.0, 200.0, 0.1, 0.1, 0.1]"


def _floater(tmp_path, **kw):
    """Yüzen kutu: B_total > W, batmış hacim tablosu bağlı."""
    table = write_box_table(tmp_path, *BOX)
    env = load_env(write_env(tmp_path, rho=RHO))
    vehicle = load_vehicle(
        write_vehicle(
            tmp_path,
            mass=MASS,
            volume=BOX[0] * BOX[1] * BOX[2],
            d_lin=D_LIN_HEAVE,
            submerged_table=f'"{table.as_posix()}"',
            **kw,
        ),
        env,
    )
    return vehicle, env


# --- T7a ---------------------------------------------------------------------


def test_setup_is_positively_buoyant_when_fully_submerged(tmp_path):
    vehicle, env = _floater(tmp_path)
    assert vehicle.submerged_table is not None
    assert vehicle.buoyancy(env.rho, env.g) > vehicle.weight(env.g)
    assert vehicle.submerged_table.v_total == pytest.approx(BOX[0] * BOX[1] * BOX[2])


def test_floating_equilibrium_displaces_its_own_mass(tmp_path):
    """T7a kabul kriteri: ρ·V_sub(h) = m."""
    vehicle, env = _floater(tmp_path)
    res = Simulator(vehicle, env, dof_mask=HEAVE_ONLY).run(
        duration=30.0, dt=DT, state0=State.rest(depth=0.05), log_interval=0.1
    )
    h = res.p_n[-1, 2]
    v_sub, _ = vehicle.submerged_table.lookup(h)
    displaced = env.rho * v_sub
    assert displaced == pytest.approx(MASS, rel=0.01), (
        f"h = {h:.5f} m, yer değiştiren kütle {displaced:.4f} kg, araç {MASS} kg"
    )


def test_equilibrium_depth_matches_closed_form(tmp_path):
    """Bağımsız kontrol: kutu için h* = m/(ρ·A) − H/2 kapalı formu."""
    vehicle, env = _floater(tmp_path)
    length, width, height = BOX
    expected_h = MASS / (RHO * length * width) - height / 2.0
    res = Simulator(vehicle, env, dof_mask=HEAVE_ONLY).run(
        duration=30.0, dt=DT, state0=State.rest(depth=0.05), log_interval=0.1
    )
    assert res.p_n[-1, 2] == pytest.approx(expected_h, abs=1e-3)


def test_equilibrium_is_reached_from_both_sides(tmp_path):
    """Hem derinden hem havadan bırakıldığında aynı dengeye oturmalı."""
    vehicle, env = _floater(tmp_path)
    depths = []
    for start in (0.09, -0.05):
        res = Simulator(vehicle, env, dof_mask=HEAVE_ONLY).run(
            duration=30.0, dt=DT, state0=State.rest(depth=start), log_interval=0.5
        )
        depths.append(res.p_n[-1, 2])
    assert depths[0] == pytest.approx(depths[1], abs=1e-4)


def test_vehicle_lifted_clear_of_the_water_is_in_free_fall(tmp_path):
    """Tablo sıfır hacim verdiğinde tek kuvvet ağırlık olmalı (ivme ≈ g)."""
    vehicle, env = _floater(tmp_path)
    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    above = State.rest(depth=-0.5)
    v_sub, _ = vehicle.submerged_table.lookup(-0.5)
    assert v_sub == 0.0
    nu_dot, _ = sim.accel(0.0, above)
    expected = env.g * vehicle.mass / vehicle.m_total[2, 2]
    assert nu_dot[2] == pytest.approx(expected, rel=1e-12)


def test_six_dof_floating_vehicle_with_low_cog_is_stable(tmp_path):
    """Tam 6-DOF: CoG kaldırma merkezinin altındaysa yüzen araç devrilmemeli."""
    vehicle, env = _floater(tmp_path, r_g="[0, 0, 0.08]", d_quad_rpy="[5.0, 5.0, 5.0]")
    start = State.from_euler([0, 0, 0.0], np.radians(10.0), 0.0, 0.0)
    res = Simulator(vehicle, env).run(duration=30.0, dt=DT, state0=start, log_interval=0.5)
    assert np.all(np.isfinite(res.states))
    assert abs(res.final_state.euler[0]) < np.radians(10.0)


def test_table_does_not_provide_waterplane_restoring(tmp_path):
    """Bilinen sınır: tablo φ = θ = 0 için üretilir.

    Gerçek bir yüzen kutuda su hattı alanı doğrultma momenti verir
    (GM = I_wp/V_sub − BG > 0). Tablo yana yatmayı görmediği için bu etki
    modelde **yoktur**; doğrultma yalnızca r_b − r_g mesafesinden gelir.
    Bu test o eksikliği kayıt altına alır ki kimse modelden olmayan bir
    kabiliyeti beklemesin.
    """
    vehicle, env = _floater(tmp_path, r_g="[0, 0, 0]", d_quad_rpy="[5.0, 5.0, 5.0]")
    h_eq = MASS / (RHO * BOX[0] * BOX[1]) - BOX[2] / 2.0
    _, r_b = vehicle.submerged_table.lookup(h_eq)
    assert r_b[2] > 0, "yüzerken kaldırma merkezi referans noktasının altında"

    # Gerçek kutunun metasantrik yüksekliği pozitif olurdu:
    i_wp = BOX[0] * BOX[1] ** 3 / 12.0
    gm_real = i_wp / (MASS / RHO) - r_b[2]
    assert gm_real > 0, "gerçek kutu kararlı olurdu"

    # Modelde ise r_g = 0 iken r_b altta kaldığı için kurulum kararsızdır.
    start = State.from_euler([0, 0, h_eq], np.radians(5.0), 0.0, 0.0)
    res = Simulator(vehicle, env).run(duration=20.0, dt=DT, state0=start, log_interval=0.5)
    assert abs(res.final_state.euler[0]) > np.radians(30.0)


# --- T7b ---------------------------------------------------------------------


def test_box_mesh_table_matches_analytic_formula():
    """T7b kabul kriteri (kutu)."""
    trimesh = pytest.importorskip("trimesh")
    mesh = trimesh.creation.box(extents=list(BOX))
    tm = mesh_table(mesh, n=81)
    an = box_table(*BOX, n=801)

    v_expected = np.interp(tm[:, 0], an[:, 0], an[:, 1])
    v_total = an[:, 1].max()
    rel = np.max(np.abs(tm[:, 1] - v_expected)) / v_total
    assert rel < 0.005, f"hacim bağıl hatası {rel:.3e}"


def test_cylinder_mesh_table_matches_analytic_formula():
    """T7b kabul kriteri (yatay silindir)."""
    trimesh = pytest.importorskip("trimesh")
    radius, length = 0.1, 0.8
    mesh = trimesh.creation.cylinder(radius=radius, height=length, sections=512)
    mesh.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    tm = mesh_table(mesh, n=81)
    an = horizontal_cylinder_table(radius, length, n=2001)

    v_expected = np.interp(tm[:, 0], an[:, 0], an[:, 1])
    v_total = np.pi * radius**2 * length
    rel = np.max(np.abs(tm[:, 1] - v_expected)) / v_total
    assert rel < 0.005, f"hacim bağıl hatası {rel:.3e}"


def test_cylinder_mesh_centroid_matches_analytic_formula():
    trimesh = pytest.importorskip("trimesh")
    radius, length = 0.1, 0.8
    mesh = trimesh.creation.cylinder(radius=radius, height=length, sections=512)
    mesh.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    tm = mesh_table(mesh, n=81)
    v_total = np.pi * radius**2 * length

    sel = (tm[:, 1] > 0.05 * v_total) & (tm[:, 1] < 0.95 * v_total)
    expected = np.array(
        [horizontal_cylinder_submerged(h, radius, length)[1][2] for h in tm[sel, 0]]
    )
    assert np.max(np.abs(tm[sel, 4] - expected)) < 0.005 * radius


def test_analytic_box_endpoints_are_exact():
    length, width, height = BOX
    v_total = length * width * height
    assert box_submerged(10.0, *BOX)[0] == pytest.approx(v_total)
    assert box_submerged(-10.0, *BOX)[0] == 0.0
    v_half, rb_half = box_submerged(0.0, *BOX)
    assert v_half == pytest.approx(v_total / 2)
    # h = 0'da referans noktası su yüzeyindedir; batmış yarı **aşağıdadır**
    assert rb_half[2] == pytest.approx(height / 4)


def test_analytic_cylinder_endpoints_are_exact():
    radius, length = 0.1, 0.8
    v_total = np.pi * radius**2 * length
    assert horizontal_cylinder_submerged(5.0, radius, length)[0] == pytest.approx(v_total)
    assert horizontal_cylinder_submerged(-5.0, radius, length)[0] == 0.0
    v_half, rb_half = horizontal_cylinder_submerged(0.0, radius, length)
    assert v_half == pytest.approx(v_total / 2)
    assert rb_half[2] == pytest.approx(4 * radius / (3 * np.pi))  # yarım dairenin merkezi


def test_mesh_must_be_watertight():
    trimesh = pytest.importorskip("trimesh")
    from submerged_volume_table import MeshError, load_mesh

    broken = trimesh.creation.box(extents=[1, 1, 1])
    broken.faces = broken.faces[:-2]  # kapağı sök
    path = REPO_ROOT / "build" / "broken.stl"
    path.parent.mkdir(parents=True, exist_ok=True)
    broken.export(path)
    try:
        with pytest.raises(MeshError, match="watertight"):
            load_mesh(path)
    finally:
        path.unlink(missing_ok=True)


# --- tablo nesnesi -----------------------------------------------------------


def test_submerged_table_interpolates_the_analytic_curve(tmp_path):
    table = SubmergedTable.from_rows(box_table(*BOX, n=401))
    for h in (-0.08, -0.03, 0.0, 0.04, 0.09):
        v_expected, rb_expected = box_submerged(h, *BOX)
        v, rb = table.lookup(h)
        assert v == pytest.approx(v_expected, abs=1e-5)
        np.testing.assert_allclose(rb, rb_expected, atol=1e-4)


def test_submerged_table_clamps_outside_its_range():
    table = SubmergedTable.from_rows(box_table(*BOX, n=101))
    assert table.lookup(100.0)[0] == pytest.approx(table.v_total)
    assert table.lookup(-100.0)[0] == pytest.approx(0.0)


def test_submerged_table_rejects_bad_input():
    with pytest.raises(ValueError, match="kesin artan"):
        SubmergedTable(h=[1.0, 0.0], v_sub=[0.0, 1.0], r_b=np.zeros((2, 3)))
    with pytest.raises(ValueError, match="negatif"):
        SubmergedTable(h=[0.0, 1.0], v_sub=[-1.0, 1.0], r_b=np.zeros((2, 3)))
    with pytest.raises(ValueError, match="en az iki"):
        SubmergedTable(h=[0.0], v_sub=[1.0], r_b=np.zeros((1, 3)))


def test_table_csv_roundtrip(tmp_path):
    path = write_box_table(tmp_path, *BOX, n=51)
    table = SubmergedTable.from_csv(path)
    assert table.v_total == pytest.approx(BOX[0] * BOX[1] * BOX[2])
    assert len(table.h) == 51
