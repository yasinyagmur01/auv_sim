"""T2 — Limit hız (dikey) (SIM_SPEC Bölüm 9).

Kurulum: B > W, d_lin = 0, yalnızca heave.
Beklenen: |w_∞| = sqrt((B−W)/d_quad_w), %1 içinde; araç **yükselir** (z azalır).
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.simulator import HEAVE_ONLY, Simulator
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

DT = 1e-3


def _setup(tmp_path, **kw):
    env = load_env(write_env(tmp_path, **{k: kw.pop(k) for k in ("rho", "g") if k in kw}))
    vehicle = load_vehicle(write_vehicle(tmp_path, **kw), env)
    return vehicle, env


def test_positively_buoyant_vehicle_reaches_analytic_terminal_speed(tmp_path):
    vehicle, env = _setup(tmp_path)
    w_net = vehicle.buoyancy(env.rho, env.g) - vehicle.weight(env.g)
    assert w_net > 0, "kurulum hatası: B > W olmalı"
    expected = np.sqrt(w_net / vehicle.d_quad[2])

    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    res = sim.run(duration=20.0, dt=DT, state0=State.rest(depth=10.0), log_interval=0.05)

    w_inf = res.nu[-1, 2]
    assert abs(w_inf) == pytest.approx(expected, rel=0.01)


def test_positively_buoyant_vehicle_rises_so_z_decreases(tmp_path):
    vehicle, env = _setup(tmp_path)
    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    res = sim.run(duration=10.0, dt=DT, state0=State.rest(depth=10.0), log_interval=0.05)

    assert res.nu[-1, 2] < 0, "yükselen araçta w negatif olmalı (NED'de z aşağı)"
    assert res.p_n[-1, 2] < res.p_n[0, 2], "derinlik azalmalı"
    assert np.all(np.diff(res.p_n[:, 2]) <= 0), "derinlik tek yönlü azalmalı"


def test_negatively_buoyant_vehicle_sinks_so_z_increases(tmp_path):
    """İşaret kuralının diğer yönü: W > B ise araç batar, z artar."""
    vehicle, env = _setup(tmp_path, volume=0.020)
    assert vehicle.buoyancy(env.rho, env.g) < vehicle.weight(env.g)

    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    res = sim.run(duration=20.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.05)

    w_net = vehicle.weight(env.g) - vehicle.buoyancy(env.rho, env.g)
    expected = np.sqrt(w_net / vehicle.d_quad[2])
    assert res.nu[-1, 2] == pytest.approx(expected, rel=0.01)
    assert res.p_n[-1, 2] > res.p_n[0, 2]


def test_neutrally_buoyant_vehicle_does_not_move_vertically(tmp_path):
    """W = B ise dikey hareket olmaz (T1'in 1-DOF öncüsü)."""
    vehicle, env = _setup(tmp_path, volume=23.0 / 1000.0)
    assert vehicle.buoyancy(env.rho, env.g) == pytest.approx(vehicle.weight(env.g), rel=1e-12)

    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    res = sim.run(duration=60.0, dt=DT, state0=State.rest(depth=10.0), log_interval=0.05)

    assert abs(res.nu[-1, 2]) < 1e-12
    assert abs(res.p_n[-1, 2] - 10.0) < 1e-12


def test_terminal_speed_with_linear_damping_matches_quadratic_root(tmp_path):
    """d_lin ≠ 0 iken limit hız, d_lin·w + d_quad·|w|·w = B−W kökü olmalı."""
    vehicle, env = _setup(tmp_path, d_lin="[0, 0, 8.0, 0, 0, 0]")
    net = vehicle.buoyancy(env.rho, env.g) - vehicle.weight(env.g)
    a, b = vehicle.d_quad[2], vehicle.d_lin[2]
    expected = (-b + np.sqrt(b * b + 4 * a * net)) / (2 * a)

    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    res = sim.run(duration=20.0, dt=DT, state0=State.rest(depth=10.0), log_interval=0.05)
    assert abs(res.nu[-1, 2]) == pytest.approx(expected, rel=0.01)


def test_terminal_speed_is_step_size_independent(tmp_path):
    """RK4 doğruluğu: dt 10 kat büyütülünce limit hız pratikte değişmemeli."""
    vehicle, env = _setup(tmp_path)
    runs = [
        Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
        .run(duration=30.0, dt=dt, state0=State.rest(depth=10.0), log_interval=0.05)
        .nu[-1, 2]
        for dt in (1e-3, 1e-2)
    ]
    assert runs[0] == pytest.approx(runs[1], rel=1e-6)


def test_force_breakdown_sums_to_total_and_balances_at_terminal_speed(tmp_path):
    """Kuvvet dökümü: terimlerin toplamı toplam kuvvete eşit, limitte sıfır."""
    vehicle, env = _setup(tmp_path)
    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    res = sim.run(duration=20.0, dt=DT, state0=State.rest(depth=10.0), log_interval=0.05)

    assert set(res.forces) >= {"hydrostatic", "damping"}
    stacked = sum(res.forces.values())
    np.testing.assert_allclose(stacked, res.total, atol=1e-12)

    net_z = res.total[-1, 2]
    assert abs(net_z) < 1e-3 * vehicle.weight(env.g), "limit hızda net dikey kuvvet ~0 olmalı"
