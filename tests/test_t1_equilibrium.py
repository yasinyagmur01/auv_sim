"""T1 — Nötr denge (SIM_SPEC Bölüm 9).

Kurulum: W = B, r_b CoG'nin üstünde, hareketsiz başla, itki yok.
Beklenen: 60 s sonunda konum kayması < 1e-6 m, açı < 1e-6 rad.

NED'de z aşağı olduğundan "CoG'nin üstünde" r_b'nin z bileşeninin **negatif**
olması demektir.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.simulator import Simulator
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

DT = 1e-3
RHO = 1000.0
MASS = 23.0


def _neutral(tmp_path, **kw):
    """Tam nötr araç: ρ·V = m."""
    env = load_env(write_env(tmp_path, rho=RHO))
    vehicle = load_vehicle(write_vehicle(tmp_path, mass=MASS, volume=MASS / RHO, **kw), env)
    return vehicle, env


def test_setup_is_exactly_neutral(tmp_path):
    vehicle, env = _neutral(tmp_path)
    assert vehicle.buoyancy(env.rho, env.g) == pytest.approx(vehicle.weight(env.g), rel=1e-15)
    assert vehicle.r_b[2] < 0, "kaldırma merkezi CoG'nin üstünde olmalı (NED'de z aşağı)"


def test_vehicle_at_rest_stays_at_rest_for_60s(tmp_path):
    """T1 kabul kriteri."""
    vehicle, env = _neutral(tmp_path)
    start = State.rest(depth=5.0)
    res = Simulator(vehicle, env).run(duration=60.0, dt=DT, state0=start, log_interval=0.5)

    drift = np.linalg.norm(res.p_n[-1] - res.p_n[0])
    angle = np.linalg.norm(res.final_state.euler)
    assert drift < 1e-6, f"konum kayması {drift:.3e} m"
    assert angle < 1e-6, f"açı sapması {angle:.3e} rad"
    assert np.linalg.norm(res.nu[-1]) < 1e-6


def test_no_force_at_equilibrium(tmp_path):
    vehicle, env = _neutral(tmp_path)
    sim = Simulator(vehicle, env)
    tau = sim.accel(0.0, State.rest(depth=5.0))[1]
    np.testing.assert_allclose(tau, np.zeros(6), atol=1e-12)


def test_tilted_neutral_vehicle_returns_upright(tmp_path):
    """r_b CoG'nin üstündeyse araç kendini doğrultur (metasantrik kararlılık)."""
    vehicle, env = _neutral(tmp_path, d_quad_rpy="[2.0, 2.0, 2.0]")
    start = State.from_euler([0, 0, 5.0], np.radians(20.0), np.radians(-15.0), 0.0)
    res = Simulator(vehicle, env).run(duration=60.0, dt=DT, state0=start, log_interval=0.5)

    roll, pitch, _ = res.final_state.euler
    assert abs(roll) < np.radians(0.5), f"roll {np.degrees(roll):.3f}°"
    assert abs(pitch) < np.radians(0.5), f"pitch {np.degrees(pitch):.3f}°"


def test_inverted_buoyancy_centre_is_unstable(tmp_path):
    """İşaret kontrolü: r_b CoG'nin altındaysa küçük bir sapma büyümeli."""
    vehicle, env = _neutral(tmp_path, bg=0.03, d_quad_rpy="[2.0, 2.0, 2.0]")
    assert vehicle.r_b[2] > 0
    start = State.from_euler([0, 0, 5.0], np.radians(2.0), 0.0, 0.0)
    res = Simulator(vehicle, env).run(duration=30.0, dt=DT, state0=start, log_interval=0.1)

    final_roll = abs(res.final_state.euler[0])
    assert final_roll > np.radians(90.0), f"kararsız kurulumda roll {np.degrees(final_roll):.1f}°"
