"""T5 — Tatlı su / deniz (SIM_SPEC Bölüm 9).

Kurulum: aynı araç, ρ = 1000 ve 1025.
Beklenen: net dikey kuvvet farkı = 25·g·V, makine hassasiyetinde.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.simulator import HEAVE_ONLY, Simulator
from uwsim.core.state import State
from uwsim.environment.environment import build_env
from uwsim.params.loader import (
    build_vehicle,
    load_env,
    load_env_spec,
    load_vehicle,
    load_vehicle_spec,
)
from uwsim.physics.hydrostatics import hydrostatic_wrench

RHO_FRESH, RHO_SEA = 1000.0, 1025.0


def _vehicle_in(tmp_path, rho):
    env = load_env(write_env(tmp_path, name=f"env_{int(rho)}", rho=rho))
    vehicle = load_vehicle(write_vehicle(tmp_path), env)
    return vehicle, env


def test_net_vertical_force_difference_is_25_g_v(tmp_path):
    v_fresh, env_fresh = _vehicle_in(tmp_path, RHO_FRESH)
    v_sea, env_sea = _vehicle_in(tmp_path, RHO_SEA)
    assert v_fresh.volume == v_sea.volume

    q = np.array([1.0, 0.0, 0.0, 0.0])
    z_fresh = hydrostatic_wrench(q, v_fresh, env_fresh)[2]
    z_sea = hydrostatic_wrench(q, v_sea, env_sea)[2]

    expected = (RHO_SEA - RHO_FRESH) * env_fresh.g * v_fresh.volume
    assert z_fresh - z_sea == pytest.approx(expected, rel=1e-12)


def test_buoyancy_difference_is_25_g_v(tmp_path):
    v, env = _vehicle_in(tmp_path, RHO_FRESH)
    b_fresh = v.buoyancy(RHO_FRESH, env.g)
    b_sea = v.buoyancy(RHO_SEA, env.g)
    assert b_sea - b_fresh == pytest.approx((RHO_SEA - RHO_FRESH) * env.g * v.volume, rel=1e-12)


def test_shipped_example_vehicle_fresh_vs_sea(example_vehicle_path, tmp_path):
    """Örnek araç dosyasıyla aynı kontrol (ρ yalnızca ortamdan gelir)."""
    spec = load_vehicle_spec(example_vehicle_path)
    q = np.array([1.0, 0.0, 0.0, 0.0])
    zs = []
    for rho in (RHO_FRESH, RHO_SEA):
        env = build_env(load_env_spec(write_env(tmp_path, name=f"e{int(rho)}", rho=rho)))
        zs.append(hydrostatic_wrench(q, build_vehicle(spec, env), env)[2])
    expected = (RHO_SEA - RHO_FRESH) * 9.81 * spec["volume"].as_float()
    assert zs[0] - zs[1] == pytest.approx(expected, rel=1e-12)


def test_sea_water_makes_a_neutral_vehicle_rise(tmp_path):
    """Tatlı suda nötr olan araç deniz suyunda pozitif yüzer hâle gelir."""
    neutral_volume = 23.0 / RHO_FRESH
    env_fresh = load_env(write_env(tmp_path, name="fresh", rho=RHO_FRESH))
    env_sea = load_env(write_env(tmp_path, name="sea", rho=RHO_SEA))
    path = write_vehicle(tmp_path, volume=neutral_volume)

    res_fresh = Simulator(load_vehicle(path, env_fresh), env_fresh, dof_mask=HEAVE_ONLY).run(
        duration=10.0, dt=1e-3, state0=State.rest(depth=10.0), log_interval=0.05
    )
    res_sea = Simulator(load_vehicle(path, env_sea), env_sea, dof_mask=HEAVE_ONLY).run(
        duration=10.0, dt=1e-3, state0=State.rest(depth=10.0), log_interval=0.05
    )
    assert abs(res_fresh.p_n[-1, 2] - 10.0) < 1e-12
    assert res_sea.p_n[-1, 2] < 10.0 - 0.1
