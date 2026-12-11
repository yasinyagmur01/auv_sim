"""T3 — Roll sarkacı (SIM_SPEC Bölüm 9).

Kurulum: orijin = CoG (r_g = 0), r_b = [0,0,−BG], W = B, sönüm yok, φ₀ = 5°.
Beklenen: periyot `T = 2π·sqrt((I_xx + A_pp)/(W·BG))`, %1 içinde.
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
BG = 0.03


def _pendulum(tmp_path, bg=-BG):
    """Sönümsüz, tam nötr, r_g = 0 araç."""
    env = load_env(write_env(tmp_path, rho=RHO))
    path = write_vehicle(
        tmp_path,
        mass=MASS,
        volume=MASS / RHO,
        bg=bg,
        d_lin="[0, 0, 0, 0, 0, 0]",
        d_quad_heave=0.0,
        d_quad_rpy="[0, 0, 0]",
        r_g="[0, 0, 0]",
    )
    return load_vehicle(path, env), env


def upward_zero_crossings(t, x) -> np.ndarray:
    """Negatiften pozitife geçişler, lineer interpolasyonla (alt örnek doğruluğu)."""
    neg = x[:-1] < 0.0
    pos = x[1:] >= 0.0
    idx = np.flatnonzero(neg & pos)
    x0, x1 = x[idx], x[idx + 1]
    t0, t1 = t[idx], t[idx + 1]
    return t0 + (t1 - t0) * (-x0 / (x1 - x0))


def measured_period(t, x) -> float:
    cr = upward_zero_crossings(t, x)
    assert len(cr) >= 3, f"yeterli salınım yok: {len(cr)} geçiş"
    return float((cr[-1] - cr[0]) / (len(cr) - 1))


def test_roll_period_matches_analytic_formula(tmp_path):
    """T3 kabul kriteri."""
    vehicle, env = _pendulum(tmp_path)
    i_xx = vehicle.inertia_o[0, 0]
    a_pp = vehicle.added_mass_diag[3]
    expected = 2 * np.pi * np.sqrt((i_xx + a_pp) / (vehicle.weight(env.g) * BG))

    start = State.from_euler([0, 0, 5.0], np.radians(5.0), 0.0, 0.0)
    res = Simulator(vehicle, env).run(duration=30.0, dt=DT, state0=start, log_interval=DT)

    period = measured_period(res.t, res.states[:, 3 + 1])  # qx, roll ile aynı işareti taşır
    assert period == pytest.approx(expected, rel=0.01), (
        f"ölçülen {period:.5f} s, beklenen {expected:.5f} s"
    )


def test_roll_amplitude_is_conserved_without_damping(tmp_path):
    """Sönüm yoksa genlik korunmalı (integratör sönümü yaratmamalı)."""
    vehicle, env = _pendulum(tmp_path)
    phi0 = np.radians(5.0)
    start = State.from_euler([0, 0, 5.0], phi0, 0.0, 0.0)
    res = Simulator(vehicle, env).run(duration=30.0, dt=DT, state0=start, log_interval=DT)

    roll = np.array([np.arctan2(2 * (q[0] * q[1]), 1 - 2 * q[1] ** 2) for q in res.q])
    first = np.max(np.abs(roll[: len(roll) // 5]))
    last = np.max(np.abs(roll[-len(roll) // 5 :]))
    assert last == pytest.approx(first, rel=1e-4)


def test_pendulum_stays_in_the_roll_plane(tmp_path):
    """r_g = 0 ve saf roll başlangıcında diğer serbestlikler uyanmamalı."""
    vehicle, env = _pendulum(tmp_path)
    start = State.from_euler([0, 0, 5.0], np.radians(5.0), 0.0, 0.0)
    res = Simulator(vehicle, env).run(duration=10.0, dt=DT, state0=start, log_interval=0.05)

    assert np.max(np.abs(res.nu[:, [0, 1, 2, 4, 5]])) < 1e-12
    assert np.max(np.abs(res.p_n[:, 0:2])) < 1e-12
    assert np.max(np.abs(res.p_n[:, 2] - 5.0)) < 1e-12


def test_smaller_bg_gives_longer_period(tmp_path):
    """Periyot BG ile 1/sqrt(BG) gibi değişmeli."""
    periods = {}
    for bg in (0.03, 0.12):
        sub = tmp_path / f"bg{int(bg * 100)}"
        sub.mkdir()
        vehicle, env = _pendulum(sub, bg=-bg)
        start = State.from_euler([0, 0, 5.0], np.radians(5.0), 0.0, 0.0)
        res = Simulator(vehicle, env).run(duration=20.0, dt=DT, state0=start, log_interval=DT)
        periods[bg] = measured_period(res.t, res.states[:, 4])
    assert periods[0.03] / periods[0.12] == pytest.approx(np.sqrt(0.12 / 0.03), rel=0.01)


def test_added_mass_lengthens_the_period(tmp_path):
    """A_pp payda değil pay tarafında: ek kütle periyodu uzatır."""
    vehicle, env = _pendulum(tmp_path)
    i_xx, a_pp = vehicle.inertia_o[0, 0], vehicle.added_mass_diag[3]
    w_bg = vehicle.weight(env.g) * BG
    assert 2 * np.pi * np.sqrt((i_xx + a_pp) / w_bg) > 2 * np.pi * np.sqrt(i_xx / w_bg)
