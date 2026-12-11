"""T11 — Kuaterniyon (SIM_SPEC Bölüm 9).

Kurulum: θ = 90°'den geçen dönme.
Beklenen: NaN yok, ‖q‖ = 1 ± 1e-9.

Bu, dikey hareket eden araçlar (roket/torpido formu) için kuaterniyonun neden
zorunlu olduğunu gösteren testtir: Euler açıları θ = ±90°'de tekildir.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.frames import euler_from_quat, quat_from_euler, rotation_matrix
from uwsim.core.simulator import Simulator
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

DT = 1e-3


def _free_vehicle(tmp_path):
    """Sönümsüz, nötr, r_g = 0 araç."""
    env = load_env(write_env(tmp_path))
    path = write_vehicle(
        tmp_path,
        volume=23.0 / 1000.0,
        d_lin="[0, 0, 0, 0, 0, 0]",
        d_quad_heave=0.0,
        d_quad_rpy="[0, 0, 0]",
    )
    return load_vehicle(path, env), env


def _pitch_from_quat(q_arr):
    return np.array([euler_from_quat(q)[1] for q in q_arr])


def test_kinematic_rotation_through_90_degrees_keeps_unit_quaternion(tmp_path):
    """Saf kinematik: sabit pitch hızıyla tam tur. T11 kabul kriteri."""
    vehicle, env = _free_vehicle(tmp_path)
    start = State(np.zeros(3), np.array([1.0, 0, 0, 0]), np.array([0, 0, 0, 0, 1.0, 0]))
    res = Simulator(vehicle, env, sources=()).run(
        duration=10.0, dt=DT, state0=start, log_interval=0.01
    )

    assert np.all(np.isfinite(res.states)), "durum vektöründe NaN/inf var"
    norms = np.linalg.norm(res.q, axis=1)
    assert np.max(np.abs(norms - 1.0)) < 1e-9, f"en büyük norm sapması {np.max(abs(norms - 1)):.3e}"
    assert np.max(_pitch_from_quat(res.q)) > np.radians(89.9), "θ = 90° geçilmedi"


def test_dynamic_tumble_over_the_top_stays_finite(tmp_path):
    """Dinamik: sarkacı tepeden aşırmaya yetecek açısal hızla, hidrostatikle birlikte."""
    vehicle, env = _free_vehicle(tmp_path)
    start = State(
        np.zeros(3) + np.array([0, 0, 5.0]),
        np.array([1.0, 0, 0, 0]),
        np.array([0, 0, 0, 0, 8.0, 0]),
    )
    res = Simulator(vehicle, env).run(duration=20.0, dt=DT, state0=start, log_interval=0.01)

    assert np.all(np.isfinite(res.states))
    norms = np.linalg.norm(res.q, axis=1)
    assert np.max(np.abs(norms - 1.0)) < 1e-9
    pitch = _pitch_from_quat(res.q)
    assert np.max(pitch) > np.radians(89.0) and np.min(pitch) < np.radians(-89.0)


def test_rotation_matrix_stays_orthonormal_through_the_singularity(tmp_path):
    vehicle, env = _free_vehicle(tmp_path)
    start = State(np.zeros(3), np.array([1.0, 0, 0, 0]), np.array([0, 0, 0, 0.3, 1.0, 0.2]))
    res = Simulator(vehicle, env, sources=()).run(
        duration=20.0, dt=DT, state0=start, log_interval=0.1
    )
    for q in res.q:
        r = rotation_matrix(q)
        np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-9)
        assert np.linalg.det(r) == pytest.approx(1.0, abs=1e-9)


def test_euler_conversion_is_well_defined_exactly_at_90_degrees():
    """θ = ±90°'de dönüşüm NaN üretmemeli (gimbal kilidi kırılgan olmamalı)."""
    for sign in (+1, -1):
        q = quat_from_euler(0.0, sign * np.pi / 2, 0.0)
        e = euler_from_quat(q)
        assert np.all(np.isfinite(e))
        assert e[1] == pytest.approx(sign * np.pi / 2, abs=1e-9)


def test_constant_body_rate_matches_closed_form_rotation(tmp_path):
    """Bağımsız kontrol: sabit ω ile dönüş, eksen-açı çözümüyle örtüşmeli."""
    vehicle, env = _free_vehicle(tmp_path)
    omega = np.array([0.0, 1.0, 0.0])
    start = State(np.zeros(3), np.array([1.0, 0, 0, 0]), np.concatenate([np.zeros(3), omega]))
    res = Simulator(vehicle, env, sources=()).run(
        duration=5.0, dt=DT, state0=start, log_interval=0.5
    )
    for t, q in zip(res.t, res.q, strict=True):
        angle = float(np.linalg.norm(omega)) * t
        expected = np.array([np.cos(angle / 2), 0.0, np.sin(angle / 2), 0.0])
        # q ve −q aynı dönüşü gösterir
        assert min(np.linalg.norm(q - expected), np.linalg.norm(q + expected)) < 1e-9
