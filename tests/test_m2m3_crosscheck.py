"""M2/M3 çapraz denetimi: hareket denkleminin bağımsız transkripsiyonu.

`uwsim.core.simulator` kuvvetleri ayrı ayrı kaynaklara bölmüş, hızlı yollar
(cross3, coriolis_force, damping_force) kullanıyor ve hidrostatiği tablodan
okuyor. Bu dosya SIM_SPEC 4.2'yi **belgeye birebir bakarak**, yalnızca açık
matris çarpımlarıyla ikinci kez yazar ve iki yolun aynı sonucu verdiğini
rastgele durumlarda doğrular:

    (M_RB + M_A)·ν̇ = τ_hs + τ_thr + τ_ext
                      − C_RB(ν)·ν
                      − C_A(ν_r)·ν_r
                      − D(ν_r)·ν_r
                      − M_A·a_c

Amaç, hız için yapılan her kısayolun ve her yeniden yapılandırmanın fiziği
bozmadığını bağımsız bir yoldan garanti etmek.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_box_table, write_env, write_vehicle
from uwsim.core.frames import rotation_matrix, skew
from uwsim.core.simulator import Simulator
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.damping import damping_matrix
from uwsim.physics.rigid_body import coriolis

RHO = 1000.0
MASS = 23.0


# --------------------------------------------------------------------------- #
# Bağımsız referans uygulama (yalnızca açık matris çarpımları)
# --------------------------------------------------------------------------- #


def reference_hydrostatic_wrench(vehicle, env, state):
    """SIM_SPEC 4.6'nın birebir transkripsiyonu."""
    r_mat = rotation_matrix(state.q)
    v_sub, r_b = vehicle.volume, vehicle.r_b
    if vehicle.submerged_table is not None:
        v_sub, r_b = vehicle.submerged_table.lookup(state.depth)

    w = vehicle.mass * env.g
    b = env.rho * env.g * v_sub
    f_g_b = r_mat.T @ np.array([0.0, 0.0, w])
    f_b_b = r_mat.T @ np.array([0.0, 0.0, -b])
    return np.concatenate([f_g_b + f_b_b, skew(vehicle.r_g) @ f_g_b + skew(r_b) @ f_b_b])


def reference_total_wrench(vehicle, env, state):
    """SIM_SPEC 4.2'nin sağ tarafı, bağımsız yazılmış."""
    r_mat = rotation_matrix(state.q)
    nu = np.asarray(state.nu, dtype=float)
    omega_b = nu[3:6]

    v_c_b = r_mat.T @ np.asarray(env.current_n, dtype=float)
    nu_r = nu - np.concatenate([v_c_b, np.zeros(3)])
    a_c = np.concatenate([skew(omega_b) @ v_c_b, np.zeros(3)])

    return (
        reference_hydrostatic_wrench(vehicle, env, state)
        - coriolis(vehicle.m_rb, nu) @ nu
        - coriolis(vehicle.m_a, nu_r) @ nu_r
        - damping_matrix(vehicle.d_lin, vehicle.d_quad, nu_r) @ nu_r
        - vehicle.m_a @ a_c
    )


def reference_nu_dot(vehicle, env, state):
    return np.linalg.solve(vehicle.m_total, reference_total_wrench(vehicle, env, state))


# --------------------------------------------------------------------------- #
# Kurulumlar
# --------------------------------------------------------------------------- #


def _submerged(tmp_path, current="[0.0, 0.0, 0.0]"):
    env = load_env(write_env(tmp_path, rho=RHO, current=current))
    path = write_vehicle(
        tmp_path,
        mass=MASS,
        volume=0.024,
        r_g="[0.015, -0.02, 0.03]",
        d_lin="[4.0, 6.0, 8.0, 0.1, 0.12, 0.09]",
    )
    return load_vehicle(path, env), env


def _with_table(tmp_path, current="[0.0, 0.0, 0.0]"):
    table = write_box_table(tmp_path, 0.6, 0.4, 0.2)
    env = load_env(write_env(tmp_path, rho=RHO, current=current))
    path = write_vehicle(
        tmp_path,
        mass=MASS,
        volume=0.048,
        r_g="[0.01, 0.0, 0.05]",
        d_lin="[4.0, 6.0, 20.0, 0.1, 0.12, 0.09]",
        submerged_table=f'"{table.as_posix()}"',
    )
    return load_vehicle(path, env), env


def _random_states(n=300, seed=20260101):
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        q = rng.normal(0, 1, 4)
        q /= np.linalg.norm(q)
        out.append(
            State(
                p_n=rng.uniform(-0.3, 10.0, 3),
                q=q,
                nu=rng.normal(0, 1.5, 6),
            )
        )
    return out


# --------------------------------------------------------------------------- #
# Çapraz denetimler
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("current", ["[0.0, 0.0, 0.0]", "[0.25, -0.1, 0.05]"])
def test_total_wrench_matches_independent_transcription(tmp_path, current):
    vehicle, env = _submerged(tmp_path, current=current)
    sim = Simulator(vehicle, env)
    for state in _random_states():
        got = sim.accel(0.0, state)[1]
        expected = reference_total_wrench(vehicle, env, state)
        np.testing.assert_allclose(got, expected, rtol=1e-12, atol=1e-11)


@pytest.mark.parametrize("current", ["[0.0, 0.0, 0.0]", "[0.3, 0.2, -0.1]"])
def test_acceleration_matches_independent_transcription(tmp_path, current):
    vehicle, env = _submerged(tmp_path, current=current)
    sim = Simulator(vehicle, env)
    for state in _random_states(n=150):
        np.testing.assert_allclose(
            sim.accel(0.0, state)[0], reference_nu_dot(vehicle, env, state), rtol=1e-10, atol=1e-11
        )


def test_wrench_with_submerged_table_matches_independent_transcription(tmp_path):
    vehicle, env = _with_table(tmp_path, current="[0.15, 0.0, 0.0]")
    sim = Simulator(vehicle, env)
    for state in _random_states(n=200):
        np.testing.assert_allclose(
            sim.accel(0.0, state)[1],
            reference_total_wrench(vehicle, env, state),
            rtol=1e-12,
            atol=1e-11,
        )


def test_matrix_inverse_and_linear_solve_agree(tmp_path):
    """Önceden hesaplanan M⁻¹, her adımda `solve` etmekle aynı sonucu vermeli."""
    vehicle, _ = _submerged(tmp_path)
    rng = np.random.default_rng(7)
    for _ in range(200):
        tau = rng.normal(0, 50, 6)
        np.testing.assert_allclose(
            vehicle.m_inv @ tau, np.linalg.solve(vehicle.m_total, tau), rtol=1e-9, atol=1e-12
        )


def test_force_sources_do_not_mutate_the_state(tmp_path):
    """Kuvvet kaynakları durumu değiştirmemeli.

    `relative_velocity`, akıntı sıfırken ν'nin kendisini (kopya değil) döner;
    bu bilinçli bir hız kararıdır ve ancak hiçbir kaynak diziyi yerinde
    değiştirmediği sürece güvenlidir. Bu test o koşulu sabitler.
    """
    for maker in (_submerged, _with_table):
        vehicle, env = maker(tmp_path)
        sim = Simulator(vehicle, env)
        for state in _random_states(n=40):
            before = state.to_vector().copy()
            sim.wrenches(0.0, state)
            np.testing.assert_array_equal(state.to_vector(), before)


def test_relative_velocity_matches_explicit_formula(tmp_path):
    from uwsim.core.simulator import relative_velocity

    _, env = _submerged(tmp_path, current="[0.3, -0.2, 0.1]")
    for state in _random_states(n=100):
        v_c_b = rotation_matrix(state.q).T @ env.current_n
        expected = state.nu - np.concatenate([v_c_b, np.zeros(3)])
        np.testing.assert_allclose(
            relative_velocity(state.nu, state.q, env.current_n), expected, rtol=0, atol=1e-14
        )


def test_dof_mask_subset_matches_constrained_solve(tmp_path):
    """Maskeli çözüm, serbest alt bloğun açık çözümüyle aynı olmalı."""
    from uwsim.core.simulator import HEAVE_ONLY

    vehicle, env = _submerged(tmp_path)
    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    free = np.flatnonzero(HEAVE_ONLY)
    for state in _random_states(n=100):
        nu_dot, tau = sim.accel(0.0, state)
        m_ff = vehicle.m_total[np.ix_(free, free)]
        expected = np.linalg.solve(m_ff, tau[free])
        np.testing.assert_allclose(nu_dot[free], expected, rtol=1e-12, atol=1e-14)
        assert np.all(nu_dot[~HEAVE_ONLY] == 0.0)
