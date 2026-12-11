"""T4 — Enerji korunumu (SIM_SPEC Bölüm 9).

Kurulum: sönüm, hidrostatik, itki, akıntı yok; keyfi başlangıç ν.
Beklenen: `½·νᵀ·M·ν` 60 s boyunca göreli %0.01 içinde sabit.

Fiziksel gerekçe: C(M,ν) çarpık simetriktir, dolayısıyla νᵀ·C·ν = 0 ve
Coriolis terimleri iş yapmaz. Bu test hem Fossen Teorem 3.2 uygulamasını hem
de RK4'ün uzun ufuktaki davranışını sınar.
"""

from __future__ import annotations

import numpy as np

from tests.conftest import write_env, write_vehicle
from uwsim.core.simulator import AddedMassCoriolis, RigidBodyCoriolis, Simulator
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.rigid_body import coriolis, coriolis_force, mass_matrix_rb

DT = 1e-3
#: Yalnızca Coriolis: hidrostatik, sönüm, itki, akıntı yok.
CORIOLIS_ONLY = (RigidBodyCoriolis(), AddedMassCoriolis())


def _vehicle(tmp_path, r_g="[0, 0, 0]"):
    env = load_env(write_env(tmp_path))
    return load_vehicle(write_vehicle(tmp_path, r_g=r_g), env), env


def _energy(res, m_total):
    return res.kinetic_energy(m_total)


def test_kinetic_energy_is_conserved_over_60s(tmp_path):
    """T4 kabul kriteri."""
    vehicle, env = _vehicle(tmp_path)
    nu0 = np.array([1.2, -0.7, 0.4, 0.5, -0.3, 0.9])
    start = State(np.zeros(3), np.array([1.0, 0, 0, 0]), nu0)

    res = Simulator(vehicle, env, sources=CORIOLIS_ONLY).run(
        duration=60.0, dt=DT, state0=start, log_interval=0.5
    )
    e = _energy(res, vehicle.m_total)
    rel = np.max(np.abs(e - e[0])) / e[0]
    assert rel < 1e-4, f"göreli enerji sapması {rel:.3e}"


def test_energy_conserved_with_offset_centre_of_gravity(tmp_path):
    """r_g ≠ 0: M_RB köşegen dışı bloklar taşır, C_RB gerçekten sınanır."""
    vehicle, env = _vehicle(tmp_path, r_g="[0.02, -0.01, 0.03]")
    assert not np.allclose(vehicle.m_rb[0:3, 3:6], 0.0)
    nu0 = np.array([0.8, 0.5, -0.6, -0.4, 0.7, 0.2])
    start = State(np.zeros(3), np.array([1.0, 0, 0, 0]), nu0)

    res = Simulator(vehicle, env, sources=CORIOLIS_ONLY).run(
        duration=60.0, dt=DT, state0=start, log_interval=0.5
    )
    e = _energy(res, vehicle.m_total)
    assert np.max(np.abs(e - e[0])) / e[0] < 1e-4


def test_angular_momentum_is_conserved_for_a_free_rigid_body(tmp_path):
    """Bağımsız kontrol: serbest cisimde NED'deki açısal momentum sabit olmalı.

    Enerji korunumu tek başına yeterli değildir (yanlış bir C de enerjiyi
    koruyabilir); açısal momentum ikinci, bağımsız bir invaryanttır.
    """
    vehicle, env = _vehicle(tmp_path)
    nu0 = np.array([0.0, 0.0, 0.0, 0.9, -0.4, 0.6])
    start = State(np.zeros(3), np.array([1.0, 0, 0, 0]), nu0)

    res = Simulator(vehicle, env, sources=CORIOLIS_ONLY).run(
        duration=30.0, dt=DT, state0=start, log_interval=0.1
    )
    inertia = vehicle.m_total[3:6, 3:6]
    from uwsim.core.frames import rotation_matrix

    h_ned = np.array(
        [rotation_matrix(q) @ (inertia @ w) for q, w in zip(res.q, res.nu[:, 3:6], strict=True)]
    )
    drift = np.max(np.linalg.norm(h_ned - h_ned[0], axis=1)) / np.linalg.norm(h_ned[0])
    assert drift < 1e-6, f"açısal momentum sapması {drift:.3e}"


def test_damping_strictly_removes_energy(tmp_path):
    """İşaret kontrolü: sönüm eklenince enerji tek yönlü azalmalı."""
    vehicle, env = _vehicle(tmp_path)
    from uwsim.core.simulator import Damping

    nu0 = np.array([1.0, 0.5, -0.5, 0.3, -0.2, 0.4])
    start = State(np.zeros(3), np.array([1.0, 0, 0, 0]), nu0)
    res = Simulator(vehicle, env, sources=(*CORIOLIS_ONLY, Damping())).run(
        duration=20.0, dt=DT, state0=start, log_interval=0.1
    )
    e = _energy(res, vehicle.m_total)
    assert np.all(np.diff(e) <= 1e-12)
    assert e[-1] < 0.01 * e[0]


def test_coriolis_matrix_is_skew_for_random_states(tmp_path):
    """νᵀ·C·ν = 0, rastgele kütle matrisleri ve hızlar için."""
    rng = np.random.default_rng(12345)
    for _ in range(200):
        m = mass_matrix_rb(
            rng.uniform(1.0, 50.0), np.diag(rng.uniform(0.1, 2.0, 3)), rng.normal(0, 0.1, 3)
        )
        nu = rng.normal(0, 2.0, 6)
        c = coriolis(m, nu)
        np.testing.assert_allclose(c, -c.T, atol=1e-12)
        assert abs(float(nu @ c @ nu)) < 1e-10
        np.testing.assert_allclose(c @ nu, coriolis_force(m, nu), atol=1e-12)


def test_energy_drift_shrinks_with_smaller_step(tmp_path):
    """RK4 doğruluğu: dt yarıya inince enerji sapması belirgin azalmalı."""
    vehicle, env = _vehicle(tmp_path, r_g="[0.02, -0.01, 0.03]")
    nu0 = np.array([1.5, -1.0, 0.8, 1.2, -0.9, 1.1])
    start = State(np.zeros(3), np.array([1.0, 0, 0, 0]), nu0)

    drifts = []
    for dt in (4e-3, 2e-3):
        res = Simulator(vehicle, env, sources=CORIOLIS_ONLY).run(
            duration=10.0, dt=dt, state0=start, log_interval=0.1
        )
        e = _energy(res, vehicle.m_total)
        drifts.append(np.max(np.abs(e - e[0])) / e[0])
    assert drifts[1] <= drifts[0] + 1e-15
