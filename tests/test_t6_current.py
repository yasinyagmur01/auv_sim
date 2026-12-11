"""T6 — Akıntıyla sürüklenme (SIM_SPEC Bölüm 9).

Kurulum: nötr araç, itki yok, sabit akıntı.
Beklenen: geçici rejimden sonra yere göre hız → akıntı hızı (%1).

Fiziksel gerekçe: sönüm suya göre bağıl hıza bağlıdır; ν_r → 0 olduğunda
araç suyla birlikte sürüklenir. Bu, akıntının bütün terimlerinin (sönüm
argümanı, C_A ve M_A·a_c) tutarlı kurulduğunu sınar.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.simulator import Simulator
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

DT = 2e-3
RHO = 1000.0
MASS = 23.0
#: Lineer sönüm olmadan kuadratik sürükleme 1/t gibi söner; 60 s'de %1'e
#: inmez. Gerçek araçta da lineer bileşen vardır (SIM_SPEC 8.1).
D_LIN = "[4.0, 6.0, 8.0, 0.1, 0.1, 0.1]"


def _drifting(tmp_path, current="[0.3, 0.0, 0.0]", **kw):
    env = load_env(write_env(tmp_path, rho=RHO, current=current))
    vehicle = load_vehicle(
        write_vehicle(tmp_path, mass=MASS, volume=MASS / RHO, d_lin=D_LIN, **kw), env
    )
    return vehicle, env


def test_ground_speed_converges_to_current(tmp_path):
    """T6 kabul kriteri."""
    vehicle, env = _drifting(tmp_path)
    res = Simulator(vehicle, env).run(
        duration=60.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.1
    )
    from uwsim.core.frames import rotation_matrix

    v_ned = rotation_matrix(res.q[-1]) @ res.nu[-1, 0:3]
    err = np.linalg.norm(v_ned - env.current_n) / np.linalg.norm(env.current_n)
    assert err < 0.01, f"yere göre hız {v_ned}, akıntı {env.current_n}, hata %{err * 100:.2f}"


def test_relative_velocity_goes_to_zero(tmp_path):
    """Aynı şeyin doğrudan ifadesi: ν_r → 0."""
    from uwsim.core.simulator import relative_velocity

    vehicle, env = _drifting(tmp_path)
    res = Simulator(vehicle, env).run(
        duration=60.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.1
    )
    nu_r = relative_velocity(res.nu[-1], res.q[-1], env.current_n)
    assert np.linalg.norm(nu_r[0:3]) < 0.01 * np.linalg.norm(env.current_n)


def test_drift_direction_follows_an_oblique_current(tmp_path):
    """Akıntı eğikse araç da eğik sürüklenmeli (eksen karışması kontrolü)."""
    vehicle, env = _drifting(tmp_path, current="[0.2, -0.15, 0.0]")
    res = Simulator(vehicle, env).run(
        duration=60.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.5
    )
    displacement = res.p_n[-1] - res.p_n[0]
    direction = displacement / np.linalg.norm(displacement)
    expected = env.current_n / np.linalg.norm(env.current_n)
    np.testing.assert_allclose(direction, expected, atol=0.02)


def test_no_current_means_no_drift(tmp_path):
    vehicle, env = _drifting(tmp_path, current="[0.0, 0.0, 0.0]")
    res = Simulator(vehicle, env).run(
        duration=30.0, dt=DT, state0=State.rest(depth=5.0), log_interval=1.0
    )
    assert np.linalg.norm(res.p_n[-1] - res.p_n[0]) < 1e-9


def test_current_acceleration_term_vanishes_without_rotation(tmp_path):
    """a_c = S(ω)·v_c_b olduğundan ω = 0 iken terim birebir sıfır olmalı."""
    from uwsim.core.simulator import CurrentAcceleration

    vehicle, env = _drifting(tmp_path)
    src = CurrentAcceleration()
    at_rest = State.rest(depth=5.0)
    np.testing.assert_array_equal(src.wrench(0.0, at_rest, vehicle, env), np.zeros(6))

    spinning = State(np.zeros(3), np.array([1.0, 0, 0, 0]), np.array([0, 0, 0, 0, 0, 1.0]))
    assert np.linalg.norm(src.wrench(0.0, spinning, vehicle, env)) > 0.0


def test_current_acceleration_matches_hand_computation(tmp_path):
    """−M_A·[ω × v_c_b; 0] elle hesapla karşılaştırılır."""
    from uwsim.core.frames import cross3
    from uwsim.core.simulator import CurrentAcceleration

    vehicle, env = _drifting(tmp_path)
    omega = np.array([0.2, -0.3, 0.5])
    state = State(np.zeros(3), np.array([1.0, 0, 0, 0]), np.concatenate([np.zeros(3), omega]))
    expected = np.zeros(6)
    expected[0:3] = -vehicle.added_mass_diag[0:3] * cross3(omega, env.current_n)
    np.testing.assert_allclose(
        CurrentAcceleration().wrench(0.0, state, vehicle, env), expected, atol=1e-15
    )


def test_drifting_vehicle_feels_no_net_force_at_steady_state(tmp_path):
    vehicle, env = _drifting(tmp_path)
    res = Simulator(vehicle, env).run(
        duration=60.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.1
    )
    assert np.linalg.norm(res.total[-1][0:3]) == pytest.approx(0.0, abs=1e-2)
