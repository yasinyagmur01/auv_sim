"""M0 — türetilmiş parametreler ve çerçeve dönüşümleri için analitik kontroller.

Kabul kriteri olan T8/T9 ayrı dosyalarda. Buradakiler, sonraki taşların
üstüne kurulacağı temelin (eksen kuralları, M_RB, C, B_thr) doğruluğunu
elle hesaplanabilir örneklerle sabitler.
"""

from __future__ import annotations

import numpy as np
import pytest

from uwsim.core.frames import (
    body_to_ned,
    euler_from_quat,
    ned_to_body,
    quat_from_euler,
    quat_normalize,
    rotation_matrix,
    skew,
)
from uwsim.core.state import State
from uwsim.environment.environment import build_env
from uwsim.params.loader import build_vehicle, load_env, load_env_spec, load_vehicle_spec
from uwsim.physics.rigid_body import coriolis, inertia_to_origin, mass_matrix_rb
from uwsim.physics.thrusters import allocation_matrix, pseudo_inverse

# --- eksen kuralları ----------------------------------------------------------


def test_skew_is_cross_product():
    a, b = np.array([1.0, 2.0, 3.0]), np.array([4.0, 5.0, 6.0])
    np.testing.assert_allclose(skew(a) @ b, np.cross(a, b))
    np.testing.assert_allclose(skew(a), -skew(a).T)


def test_identity_quaternion_is_identity_rotation():
    np.testing.assert_allclose(rotation_matrix([1, 0, 0, 0]), np.eye(3), atol=1e-15)


def test_yaw_90_turns_body_x_into_ned_east():
    """NED'de y Doğu: 90° yaw'da gövde ileri ekseni Doğu'yu göstermeli."""
    q = quat_from_euler(0.0, 0.0, np.pi / 2)
    np.testing.assert_allclose(body_to_ned(q, [1, 0, 0]), [0, 1, 0], atol=1e-12)


def test_pitch_90_turns_body_x_into_ned_up():
    """ZYX'te pozitif pitch burnu yukarı kaldırır; NED'de yukarı = −z."""
    q = quat_from_euler(0.0, np.pi / 2, 0.0)
    np.testing.assert_allclose(body_to_ned(q, [1, 0, 0]), [0, 0, -1], atol=1e-12)


def test_roll_90_turns_body_y_into_ned_down():
    """Pozitif roll sağ kanadı aşağı indirir; NED'de aşağı = +z."""
    q = quat_from_euler(np.pi / 2, 0.0, 0.0)
    np.testing.assert_allclose(body_to_ned(q, [0, 1, 0]), [0, 0, 1], atol=1e-12)


def test_rotation_is_orthonormal_and_right_handed():
    q = quat_from_euler(0.3, -0.4, 1.2)
    r = rotation_matrix(q)
    np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-12)
    assert np.linalg.det(r) == pytest.approx(1.0)


def test_euler_quaternion_roundtrip():
    for angles in [(0.1, 0.2, 0.3), (-1.0, 0.5, 2.5), (0.0, 0.0, -3.0)]:
        np.testing.assert_allclose(euler_from_quat(quat_from_euler(*angles)), angles, atol=1e-12)


def test_ned_to_body_is_inverse_of_body_to_ned():
    q = quat_from_euler(0.2, 0.3, -0.7)
    v = np.array([1.0, -2.0, 0.5])
    np.testing.assert_allclose(ned_to_body(q, body_to_ned(q, v)), v, atol=1e-12)


def test_quat_normalize_rejects_zero():
    with pytest.raises(ValueError):
        quat_normalize([0, 0, 0, 0])


def test_state_depth_is_ned_z():
    s = State.rest(depth=5.0)
    assert s.depth == 5.0
    np.testing.assert_allclose(s.to_vector(), State.from_vector(s.to_vector()).to_vector())


# --- M_RB ve C(M, ν) ----------------------------------------------------------


def test_mass_matrix_rb_with_rg_zero_is_block_diagonal():
    m_rb = mass_matrix_rb(10.0, np.diag([1.0, 2.0, 3.0]), [0, 0, 0])
    np.testing.assert_allclose(m_rb[0:3, 0:3], 10.0 * np.eye(3))
    np.testing.assert_allclose(m_rb[0:3, 3:6], np.zeros((3, 3)))
    np.testing.assert_allclose(np.diag(m_rb), [10, 10, 10, 1, 2, 3])


def test_mass_matrix_rb_is_symmetric_and_positive_definite():
    m_rb = mass_matrix_rb(23.0, np.diag([0.45, 0.80, 0.85]), [0.01, -0.02, 0.03])
    np.testing.assert_allclose(m_rb, m_rb.T, atol=1e-15)
    assert np.min(np.linalg.eigvalsh(m_rb)) > 0


def test_inertia_to_origin_matches_parallel_axis_theorem():
    m, r_g = 10.0, np.array([0.0, 0.0, 0.1])
    i_o = inertia_to_origin(np.diag([1.0, 1.0, 1.0]), m, r_g)
    # z ekseni boyunca kayma: I_xx ve I_yy m*d^2 kadar artar, I_zz değişmez
    np.testing.assert_allclose(np.diag(i_o), [1.0 + m * 0.01, 1.0 + m * 0.01, 1.0])


def test_coriolis_is_skew_symmetric_so_it_does_no_work():
    m = mass_matrix_rb(23.0, np.diag([0.45, 0.80, 0.85]), [0.01, -0.02, 0.03])
    nu = np.array([1.2, -0.4, 0.3, 0.1, -0.2, 0.5])
    c = coriolis(m, nu)
    np.testing.assert_allclose(c, -c.T, atol=1e-12)
    assert float(nu @ c @ nu) == pytest.approx(0.0, abs=1e-12)


def test_coriolis_pure_surge_with_yaw_gives_centripetal_sway_force():
    """m·I₃ kütleli bir cisim, u ileri hız + r yaw ile dönerken yana merkezcil
    kuvvet hisseder: −C·ν'nin y bileşeni −m·u·r olmalı."""
    m, u, r = 10.0, 2.0, 0.5
    m_rb = mass_matrix_rb(m, np.eye(3), [0, 0, 0])
    nu = np.array([u, 0, 0, 0, 0, r])
    f = -(coriolis(m_rb, nu) @ nu)
    assert f[1] == pytest.approx(-m * u * r)


def test_coriolis_rejects_asymmetric_matrix():
    bad = np.eye(6)
    bad[0, 1] = 1.0
    with pytest.raises(ValueError):
        coriolis(bad, np.zeros(6))


# --- itki dağıtımı ------------------------------------------------------------


def test_allocation_matrix_single_thruster():
    b = allocation_matrix([[1.0, 0.0, 0.0]], [[0.0, 0.0, 1.0]])
    # x = +1 m'de aşağı doğru itki -> +Z kuvveti ve −y ekseni etrafında moment
    np.testing.assert_allclose(b[:, 0], [0, 0, 1, 0, -1, 0])


def test_allocation_matrix_pseudo_inverse_recovers_feasible_wrench():
    b = allocation_matrix(
        [[0.2, 0.15, 0], [0.2, -0.15, 0], [-0.2, 0.15, 0], [-0.2, -0.15, 0]],
        [[1, 0, 0], [1, 0, 0], [1, 0, 0], [1, 0, 0]],
    )
    tau = np.array([10.0, 0, 0, 0, 0, 0])
    f = pseudo_inverse(b) @ tau
    np.testing.assert_allclose(b @ f, tau, atol=1e-12)


# --- konfigürasyondan kurulum -------------------------------------------------


def test_example_vehicle_builds_and_matches_hand_computation(example_vehicle_path, pool_env_path):
    env = load_env(pool_env_path)
    v = build_vehicle(load_vehicle_spec(example_vehicle_path), env)

    assert v.mass == pytest.approx(23.0)
    assert v.n_thrusters == 8
    # d_quad (surge) = 1/2 * rho * Cd * A = 0.5 * 1000 * 1.0 * 0.07
    assert v.d_quad[0] == pytest.approx(0.5 * 1000.0 * 1.0 * 0.07)
    assert v.d_quad[2] == pytest.approx(0.5 * 1000.0 * 1.2 * 0.14)
    np.testing.assert_allclose(v.d_quad[3:6], [0.5, 0.6, 0.6])
    # M = M_RB + M_A, köşegen: m + A_u, ...
    np.testing.assert_allclose(np.diag(v.m_total)[0:3], [23 + 6, 23 + 12, 23 + 15])
    np.testing.assert_allclose(v.m_inv @ v.m_total, np.eye(6), atol=1e-12)


def test_example_vehicle_respects_competition_mass_limit(example_vehicle_path, pool_env_path):
    """Şartname Madde 7.2.2: aracın ağırlığı en fazla 25 kg olabilir."""
    v = build_vehicle(load_vehicle_spec(example_vehicle_path), load_env(pool_env_path))
    assert v.mass <= 25.0


def test_example_vehicle_is_slightly_positively_buoyant(example_vehicle_path, pool_env_path):
    env = load_env(pool_env_path)
    v = build_vehicle(load_vehicle_spec(example_vehicle_path), env)
    net = v.buoyancy(env.rho, env.g) - v.weight(env.g)
    assert 0.0 < net < 0.05 * v.weight(env.g)


def test_pure_forward_thrust_gives_no_yaw_moment_and_no_sway(example_vehicle_path, pool_env_path):
    """T10'un ön kontrolü: 4 yatay vektörel itici eşit itkiyle saf ileri kuvvet verir."""
    v = build_vehicle(load_vehicle_spec(example_vehicle_path), load_env(pool_env_path))
    f = np.array([1.0, 1.0, 1.0, 1.0, 0, 0, 0, 0])
    tau = v.b_thr @ f
    assert tau[0] > 0
    assert tau[1] == pytest.approx(0.0, abs=1e-12)  # yanal kuvvet
    assert tau[5] == pytest.approx(0.0, abs=1e-12)  # sapma momenti


def test_altitude_uses_ned_down_convention(pool_env_path):
    env = load_env(pool_env_path)  # flat_depth = 3.0 m
    assert env.altitude(0.0) == pytest.approx(3.0)
    assert env.altitude(2.5) == pytest.approx(0.5)


def test_env_without_seabed_has_infinite_altitude(tmp_path):
    (tmp_path / "e.yaml").write_text(
        "name: open\n"
        "rho: {value: 1025, unit: kg/m^3, source: t}\n"
        "g:   {value: 9.81, unit: m/s^2, source: t}\n",
        encoding="utf-8",
    )
    env = build_env(load_env_spec(tmp_path / "e.yaml"))
    assert env.altitude(10.0) == float("inf")
    np.testing.assert_allclose(env.current_n, np.zeros(3))


def test_singular_mass_matrix_is_rejected(tmp_path, example_vehicle_path, pool_env_path):
    """Kütlesi sıfıra yakın bir araç pozitif tanımlılık kontrolüne takılmalı."""
    from uwsim.params.schema import ParamError

    text = example_vehicle_path.read_text(encoding="utf-8")
    bad = text.replace("mass:        {value: 23.0", "mass:        {value: 0.0")
    assert bad != text
    p = tmp_path / "bad_mass.yaml"
    p.write_text(bad, encoding="utf-8")
    with pytest.raises(ParamError):
        build_vehicle(load_vehicle_spec(p), load_env(pool_env_path))


def test_all_shipped_configs_load(repo_root):
    from uwsim.params.loader import load_thruster_spec

    for env_file in sorted((repo_root / "configs" / "environments").glob("*.yaml")):
        env = build_env(load_env_spec(env_file))
        for veh_file in sorted((repo_root / "configs" / "vehicles").glob("*.yaml")):
            build_vehicle(load_vehicle_spec(veh_file), env)
    for thr_file in sorted((repo_root / "configs" / "thrusters").glob("*.yaml")):
        load_thruster_spec(thr_file)
