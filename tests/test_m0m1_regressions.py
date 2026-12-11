"""M0/M1 denetiminde bulunan kusurların geri dönmesini engelleyen testler."""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.frames import quat_from_euler
from uwsim.core.simulator import HEAVE_ONLY, Simulator
from uwsim.core.state import State
from uwsim.params.loader import build_vehicle, load_env, load_vehicle, load_vehicle_spec
from uwsim.params.schema import ParamError
from uwsim.physics.rigid_body import check_inertia


def test_range_with_per_component_units_is_rejected():
    """Kusur: `range` birim listesiyle birlikte sessizce ilk birimi kullanıyordu."""
    from uwsim.params.loader import load_param

    raw = {"value": [1.0, 1.0], "unit": ["cm", "m"], "source": "t", "range": [0.0, 2.0]}
    with pytest.raises(ParamError) as exc:
        load_param("x", raw, None)
    assert "range" in str(exc.value)


def test_range_with_single_unit_still_works():
    from uwsim.params.loader import load_param
    from uwsim.params.units import DIM_LENGTH

    p = load_param(
        "h", {"value": 200.0, "unit": "cm", "source": "t", "range": [100.0, 300.0]}, DIM_LENGTH
    )
    np.testing.assert_allclose(p.range, [1.0, 3.0])


def test_state_rotation_cache_is_invalidated_when_q_is_replaced():
    """Kusur: R(q) önbelleği q değiştirilince bayat kalıyordu."""
    s = State.rest()
    np.testing.assert_allclose(s.rotation, np.eye(3))
    s.q = quat_from_euler(0.0, 0.0, np.pi / 2)
    np.testing.assert_allclose(s.rotation @ np.array([1.0, 0, 0]), [0, 1, 0], atol=1e-12)


def test_vehicle_built_for_other_density_is_rejected(tmp_path):
    """Kusur: ½·ρ·Cd·A ile türetilen d_quad başka ρ'lu ortamda sessizce bayatlıyordu."""
    env_pool = load_env(write_env(tmp_path, name="pool", rho=1000.0))
    env_sea = load_env(write_env(tmp_path, name="sea", rho=1025.0))
    # Örnek araç dosyası cd/area kullanır -> d_quad ρ'ya bağlı
    v = build_vehicle(load_vehicle_spec("configs/vehicles/example_auv.yaml"), env_pool)
    assert v.d_quad_needs_rho
    with pytest.raises(ValueError, match="bayat"):
        Simulator(v, env_sea)


def test_vehicle_with_direct_d_quad_runs_in_any_density(tmp_path):
    """d_quad doğrudan verilmişse ρ'ya bağlı değildir, uyarı da olmamalı."""
    env_pool = load_env(write_env(tmp_path, name="pool", rho=1000.0))
    env_sea = load_env(write_env(tmp_path, name="sea", rho=1025.0))
    v = load_vehicle(write_vehicle(tmp_path), env_pool)  # şablon d_quad'ı doğrudan verir
    assert not v.d_quad_needs_rho
    Simulator(v, env_sea, dof_mask=HEAVE_ONLY)  # hata vermemeli


def test_rebuilding_vehicle_for_the_new_density_is_accepted(tmp_path):
    env_sea = load_env(write_env(tmp_path, name="sea", rho=1025.0))
    v = build_vehicle(load_vehicle_spec("configs/vehicles/example_auv.yaml"), env_sea)
    Simulator(v, env_sea)


# --- atalet tensörü fiziksel doğrulaması --------------------------------------


def test_check_inertia_accepts_physical_tensor():
    check_inertia(np.diag([0.45, 0.80, 0.85]))


def test_check_inertia_rejects_negative_principal_moment():
    with pytest.raises(ValueError, match="pozitif tanımlı"):
        check_inertia(np.diag([-0.45, 0.80, 0.85]))


def test_check_inertia_rejects_triangle_inequality_violation():
    """I₁ + I₂ ≥ I₃ ihlali: hiçbir rijit cisim böyle olamaz."""
    with pytest.raises(ValueError, match="üçgen"):
        check_inertia(np.diag([0.05, 0.10, 0.85]))


def test_check_inertia_accepts_the_boundary_case():
    """İnce levha: I₃ = I₁ + I₂ tam sınırda, kabul edilmeli."""
    check_inertia(np.diag([0.3, 0.5, 0.8]))


def test_unphysical_inertia_in_config_is_rejected(tmp_path):
    env = load_env(write_env(tmp_path))
    text = write_vehicle(tmp_path).read_text(encoding="utf-8")
    bad = text.replace("[[0.45,0,0],[0,0.80,0],[0,0,0.85]]", "[[0.05,0,0],[0,0.10,0],[0,0,0.85]]")
    p = tmp_path / "bad_inertia.yaml"
    p.write_text(bad, encoding="utf-8")
    with pytest.raises(ValueError, match="üçgen"):
        build_vehicle(load_vehicle_spec(p), env)
