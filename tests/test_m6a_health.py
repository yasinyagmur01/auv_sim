"""M6a -- sınır ve sağlık denetimi (SIM_SPEC_2 1.5).

Bu katman olmadan araç zeminin içinden geçer ve kimse fark etmez; görev
simülasyonu "başarılı" ama fiziksel olarak imkânsız koşular üretir. Sessiz
bir yanlış sonuç, gürültülü bir hatadan çok daha pahalıdır.

Sınanan davranışlar: zemin teması olayı ve `stop` politikası, yüzey ihlali,
ıraksama (hız sınırı ve NaN), PWM aralığı, kuaterniyon normu.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.autonomy.base import ConstantCommand
from uwsim.core.scheduler import (
    DivergenceError,
    HealthPolicy,
    ZeroOrderHold,
    build_closed_loop,
    run_closed_loop,
)
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

DT = 1e-3


def _sinking(tmp_path):
    """Negatif yüzerlikli araç: W ≈ 225.6 N, B ≈ 196.2 N, net ≈ 29 N aşağı."""
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.020), env)
    return vehicle, env


def _run(vehicle, env, *, depth, duration, health, duration_dt=DT):
    sim, hold = build_closed_loop(vehicle, env)
    return run_closed_loop(
        sim,
        hold,
        ConstantCommand(0.0, n=sim.n_thrusters),
        duration=duration,
        dt=duration_dt,
        control_hz=50.0,
        state0=State.rest(depth=depth),
        log_interval=0.1,
        health=health,
    )


def test_seabed_contact_is_recorded_as_an_event(tmp_path):
    vehicle, env = _sinking(tmp_path)
    assert env.flat_depth == pytest.approx(20.0)

    result = _run(vehicle, env, depth=19.0, duration=4.0, health=HealthPolicy(seabed="warn"))

    contacts = result.events_of("seabed_contact")
    assert len(contacts) == 1
    assert 0.5 < contacts[0].t < 4.0
    # Olay anında irtifa gerçekten sıfırın altına inmiş.
    assert result.sim.p_n[-1, 2] > 20.0


def test_the_stop_policy_ends_the_run_at_contact(tmp_path):
    vehicle, env = _sinking(tmp_path)

    warned = _run(vehicle, env, depth=19.0, duration=4.0, health=HealthPolicy(seabed="warn"))
    stopped = _run(vehicle, env, depth=19.0, duration=4.0, health=HealthPolicy(seabed="stop"))

    assert stopped.has_event("seabed_contact")
    assert stopped.t[-1] < warned.t[-1]
    # Durduğu anda araç zeminde, altında değil.
    assert stopped.sim.p_n[-1, 2] <= 20.0 + 1e-3


def test_ignoring_the_seabed_records_nothing(tmp_path):
    vehicle, env = _sinking(tmp_path)
    result = _run(vehicle, env, depth=19.0, duration=4.0, health=HealthPolicy(seabed="ignore"))
    assert result.events == []


def test_surface_breach_is_recorded(tmp_path):
    """Pozitif yüzerlikli araç yüzeyin üstüne çıkarsa olay kaydedilir."""
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.030), env)

    result = _run(
        vehicle,
        env,
        depth=1.0,
        duration=4.0,
        health=HealthPolicy(hull_height=0.1, surface_breach="warn"),
    )

    assert result.has_event("surface_breach")
    assert result.sim.p_n[-1, 2] < -0.1


def test_divergence_raises_instead_of_producing_nonsense(tmp_path):
    """Hız sınırı aşılırsa koşu hata verir; sessizce devam etmez."""
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.020, d_quad_heave=0.0), env)

    with pytest.raises(DivergenceError, match="ıraksadı"):
        _run(
            vehicle,
            env,
            depth=5.0,
            duration=4.0,
            health=HealthPolicy(nu_limit=2.0, seabed="ignore"),
        )


def test_a_non_finite_state_is_caught(tmp_path):
    """NaN durum derhal yakalanır."""
    vehicle, env = _sinking(tmp_path)
    sim, hold = build_closed_loop(vehicle, env)
    bad = State.rest(depth=5.0)
    bad.nu[2] = np.nan

    with pytest.raises(DivergenceError, match="sonlu değil"):
        run_closed_loop(
            sim,
            hold,
            ConstantCommand(0.0, n=sim.n_thrusters),
            duration=0.1,
            dt=DT,
            control_hz=50.0,
            state0=bad,
        )


def test_pwm_outside_the_physical_range_is_rejected():
    """Sessiz kırpma yok: dağıtım katmanı sınırları gözetmek zorunda."""
    hold = ZeroOrderHold(4, initial=1500.0, limits=(1100.0, 1900.0))
    hold.set([1100.0, 1500.0, 1900.0, 1700.0])
    with pytest.raises(ValueError, match=r"\[1100, 1900\] dışında"):
        hold.set([1500.0, 1500.0, 1500.0, 2100.0])
    with pytest.raises(ValueError, match="dışında"):
        hold.set([900.0, 1500.0, 1500.0, 1500.0])
    # Reddedilen komut tutulan değeri **değiştirmemiş** olmalı.
    np.testing.assert_array_equal(hold.value, [1100.0, 1500.0, 1900.0, 1700.0])


def test_a_non_finite_command_is_rejected():
    hold = ZeroOrderHold(2)
    with pytest.raises(ValueError, match="sonlu olmalı"):
        hold.set([1500.0, np.nan])


def test_the_command_length_must_match_the_thruster_count():
    hold = ZeroOrderHold(3)
    with pytest.raises(ValueError, match="3 itici var"):
        hold.set([1500.0, 1500.0])


def test_seabed_clear_is_recorded_when_the_vehicle_lifts_off(tmp_path):
    """Zeminden ayrılış da olaydır; tek yönlü bayrak bırakmaz."""
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.030), env)

    result = _run(
        vehicle,
        env,
        depth=20.5,
        duration=4.0,
        health=HealthPolicy(seabed="warn", surface_breach="ignore"),
    )

    assert result.has_event("seabed_clear")
    assert result.events_of("seabed_clear")[0].t > 0.0
