"""T13 -- zero-order hold: komut periyot başına **tam bir kez** hesaplanır.

SIM_SPEC_2 1.1'in gerekçesi: `Simulator.run()` komut kancasını
`derivative()` içinden çağırır ve RK4 türevi adım başına **dört kez**
değerlendirir. Bir kontrolcü durum taşıdığı için bu onu `dt`'ye bağımlı
kılar. M6a omurgası komut hesabını dış döngüye taşır; bu dosya o ayrımı
sayarak kanıtlar:

* otonominin `step`'i periyot sayısı kadar çağrılır (adım sayısı kadar değil),
* ZOH periyot başına bir kez **güncellenir**,
* ZOH adım başına dört kez **okunur** (RK4'ün dört değerlendirmesi),
* okuma hiçbir hesap yapmaz ve gerçek durumu kullanmaz.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.autonomy.base import ConstantCommand, ScriptedCommand
from uwsim.core.scheduler import build_closed_loop, run_closed_loop
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

DT = 1e-3
CONTROL_HZ = 50.0
DURATION = 2.0


@pytest.fixture
def setup(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.0232), env)
    return vehicle, env


def test_autonomy_runs_once_per_control_period(setup):
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)
    autonomy = ConstantCommand(0.0, n=sim.n_thrusters)

    result = run_closed_loop(
        sim,
        hold,
        autonomy,
        duration=DURATION,
        dt=DT,
        control_hz=CONTROL_HZ,
        state0=State.rest(depth=5.0),
        log_interval=0.1,
    )

    n_periods = int(round(DURATION * CONTROL_HZ))
    assert autonomy.n_steps == n_periods
    assert hold.n_updates == n_periods
    assert result.n_control_steps == n_periods


def test_the_command_function_is_evaluated_once_per_period_not_per_derivative(setup):
    """En kritik iddia: komut **hesabı** adım başına değil periyot başına.

    Sayaç taşıyan bir komut fonksiyonu kullanılır. Eski mimaride bu sayaç
    `4 × adım sayısı` olurdu (RK4'ün dört değerlendirmesi); yeni omurgada
    periyot sayısına eşittir.
    """
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)
    calls: list[float] = []

    def command_of_time(t: float) -> np.ndarray:
        calls.append(t)
        return np.zeros(sim.n_thrusters)

    run_closed_loop(
        sim,
        hold,
        ScriptedCommand(command_of_time),
        duration=DURATION,
        dt=DT,
        control_hz=CONTROL_HZ,
        state0=State.rest(depth=5.0),
        log_interval=0.1,
    )

    n_periods = int(round(DURATION * CONTROL_HZ))
    n_steps = int(round(DURATION / DT))
    assert len(calls) == n_periods
    assert len(calls) != 4 * n_steps  # eski mimarinin imzası
    # Komut anları tam olarak ızgaradadır (biriktirilmiş zaman değil).
    np.testing.assert_allclose(calls, np.arange(n_periods) / CONTROL_HZ, atol=1e-12)


def test_the_hold_is_read_four_times_per_step_and_only_read(setup):
    """ZOH adım başına dört kez okunur; okuma yalnızca okumadır."""
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)

    run_closed_loop(
        sim,
        hold,
        ConstantCommand(0.0, n=sim.n_thrusters),
        duration=0.2,
        dt=DT,
        control_hz=CONTROL_HZ,
        state0=State.rest(depth=5.0),
        log_interval=0.1,
    )

    n_steps = int(round(0.2 / DT))
    assert hold.n_reads == 4 * n_steps
    assert hold.n_updates == int(round(0.2 * CONTROL_HZ))


def test_the_hold_ignores_the_state_argument(setup):
    """ZOH `state`'i kullanmaz: tuzak nesne verilince bile çalışır.

    Bu, komut yolunun gerçek duruma hiç bakmadığının doğrudan kanıtıdır.
    """
    vehicle, env = setup
    _, hold = build_closed_loop(vehicle, env)

    class Tripwire:
        def __getattr__(self, name):
            raise AssertionError(f"ZOH gerçek duruma baktı: .{name}")

    value = hold(0.0, Tripwire())
    np.testing.assert_array_equal(value, hold.value)


def test_the_command_is_piecewise_constant_over_each_period(setup):
    """Komut periyot boyunca sabit: kayıtta periyot başına tek satır var."""
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)

    result = run_closed_loop(
        sim,
        hold,
        ScriptedCommand(lambda t: np.full(sim.n_thrusters, 10.0 * t)),
        duration=DURATION,
        dt=DT,
        control_hz=CONTROL_HZ,
        state0=State.rest(depth=5.0),
        log_interval=0.1,
    )

    channel = result.channels["cmd.pwm"]
    n_periods = int(round(DURATION * CONTROL_HZ))
    assert len(channel) == n_periods
    np.testing.assert_allclose(channel.t, np.arange(n_periods) / CONTROL_HZ, atol=1e-12)
    # Komut t'nin fonksiyonu olduğu için her periyotta farklı; ızgara üstünde.
    np.testing.assert_allclose(channel.values[:, 0], 10.0 * channel.t, atol=1e-12)


def test_control_period_must_be_an_exact_multiple_of_dt(setup):
    """Tam kat değilse hata. M5'teki `duration/dt` tuzağının aynısı."""
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)
    with pytest.raises(ValueError, match="tam katı değil"):
        run_closed_loop(
            sim,
            hold,
            ConstantCommand(0.0, n=sim.n_thrusters),
            duration=1.0,
            dt=1e-3,
            control_hz=30.0,  # 1/30 s, 1 ms'nin tam katı değil
            state0=State.rest(depth=5.0),
        )


def test_duration_must_be_an_exact_multiple_of_the_control_period(setup):
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)
    with pytest.raises(ValueError, match="tam katı değil"):
        run_closed_loop(
            sim,
            hold,
            ConstantCommand(0.0, n=sim.n_thrusters),
            duration=0.515,
            dt=1e-3,
            control_hz=50.0,
            state0=State.rest(depth=5.0),
        )
