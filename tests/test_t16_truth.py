"""T16 -- otonomi yığını gerçek durumu göremez.

SIM_SPEC_2 1.1'in ikinci gerekçesi: mevcut mimaride komut kancası gerçek
`state`'i alıyordu, yani kontrolcü gerçek araçta asla sahip olmayacağı
mükemmel bilgiyle test ediliyordu. Böyle bir test geçer, araç batar.

Bu dosya ayrımı **iddia etmek yerine kanıtlar**. Dört bağımsız yol:

1. **İmza.** `autonomy.step` yalnızca `(t, bus)` alır; `state` adında bir
   parametresi yoktur.
2. **Erişilemezlik.** Veri yolunda `State` örneği yoktur; yalnızca
   `Measurement` vardır ve veri yolu bilinen gerçek-durum adlarına
   (`state`, `truth`, ...) cevap vermez.
3. **Kopya olmak.** Her ölçüm dizisi, durum vektörüne bakan bir görünüm
   (view) değil kendi verisine sahip bir **kopyadır** -- aksi hâlde
   `value.base` üzerinden bütün durum vektörüne ulaşılabilirdi.
4. **Salt okunurluk.** Veri yoluna yazılamaz, ölçüm dizileri
   değiştirilemez; yığın dünyayı gözlemler, kurcalamaz.

Gerçek durumun kaydedildiği `truth.*` kanalları **sonuçta** bulunur
(kestirim metrikleri için gerekli) ama koşu sırasında veri yolunda değildir;
bu da sınanır.
"""

from __future__ import annotations

import inspect
from dataclasses import dataclass

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.autonomy.base import ConstantCommand
from uwsim.core.bus import Measurement, MeasurementBus
from uwsim.core.scheduler import Autonomy, AutonomyOutput, build_closed_loop, run_closed_loop
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

FORBIDDEN = ("state", "truth", "vehicle", "env", "sim", "simulator", "x", "nu", "p_n")


@dataclass
class TruthSeekingSensor:
    """Gerçek durumu okuyan normal bir sensör (buna izin var)."""

    name: str = "probe"
    rate_hz: float = 50.0

    def sample(self, t, state, vehicle, env, rng) -> list[Measurement]:
        return [
            Measurement(self.name, t, state.p_n, sigma=[0.1, 0.1, 0.1]),
            Measurement(f"{self.name}.nu", t, state.nu, sigma=np.full(6, 0.01)),
        ]


class Spy:
    """Gerçek duruma ulaşmaya çalışan otonomi. Bulduğu her şeyi kaydeder."""

    def __init__(self) -> None:
        self.leaks: list[str] = []
        self.seen_buses: list[MeasurementBus] = []
        self.n_steps = 0

    def step(self, t: float, bus: MeasurementBus) -> AutonomyOutput:
        self.n_steps += 1
        self.seen_buses.append(bus)

        for name in FORBIDDEN:
            if hasattr(bus, name):
                self.leaks.append(f"bus.{name}")
            if name in bus:
                self.leaks.append(f"bus[{name!r}]")

        for key in bus:
            m = bus[key]
            if isinstance(m, State):
                self.leaks.append(f"bus[{key!r}] bir State")
            if getattr(m.value, "base", None) is not None:
                self.leaks.append(f"bus[{key!r}].value bir görünüm (view)")
            if isinstance(getattr(m, "state", None), State):
                self.leaks.append(f"bus[{key!r}].state")

        return AutonomyOutput(command=np.zeros(1))


@pytest.fixture
def setup(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.0232), env)
    return vehicle, env


def test_the_autonomy_signature_has_no_state_parameter():
    params = list(inspect.signature(Autonomy.step).parameters)
    assert params == ["self", "t", "bus"]
    assert not any(p in FORBIDDEN for p in params)
    # Somut bir uygulama da aynı sözleşmeye uyar.
    assert list(inspect.signature(ConstantCommand.step).parameters) == ["self", "t", "bus"]


def test_a_spy_autonomy_finds_no_path_to_the_truth(setup):
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)
    spy = Spy()

    run_closed_loop(
        sim,
        hold,
        spy,
        [TruthSeekingSensor()],
        duration=0.5,
        dt=1e-3,
        control_hz=50.0,
        state0=State.from_euler([1.0, 2.0, 5.0], 0.1, 0.2, 0.3),
        seed=3,
        log_interval=0.1,
    )

    assert spy.n_steps == 25
    assert spy.leaks == [], f"gerçek duruma sızıntı: {spy.leaks}"
    assert "probe" in spy.seen_buses[-1]  # veri yolu gerçekten dolu


def test_measurement_arrays_own_their_data(setup):
    """Ölçüm dizisi kopya olmalı; görünüm olsa `.base` durum vektörü olurdu."""
    state = State.from_euler([1.0, 2.0, 3.0], 0.0, 0.0, 0.0)
    m = Measurement("probe", 0.0, state.p_n, sigma=[1.0, 1.0, 1.0])
    assert m.value.base is None
    assert not np.shares_memory(m.value, state.p_n)
    # Kaynağı değiştirmek ölçümü değiştirmez.
    moved = State.from_euler([9.0, 9.0, 9.0], 0.0, 0.0, 0.0)
    np.testing.assert_array_equal(m.value, [1.0, 2.0, 3.0])
    assert not np.shares_memory(m.value, moved.p_n)


def test_the_bus_is_read_only_for_the_autonomy():
    bus = MeasurementBus()
    bus.publish(Measurement("depth", 0.0, [5.0], sigma=[0.01]))
    with pytest.raises(TypeError, match="salt okunur"):
        bus["depth"] = Measurement("depth", 0.0, [0.0])
    with pytest.raises(ValueError, match="read-only|assignment destination"):
        bus["depth"].value[0] = 99.0
    np.testing.assert_array_equal(bus["depth"].value, [5.0])


def test_truth_channels_exist_in_the_result_but_not_on_the_bus(setup):
    """Gerçek durum metrikler için kaydedilir ama veri yoluna girmez."""
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)
    spy = Spy()

    result = run_closed_loop(
        sim,
        hold,
        spy,
        [TruthSeekingSensor()],
        duration=0.2,
        dt=1e-3,
        control_hz=50.0,
        state0=State.rest(depth=4.0),
        seed=1,
        log_interval=0.1,
    )

    assert "truth.p_n" in result.channels
    assert "truth.nu" in result.channels
    for bus in spy.seen_buses:
        assert not any(name.startswith("truth.") for name in bus)
    np.testing.assert_allclose(result.channels["truth.p_n"].values[0], [0.0, 0.0, 4.0])


def test_the_scheduler_rejects_a_non_conforming_autonomy(setup):
    """`AutonomyOutput` dönmeyen bir yığın reddedilir (sessiz kabul yok)."""
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)

    class Bad:
        def step(self, t, bus):
            return np.zeros(1)

    with pytest.raises(TypeError, match="AutonomyOutput"):
        run_closed_loop(
            sim, hold, Bad(), duration=0.1, dt=1e-3, control_hz=50.0, state0=State.rest(depth=1.0)
        )
