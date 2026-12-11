"""T14 -- ayrık katmanlar açıkken determinizm bozulmaz.

SIM_SPEC 2.3: aynı tohum + aynı konfigürasyon -> **bit düzeyinde** aynı
çıktı. M6a sensör gürültüsü ve ayrık karar katmanı ekler; ikisi de bunu
bozabilir. Bu dosya üç şeyi sınar:

1. Aynı tohumla iki koşu bit düzeyinde aynı (aynı süreçte).
2. Aynı tohumla iki koşu bit düzeyinde aynı (**ayrı süreçte**) -- sözlük
   sırası, hash tohumu ve ithal sırası gibi süreç başına değişen şeylerden
   etkilenmediğinin kanıtı.
3. Farklı tohum farklı sonuç verir (testin boş olmadığının kanıtı).

Ayrıca RNG akışlarının **ada göre** türetildiğini sınar: sensör listesine
yeni bir sensör eklemek var olanların gürültüsünü kaydırmaz. Bu, eski
koşuların yeniden üretilebilmesi için gereklidir.

Buradaki test sensörü, `tests/test_extensibility.py`'nin kuvvet kaynağı
için yaptığının aynısını sensörler için yapar: `uwsim` içinde **hiçbir
satır değiştirmeden** yeni bir `SensorSource` takılabildiğini gösterir.
"""

from __future__ import annotations

import subprocess
import sys
import textwrap
from dataclasses import dataclass

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.autonomy.base import ConstantCommand
from uwsim.core.bus import Measurement
from uwsim.core.scheduler import build_closed_loop, run_closed_loop
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.sensors.base import white_sigma

DT = 1e-3
CONTROL_HZ = 50.0
DURATION = 1.0


@dataclass
class NoisyDepth:
    """Gürültülü derinlik sensörü -- `uwsim` değiştirilmeden takılır.

    Gerçek sensör modeli `uwsim/sensors/depth.py`'de (M6b); buradaki,
    omurganın determinizmini sınamak için en küçük örnektir.
    """

    name: str = "test_depth"
    rate_hz: float = 20.0
    density: float = 0.01
    latency: float = 0.0
    jitter: float = 0.0

    def sample(self, t, state, vehicle, env, rng) -> list[Measurement]:
        sigma = white_sigma(self.density, 1.0 / self.rate_hz)
        return [
            Measurement(
                name=self.name,
                t_sample=t,
                value=[state.depth + rng.normal(0.0, sigma)],
                sigma=[sigma],
            )
        ]


@dataclass
class NoisyYaw:
    """İkinci bir gürültülü sensör; akış bağımsızlığını sınamak için."""

    name: str = "test_yaw"
    rate_hz: float = 10.0

    def sample(self, t, state, vehicle, env, rng) -> list[Measurement]:
        return [
            Measurement(
                name=self.name,
                t_sample=t,
                value=[state.euler[2] + rng.normal(0.0, 0.01)],
                sigma=[0.01],
            )
        ]


@pytest.fixture
def setup(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.0232), env)
    return vehicle, env


def _run(vehicle, env, seed, sensors=None):
    sim, hold = build_closed_loop(vehicle, env)
    return run_closed_loop(
        sim,
        hold,
        ConstantCommand(0.0, n=sim.n_thrusters),
        [NoisyDepth()] if sensors is None else sensors,
        duration=DURATION,
        dt=DT,
        control_hz=CONTROL_HZ,
        state0=State.rest(depth=5.0),
        seed=seed,
        log_interval=0.05,
    )


def test_same_seed_gives_bit_identical_results(setup):
    vehicle, env = setup
    a = _run(vehicle, env, seed=7)
    b = _run(vehicle, env, seed=7)

    np.testing.assert_array_equal(a.sim.states, b.sim.states)
    np.testing.assert_array_equal(a.sim.t, b.sim.t)
    assert sorted(a.channels) == sorted(b.channels)
    for name in a.channels:
        np.testing.assert_array_equal(a.channels[name].t, b.channels[name].t)
        np.testing.assert_array_equal(a.channels[name].values, b.channels[name].values)


def test_different_seed_gives_different_noise(setup):
    """Testin boş olmadığının kanıtı: tohum gerçekten gürültüyü belirliyor."""
    vehicle, env = setup
    a = _run(vehicle, env, seed=7)
    b = _run(vehicle, env, seed=8)
    assert not np.array_equal(
        a.channels["meas.test_depth"].values, b.channels["meas.test_depth"].values
    )


def test_adding_a_sensor_does_not_shift_existing_streams(setup):
    """RNG akışı ada göre türetilir, liste sırasına göre değil.

    Bu olmadan, sensör listesine bir ekleme yapmak bütün eski koşuların
    yeniden üretilemez hâle gelmesine yol açardı.
    """
    vehicle, env = setup
    alone = _run(vehicle, env, seed=7, sensors=[NoisyDepth()])
    together = _run(vehicle, env, seed=7, sensors=[NoisyYaw(), NoisyDepth()])
    np.testing.assert_array_equal(
        alone.channels["meas.test_depth"].values,
        together.channels["meas.test_depth"].values,
    )


SCRIPT = textwrap.dedent(
    """
    import sys
    from dataclasses import dataclass
    import numpy as np
    sys.path.insert(0, {root!r})
    from uwsim.core.bus import Measurement
    from uwsim.core.scheduler import build_closed_loop, run_closed_loop
    from uwsim.core.state import State
    from uwsim.params.loader import load_env, load_vehicle
    from uwsim.autonomy.base import ConstantCommand
    from uwsim.io.logger import write_closed_loop
    from uwsim.sensors.base import white_sigma

    @dataclass
    class NoisyDepth:
        name: str = "test_depth"
        rate_hz: float = 20.0
        density: float = 0.01
        latency: float = 0.0
        jitter: float = 0.0
        def sample(self, t, state, vehicle, env, rng):
            sigma = white_sigma(self.density, 1.0 / self.rate_hz)
            return [Measurement(self.name, t, [state.depth + rng.normal(0.0, sigma)],
                                sigma=[sigma])]

    env = load_env({env_path!r})
    vehicle = load_vehicle({veh_path!r}, env)
    sim, hold = build_closed_loop(vehicle, env)
    result = run_closed_loop(sim, hold, ConstantCommand(0.0, n=sim.n_thrusters),
                             [NoisyDepth()], duration=1.0, dt=1e-3, control_hz=50.0,
                             state0=State.rest(depth=5.0), seed=7, log_interval=0.05)
    write_closed_loop({out!r}, result, vehicle, env, seed=7)
    """
)


@pytest.mark.slow
def test_two_separate_processes_produce_identical_files(tmp_path, setup, repo_root):
    vehicle, env = setup
    env_path = write_env(tmp_path, rho=1000.0)
    veh_path = write_vehicle(tmp_path, volume=0.0232)

    outputs = []
    for run in ("a", "b"):
        out_dir = tmp_path / run
        out_dir.mkdir()
        script = out_dir / "run.py"
        script.write_text(
            SCRIPT.format(
                root=str(repo_root),
                env_path=str(env_path),
                veh_path=str(veh_path),
                out=str(out_dir / "run.csv"),
            ),
            encoding="utf-8",
        )
        proc = subprocess.run(
            [sys.executable, "-I", str(script)], capture_output=True, text=True, timeout=600
        )
        assert proc.returncode == 0, proc.stderr
        outputs.append(out_dir)

    for suffix in ("run.csv", "run.csv.meta.json", "run.csv.channels.csv", "run.csv.events.csv"):
        first = (outputs[0] / suffix).read_bytes()
        second = (outputs[1] / suffix).read_bytes()
        assert first == second, f"{suffix} iki süreçte farklı"
        assert len(first) > 0
