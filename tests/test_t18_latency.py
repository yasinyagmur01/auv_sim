"""T18 -- gecikme ve jitter.

Gerçek sensörler ölçtüğü anı değil, bir süre sonrasını teslim eder: akustik
uçuş süresi, filtre grup gecikmesi, veri yolu kuyruğu. Gecikme modellenmezse
kontrolcü fazla agresif ayarlanır ve sahada salınır.

Sınanan davranışlar:

1. **Basamak testi.** Ölçülen büyüklükte `t_step` anında basamak varsa,
   ölçüm veri yolunda **tam olarak** `t_step + τ_lat` anında görünür.
2. **Jitter kapalıyken sapma sıfırdır.** Gecikme deterministiktir.
3. **Jitter açıkken** teslim `[τ_lat, τ_lat + jitter]` aralığında kalır ve
   sıfırdan farklı bir dağılım gösterir.
4. **`t_sample` teslim anıyla karıştırılmaz.** Veri yolundaki ölçümün
   `t_sample`'ı ölçümün **alındığı** andır; gecikme `t − t_sample`
   farkından okunur. Kanal kaydı `t_sample` kullanır (RMSE doğru olsun diye).
5. **Gecikmeli ölçüm kaybolmaz:** koşu sonunda teslim edilen ölçüm sayısı
   `floor((T − τ_lat)·r) + 1`'dir.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.autonomy.base import BusProbe
from uwsim.core.bus import Measurement
from uwsim.core.scheduler import build_closed_loop, run_closed_loop
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

DT = 1e-3
CONTROL_HZ = 100.0
RATE = 20.0
T_STEP = 0.5


@dataclass
class StepSensor:
    """`t_step`'ten sonra 1, önce 0 ölçen gürültüsüz sensör.

    Gecikmeyi tek başına görünür kılar: değer ne zaman değiştiyse, veri
    yolunda tam olarak `τ_lat` sonra değişmiş olmalı.
    """

    name: str = "step"
    rate_hz: float = RATE
    t_step: float = T_STEP
    latency: float = 0.0
    jitter: float = 0.0

    def sample(self, t, truth, vehicle, env, rng) -> list[Measurement]:
        value = 1.0 if t >= self.t_step - 1e-12 else 0.0
        return [Measurement(self.name, t, [value], sigma=[0.0])]


@pytest.fixture
def setup(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.0232), env)
    return vehicle, env


def _probe(vehicle, env, sensor, duration=1.5):
    sim, hold = build_closed_loop(vehicle, env)
    probe = BusProbe(sensor.name, n=sim.n_thrusters)
    run_closed_loop(
        sim,
        hold,
        probe,
        [sensor],
        duration=duration,
        dt=DT,
        control_hz=CONTROL_HZ,
        state0=State.rest(depth=5.0),
        seed=1,
        log_interval=0.1,
    )
    return probe


@pytest.mark.parametrize("n_samples", [0, 1, 2, 5])
def test_a_step_appears_exactly_n_samples_later(setup, n_samples):
    """τ_lat = k/r ise basamak tam olarak k örnek sonra görünür."""
    vehicle, env = setup
    latency = n_samples / RATE
    probe = _probe(vehicle, env, StepSensor(latency=latency))

    first = probe.first_time_where(lambda v: v[0] >= 0.5)
    assert first is not None
    assert first == pytest.approx(T_STEP + latency, abs=1.0 / CONTROL_HZ + 1e-9)


def test_without_jitter_the_delay_is_exactly_the_latency(setup):
    """Jitter kapalıyken `t − t_sample` gecikmeye eşittir (kontrol ızgarası payıyla)."""
    vehicle, env = setup
    latency = 0.1
    probe = _probe(vehicle, env, StepSensor(latency=latency))

    t = probe.times()
    t_sample = probe.sample_times()
    seen = np.isfinite(t_sample)
    delay = t[seen] - t_sample[seen]

    # Gecikme en az τ_lat; en fazla τ_lat + bir sensör periyodu + bir kontrol
    # periyodu (en son teslim edilen ölçüm o kadar eski olabilir).
    assert delay.min() >= latency - 1e-9
    assert delay.max() <= latency + 1.0 / RATE + 1.0 / CONTROL_HZ + 1e-9


def test_jitter_spreads_the_delivery_but_never_shortens_it(setup):
    """Jitter gecikmeyi uzatır, asla kısaltmaz."""
    vehicle, env = setup
    latency, jitter = 0.05, 0.04

    arrivals = []
    for seed in range(40):
        sim, hold = build_closed_loop(vehicle, env)
        probe = BusProbe("step", n=sim.n_thrusters)
        run_closed_loop(
            sim,
            hold,
            probe,
            [StepSensor(latency=latency, jitter=jitter)],
            duration=1.5,
            dt=DT,
            control_hz=CONTROL_HZ,
            state0=State.rest(depth=5.0),
            seed=seed,
            log_interval=0.5,
        )
        first = probe.first_time_where(lambda v: v[0] >= 0.5)
        assert first is not None
        arrivals.append(first - T_STEP)

    arrivals = np.array(arrivals)
    assert arrivals.min() >= latency - 1e-9
    assert arrivals.max() <= latency + jitter + 1.0 / CONTROL_HZ + 1e-9
    assert arrivals.std() > 0.0, "jitter açık ama teslim anı hiç değişmedi"


def test_latency_does_not_lose_measurements(setup):
    """Teslim edilen ölçüm sayısı `floor((T − τ_lat)·r) + 1`."""
    vehicle, env = setup
    latency, duration = 0.1, 1.0
    sim, hold = build_closed_loop(vehicle, env)
    probe = BusProbe("step", n=sim.n_thrusters)
    result = run_closed_loop(
        sim,
        hold,
        probe,
        [StepSensor(latency=latency)],
        duration=duration,
        dt=DT,
        control_hz=CONTROL_HZ,
        state0=State.rest(depth=5.0),
        seed=1,
        log_interval=0.5,
    )

    channel = result.channels["meas.step"]
    # Son iç adım `duration − dt` anındadır; koşu sonundaki kayıt anında
    # teslim yapılmaz (o anda otonomi koşmaz, yani tüketicisi yoktur).
    # Dolayısıyla teslim edilenler `t_sample + τ_lat ≤ duration − dt`
    # koşulunu sağlayanlardır.
    expected = math.floor((duration - DT - latency) * RATE + 1e-9) + 1
    assert len(channel) == expected
    assert channel.t[-1] + latency <= duration - DT + 1e-9
    # Kanal `t_sample` taşır: ilk örnek t=0'da alınmıştır, 0.1'de değil.
    assert channel.t[0] == pytest.approx(0.0)
    np.testing.assert_allclose(np.diff(channel.t), 1.0 / RATE, atol=1e-12)


def test_the_channel_records_sample_time_not_delivery_time(setup):
    """Kanal `t_sample` kaydeder; RMSE hesabı bu yüzden doğru hizalanır."""
    vehicle, env = setup
    latency = 0.25
    sim, hold = build_closed_loop(vehicle, env)
    probe = BusProbe("step", n=sim.n_thrusters)
    result = run_closed_loop(
        sim,
        hold,
        probe,
        [StepSensor(latency=latency)],
        duration=1.5,
        dt=DT,
        control_hz=CONTROL_HZ,
        state0=State.rest(depth=5.0),
        seed=1,
        log_interval=0.5,
    )

    channel = result.channels["meas.step"]
    first_one = float(channel.t[np.argmax(channel.values[:, 0] >= 0.5)])
    # Basamak t=0.5'te ÖLÇÜLDÜ; teslim 0.75'te oldu ama kayıt 0.5 der.
    assert first_one == pytest.approx(T_STEP, abs=1e-9)
    # Oysa yığın onu 0.75'te gördü.
    seen_at = probe.first_time_where(lambda v: v[0] >= 0.5)
    assert seen_at == pytest.approx(T_STEP + latency, abs=1.0 / CONTROL_HZ + 1e-9)


def test_a_slow_sensor_keeps_its_value_between_samples(setup):
    """1 Hz'lik bir sensör, 100 Hz kontrol döngüsünde son değerini taşır.

    Veri yolu **son teslim edileni** tutar; kontrolcünün ölçümün yaşını
    (`bus.age`) sorgulaması bu yüzden mümkün olmak zorundadır.
    """
    vehicle, env = setup
    probe = _probe(vehicle, env, StepSensor(rate_hz=1.0, t_step=0.5), duration=2.0)

    t_sample = probe.sample_times()
    seen = np.isfinite(t_sample)
    # 1 Hz sensörün t_sample'ı tam saniyelerde takılı kalır.
    unique = np.unique(np.round(t_sample[seen], 9))
    np.testing.assert_allclose(unique, [0.0, 1.0], atol=1e-9)
