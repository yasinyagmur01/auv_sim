"""T15 -- gürültü istatistiği ve datasheet dönüşümü.

Bu test **sensör modellerini** sınar, simülasyonu değil. Dört iddia:

1. Üretilen gürültünün örnek standart sapması, beyan edilen σ'ya
   `1/√(2(n−1))` içinde eşittir (σ tahmininin kendi göreli hatası budur --
   M5'te karar 53'e yol açan ders).
2. **`σ_c/√Δt` dönüşümü iki farklı örnekleme oranında tutarlıdır.**
   Doğru niceliksel değişmez şudur: sabit bir süre boyunca alınan
   örneklerin **ortalamasının** sapması örnekleme oranından bağımsızdır ve
   gürültü yoğunluğuna eşittir. `σ_sample = σ_c·√r` olduğundan
   `σ_ortalama = σ_sample/√N = σ_c·√r/√(r·T) = σ_c/√T`. Dönüşüm yanlış
   yapılırsa (ör. `σ_c·√Δt` ya da ham `σ_c`) bu değişmez bozulur ve
   kestirimci örnekleme oranını değiştirdiğinde sessizce kayar.
3. Hareketsiz ve yatay bir araçta ivmeölçer `[0, 0, −g]` okur. Gövde z
   ekseni aşağı baktığı için işaret negatiftir; bu işaret en sık yapılan
   hatadır.
4. Bias rastgele yürüyüşünün sapması `σ_rw·√T` ile büyür.

Ayrıca doyma ve kuantizasyonun gerçekten uygulandığı sınanır.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.scheduler import TruthView
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.sensors.base import deg_per_sqrt_hour_to_si, sensor_rng, white_sigma
from uwsim.sensors.imu import Imu, TriadErrors

N = 100_000
#: σ tahmininin kendi göreli hatası: 1/√(2(n−1)).
SIGMA_REL_ERR = 1.0 / math.sqrt(2.0 * (N - 1))


@pytest.fixture
def setup(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.0232), env)
    return vehicle, env


def _truth(vehicle, env, state: State) -> TruthView:
    """Sabit, sıfır ivmeli bir gerçek-durum görünümü (sensör testi için)."""
    return TruthView(state, 0.0, lambda t, st: (np.zeros(6), np.zeros(6)))


def _stationary_imu(rate_hz: float, density: float) -> Imu:
    return Imu(
        name="imu",
        rate_hz=rate_hz,
        gyro=TriadErrors(noise_density=density),
        accel=TriadErrors(),
    )


def test_sample_sigma_matches_the_declared_sigma(setup):
    """Üretilen gürültünün σ'sı beyan edilenle uyuşur."""
    vehicle, env = setup
    imu = _stationary_imu(200.0, 1.75e-4)
    truth = _truth(vehicle, env, State.rest(depth=5.0))
    rng = sensor_rng(11, "imu")

    samples = np.array(
        [imu.sample(i * imu.dt, truth, vehicle, env, rng)[0].value for i in range(N)]
    )
    declared = imu.sample(0.0, truth, vehicle, env, rng)[0].sigma[0]

    assert declared == pytest.approx(white_sigma(1.75e-4, 1.0 / 200.0))
    for axis in range(3):
        measured = float(np.std(samples[:, axis], ddof=1))
        assert measured == pytest.approx(declared, rel=4 * SIGMA_REL_ERR)
        assert float(np.mean(samples[:, axis])) == pytest.approx(
            0.0, abs=5 * declared / math.sqrt(N)
        )


@pytest.mark.parametrize("rate_hz", [50.0, 200.0, 800.0])
def test_the_density_conversion_is_rate_independent(setup, rate_hz):
    """`σ_c/√Δt` dönüşümünün asıl değişmezi: 1 s ortalamasının sapması = σ_c.

    Bu, oranı değiştirince bozulmayan tek doğru niceliktir. Dönüşüm yanlış
    yapılırsa (ham `σ_c` ya da `σ_c·√Δt`) buradaki sayı oranla kayar.
    """
    vehicle, env = setup
    density = 1.75e-4
    window = 1.0
    n_windows = 400
    per_window = int(round(rate_hz * window))

    imu = _stationary_imu(rate_hz, density)
    truth = _truth(vehicle, env, State.rest(depth=5.0))
    rng = sensor_rng(5, "imu")

    means = np.empty(n_windows)
    for w in range(n_windows):
        acc = 0.0
        for i in range(per_window):
            acc += float(imu.sample(i * imu.dt, truth, vehicle, env, rng)[0].value[0])
        means[w] = acc / per_window

    expected = density / math.sqrt(window)
    rel = 1.0 / math.sqrt(2.0 * (n_windows - 1))
    assert float(np.std(means, ddof=1)) == pytest.approx(expected, rel=5 * rel)


def test_degrees_per_sqrt_hour_conversion():
    """`1 °/√h = (π/180)/60 rad/s/√Hz` (√h = 60 √s)."""
    assert deg_per_sqrt_hour_to_si(1.0) == pytest.approx(math.pi / 180.0 / 60.0)
    # Örnek dosyadaki 0.6 °/√h, 1.75e-4 rad/s/√Hz'e karşılık gelir.
    assert deg_per_sqrt_hour_to_si(0.6) == pytest.approx(1.745e-4, rel=1e-3)


def test_a_stationary_level_vehicle_reads_minus_g_on_the_z_axis(setup):
    """İvmeölçer özgül kuvvet ölçer: hareketsizken `[0, 0, −g]`.

    Gövde z ekseni **aşağı** baktığı için işaret negatiftir. Bu işaret
    yanlışsa kestirimci yönelimi baş aşağı bulur.
    """
    vehicle, env = setup
    imu = Imu(rate_hz=100.0)
    truth = _truth(vehicle, env, State.rest(depth=5.0))
    rng = sensor_rng(1, "imu")

    accel = imu.sample(0.0, truth, vehicle, env, rng)[1]
    np.testing.assert_allclose(accel.value, [0.0, 0.0, -env.g], atol=1e-12)
    gyro = imu.sample(0.0, truth, vehicle, env, rng)[0]
    np.testing.assert_allclose(gyro.value, np.zeros(3), atol=1e-12)


def test_the_accelerometer_rotates_with_attitude(setup):
    """90° pitch'te yerçekimi x eksenine döner.

    θ = +90° (burun yukarı) iken gövde x ekseni yukarı bakar, dolayısıyla
    özgül kuvvetin x bileşeni `+g` olur.
    """
    vehicle, env = setup
    imu = Imu(rate_hz=100.0)
    state = State.from_euler([0.0, 0.0, 5.0], 0.0, math.pi / 2.0, 0.0)
    accel = imu.sample(0.0, _truth(vehicle, env, state), vehicle, env, sensor_rng(1, "imu"))[1]
    np.testing.assert_allclose(accel.value, [env.g, 0.0, 0.0], atol=1e-9)


def test_the_lever_arm_adds_centripetal_acceleration(setup):
    """IMU gövde orijninde değilse dönme merkezkaç ivmesi ekler.

    Sabit `r` hızıyla yaw dönüşünde IMU `r_imu = [L,0,0]` noktasında
    `−ω²L` kadar x ivmesi görür (merkeze doğru).
    """
    vehicle, env = setup
    length = 0.5
    rate = 2.0
    imu = Imu(rate_hz=100.0, position=[length, 0.0, 0.0])
    state = State(
        p_n=np.array([0.0, 0.0, 5.0]),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        nu=np.array([0.0, 0.0, 0.0, 0.0, 0.0, rate]),
    )
    accel = imu.sample(0.0, _truth(vehicle, env, state), vehicle, env, sensor_rng(1, "imu"))[1]
    np.testing.assert_allclose(accel.value, [-(rate**2) * length, 0.0, -env.g], atol=1e-9)


def test_bias_random_walk_grows_as_sqrt_time(setup):
    """Bias'ın sapması `σ_rw·√T` ile büyür."""
    vehicle, env = setup
    density = 1e-3
    rate = 100.0
    duration = 4.0
    n_runs = 300
    truth = _truth(vehicle, env, State.rest(depth=5.0))

    finals = np.empty(n_runs)
    for run in range(n_runs):
        imu = Imu(rate_hz=rate, gyro=TriadErrors(bias_density=density))
        rng = sensor_rng(run, "imu")
        for i in range(int(rate * duration)):
            imu.sample(i / rate, truth, vehicle, env, rng)
        finals[run] = imu.gyro_bias[0]

    expected = density * math.sqrt(duration)
    rel = 1.0 / math.sqrt(2.0 * (n_runs - 1))
    assert float(np.std(finals, ddof=1)) == pytest.approx(expected, rel=6 * rel)


def test_saturation_and_quantization_are_applied(setup):
    vehicle, env = setup
    limit, lsb = 0.5, 0.01
    imu = Imu(
        rate_hz=100.0,
        gyro=TriadErrors(noise_density=0.1, limit=limit, lsb=lsb),
    )
    state = State(
        p_n=np.zeros(3),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        nu=np.array([0.0, 0.0, 0.0, 5.0, 0.0, 0.0]),  # sınırın çok üstünde
    )
    truth = _truth(vehicle, env, state)
    rng = sensor_rng(2, "imu")

    values = np.array(
        [imu.sample(i * imu.dt, truth, vehicle, env, rng)[0].value for i in range(50)]
    )
    assert np.all(np.abs(values) <= limit + 1e-12)
    np.testing.assert_allclose(values / lsb, np.round(values / lsb), atol=1e-9)
    assert values[:, 0].max() == pytest.approx(limit, abs=lsb)


def test_axis_errors_are_deterministic_not_random(setup):
    """Ölçek ve hizalanmasızlık **sabit** hatalardır, gürültü değil."""
    from uwsim.sensors.base import AxisErrors

    vehicle, env = setup
    axes = AxisErrors(
        scale=[0.01, 0.0, 0.0],
        misalignment=np.array([[0.0, 0.02, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]),
    )
    imu = Imu(rate_hz=100.0, gyro=TriadErrors(axes=axes))
    state = State(
        p_n=np.zeros(3),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        nu=np.array([0.0, 0.0, 0.0, 1.0, 1.0, 0.0]),
    )
    truth = _truth(vehicle, env, state)
    rng = sensor_rng(3, "imu")

    first = imu.sample(0.0, truth, vehicle, env, rng)[0].value
    second = imu.sample(imu.dt, truth, vehicle, env, rng)[0].value
    np.testing.assert_array_equal(first, second)
    # p ekseni %1 ölçek hatası + q'dan %2 sızma.
    np.testing.assert_allclose(first, [1.01 + 0.02, 1.0, 0.0], atol=1e-12)
