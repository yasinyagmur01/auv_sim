"""M6b -- sensör konfigürasyonu ve uçtan uca takım koşusu.

SIM_SPEC 7.1'in disiplini sensörlere de uygulanır: her değer `value` +
`unit` + **zorunlu** `source`. Bir gürültü değerinin datasheet'ten mi,
tahminden mi yoksa yer tutucudan mı geldiği bilinmeden kestirim sonuçları
anlamsızdır, o yüzden eksik `source` hata verir.

Son testler altı sensörün tamamını tek bir kapalı döngüde koşturur:
oranların birbirine karışmadığını, her kanalın kendi zaman dizisini
taşıdığını ve çıktının yeniden üretilebilir olduğunu gösterir.
"""

from __future__ import annotations

import numpy as np
import pytest
import yaml

from tests.conftest import write_env, write_vehicle
from uwsim.autonomy.base import ConstantCommand
from uwsim.core.scheduler import HealthPolicy, build_closed_loop, run_closed_loop
from uwsim.core.state import State
from uwsim.io.logger import write_closed_loop
from uwsim.params.loader import load_env, load_vehicle
from uwsim.params.schema import ParamError
from uwsim.sensors import Altimeter, DepthSensor, Dvl, Gnss, Imu, Magnetometer
from uwsim.sensors.config import build_sensors, load_sensor_spec, load_sensors

SUITE = "configs/sensors/example_suite.yaml"

MINIMAL = {
    "name": "tiny",
    "sensors": {
        "depth": {
            "type": "depth",
            "rate_hz": {"value": 10.0, "unit": "Hz", "source": "test"},
        }
    },
}


def _write(tmp_path, data, name="suite.yaml"):
    path = tmp_path / name
    path.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return path


@pytest.fixture
def setup(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.0232), env)
    return vehicle, env


# --------------------------------------------------------------------------- #
# Yükleyici
# --------------------------------------------------------------------------- #


def test_the_example_suite_loads_all_six_sensors(repo_root):
    sensors, spec = load_sensors(repo_root / SUITE)
    kinds = {type(s).__name__ for s in sensors}
    assert kinds == {"Altimeter", "DepthSensor", "Dvl", "Gnss", "Imu", "Magnetometer"}
    assert len(spec.names()) > 30
    assert spec.config_hash  # köken bilgisi çıktıya yazılır


def test_every_parameter_carries_a_source(repo_root):
    """Örnek takımdaki her parametre `source` taşır ve yer tutucular işaretli."""
    _, spec = load_sensors(repo_root / SUITE)
    for name in spec.names():
        assert spec[name].source.strip(), f"{name}: source boş"
    placeholders = [n for n in spec.names() if "YER TUTUCU" in spec[n].source]
    assert len(placeholders) > 20, "yer tutucular açıkça işaretlenmeli"


def test_a_missing_source_is_rejected(tmp_path):
    data = {
        "name": "bad",
        "sensors": {"depth": {"type": "depth", "rate_hz": {"value": 10.0, "unit": "Hz"}}},
    }
    with pytest.raises(ParamError, match="source"):
        load_sensor_spec(_write(tmp_path, data))


def test_a_missing_unit_is_rejected(tmp_path):
    data = {
        "name": "bad",
        "sensors": {"depth": {"type": "depth", "rate_hz": {"value": 10.0, "source": "x"}}},
    }
    with pytest.raises(Exception, match="unit"):
        load_sensor_spec(_write(tmp_path, data))


def test_an_unknown_sensor_type_is_rejected(tmp_path):
    """Sessizce atlanan bir sensör, olmayan bir sensörle aynıdır."""
    data = {
        "name": "bad",
        "sensors": {
            "sonar": {"type": "sidescan", "rate_hz": {"value": 1.0, "unit": "Hz", "source": "x"}}
        },
    }
    spec = load_sensor_spec(_write(tmp_path, data))
    with pytest.raises(ParamError, match="tanınmayan tip"):
        build_sensors(spec)


def test_a_missing_type_is_rejected(tmp_path):
    data = {
        "name": "bad",
        "sensors": {"x": {"rate_hz": {"value": 1.0, "unit": "Hz", "source": "x"}}},
    }
    with pytest.raises(ParamError, match="'type' alanı zorunludur"):
        build_sensors(load_sensor_spec(_write(tmp_path, data)))


def test_units_are_converted_to_si(tmp_path):
    """`ms` -> `s`, `cm` -> `m`: dönüşüm yükleyicide yapılır (SIM_SPEC 0.3)."""
    data = {
        "name": "u",
        "sensors": {
            "depth": {
                "type": "depth",
                "rate_hz": {"value": 10.0, "unit": "Hz", "source": "test"},
                "latency": {"value": 25.0, "unit": "ms", "source": "test"},
                "position": {"value": [10.0, 0.0, 0.0], "unit": "cm", "source": "test"},
            }
        },
    }
    sensors = build_sensors(load_sensor_spec(_write(tmp_path, data)))
    assert sensors[0].latency == pytest.approx(0.025)
    np.testing.assert_allclose(sensors[0].position, [0.1, 0.0, 0.0])


def test_a_wrong_dimension_raises(tmp_path):
    """Zaman beklenen yerde kütle: boyut uyuşmazlığı hata (T8 disiplini)."""
    data = {
        "name": "u",
        "sensors": {
            "depth": {
                "type": "depth",
                "rate_hz": {"value": 10.0, "unit": "Hz", "source": "test"},
                "latency": {"value": 1.0, "unit": "kg", "source": "test"},
            }
        },
    }
    with pytest.raises(Exception, match="boyut|dimension"):
        load_sensor_spec(_write(tmp_path, data))


def test_noise_densities_are_exempt_from_dimension_checks(tmp_path):
    """`rad/s/√Hz` pint ile ifade edilemez: `dimensionless` + `source`.

    SIM_SPEC 7.4'ün `added_mass_diag` için verdiği kararın aynısı. Bu bir
    boşluk değil, belgelenmiş bir kapsam kararıdır.
    """
    data = {
        "name": "u",
        "sensors": {
            "imu": {
                "type": "imu",
                "rate_hz": {"value": 100.0, "unit": "Hz", "source": "test"},
                "gyro": {
                    "noise_density": {
                        "value": 1.75e-4,
                        "unit": "dimensionless",
                        "source": "test -- rad/s/sqrt(Hz)",
                    }
                },
            }
        },
    }
    sensors = build_sensors(load_sensor_spec(_write(tmp_path, data)))
    assert sensors[0].gyro.noise_density == pytest.approx(1.75e-4)


def test_defaults_apply_when_a_field_is_absent(tmp_path):
    sensors = build_sensors(load_sensor_spec(_write(tmp_path, MINIMAL)))
    assert len(sensors) == 1
    sensor = sensors[0]
    assert isinstance(sensor, DepthSensor)
    assert sensor.rate_hz == pytest.approx(10.0)
    assert sensor.latency == 0.0
    assert sensor.rho_assumed is None  # ideal kalibrasyon
    assert sensor.k_dyn == 0.0


def test_the_same_file_gives_the_same_hash(repo_root, tmp_path):
    _, a = load_sensors(repo_root / SUITE)
    _, b = load_sensors(repo_root / SUITE)
    assert a.config_hash == b.config_hash
    changed = yaml.safe_load((repo_root / SUITE).read_text(encoding="utf-8"))
    changed["sensors"]["depth"]["rate_hz"]["value"] = 11.0
    _, c = load_sensors(_write(tmp_path, changed))
    assert c.config_hash != a.config_hash


# --------------------------------------------------------------------------- #
# Uçtan uca takım
# --------------------------------------------------------------------------- #


def _suite():
    """Altı sensör, farklı oranlarda, elle kurulmuş (dosyadan bağımsız)."""
    return [
        Imu(rate_hz=200.0, latency=0.004),
        DepthSensor(rate_hz=20.0, noise_density=20.0),
        Altimeter(rate_hz=10.0, half_angle=0.1, sigma=0.01, max_range=50.0),
        Dvl(rate_hz=8.0, beam_sigma=0.004, max_range=60.0),
        Gnss(rate_hz=1.0, ttff=0.0, sigma_white=1.0),
        Magnetometer(rate_hz=20.0, noise_density=30.0),
    ]


@pytest.mark.slow
def test_the_whole_suite_runs_in_one_closed_loop(setup):
    vehicle, env = setup
    sim, hold = build_closed_loop(vehicle, env)

    result = run_closed_loop(
        sim,
        hold,
        ConstantCommand(1500.0, n=sim.n_thrusters),
        _suite(),
        duration=4.0,
        dt=1e-3,
        control_hz=50.0,
        state0=State.rest(depth=10.0),
        seed=13,
        log_interval=0.1,
        health=HealthPolicy(seabed="warn"),
    )

    # Her sensörün kendi oranı korunmuş (gecikme ilk örnekleri kırptığı için
    # beklenen sayıdan bir eksik olabilir).
    expected = {
        "meas.imu.gyro": 200.0,
        "meas.imu.accel": 200.0,
        "meas.depth": 20.0,
        "meas.altimeter": 10.0,
        "meas.dvl.ground": 8.0,
        "meas.mag.field": 20.0,
    }
    for name, rate in expected.items():
        channel = result.channels[name]
        assert channel.rate_hz == pytest.approx(rate, rel=0.02), name
        np.testing.assert_allclose(np.diff(channel.t), 1.0 / rate, atol=1e-9)

    # GNSS dalgınken geçersiz yayınlar ama kanal yine vardır.
    assert "meas.gnss" in result.channels
    assert result.channels["valid.gnss"].values.max() == 0.0


@pytest.mark.slow
def test_the_suite_run_is_reproducible_and_writable(tmp_path, setup):
    vehicle, env = setup

    outputs = []
    for run in ("a", "b"):
        sim, hold = build_closed_loop(vehicle, env)
        result = run_closed_loop(
            sim,
            hold,
            ConstantCommand(1500.0, n=sim.n_thrusters),
            _suite(),
            duration=2.0,
            dt=1e-3,
            control_hz=50.0,
            state0=State.rest(depth=10.0),
            seed=13,
            log_interval=0.1,
        )
        paths = write_closed_loop(tmp_path / run / "run.csv", result, vehicle, env, seed=13)
        outputs.append([p.read_bytes() for p in paths])

    for first, second in zip(*outputs, strict=True):
        assert first == second
    # Kanal dosyası gerçekten dolu ve `source: sim` etiketli.
    assert outputs[0][2].startswith(b"# source: sim")
    assert outputs[0][2].count(b"\n") > 1000
