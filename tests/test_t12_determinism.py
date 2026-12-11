"""T12 — Determinizm (SIM_SPEC Bölüm 9).

Kurulum: aynı konfigürasyon + seed iki koşu.
Beklenen: çıktı dosyaları birebir aynı.
"""

from __future__ import annotations

import numpy as np

from tests.conftest import write_env, write_vehicle
from uwsim.core.simulator import Simulator
from uwsim.core.state import State
from uwsim.environment.environment import build_env
from uwsim.io.logger import write_run
from uwsim.params.loader import build_vehicle, load_env_spec, load_vehicle_spec
from uwsim.params.sampling import make_rng, sample_spec

DT = 1e-3
START = State.from_euler([0.0, 0.0, 5.0], 0.15, -0.1, 0.4)

#: Belirsizlik **taşıyan** gönderilen konfigürasyonlar: T12'nin örnekleme
#: yolunu da sınaması için şart (şablon araçta hiç sigma yok, o yüzden her
#: seed aynı aracı verirdi ve test boşa çıkardı).
SHIPPED_VEHICLE = "configs/vehicles/example_auv.yaml"
SHIPPED_ENV = "configs/environments/harbor.yaml"


def _one_run(out_dir, veh_path, env_path, seed):
    """Örneklemeden çıktı dosyalarına kadar tam bir koşu."""
    env_spec, veh_spec = load_env_spec(env_path), load_vehicle_spec(veh_path)
    rng = make_rng(seed)
    env = build_env(env_spec, sample_spec(env_spec, rng))
    vehicle = build_vehicle(veh_spec, env, sample_spec(veh_spec, rng))
    res = Simulator(vehicle, env).run(duration=5.0, dt=DT, state0=START, log_interval=0.02)
    out_dir.mkdir(parents=True, exist_ok=True)
    return write_run(out_dir / "run.csv", res, vehicle, env, seed=seed)


def test_sampling_actually_varies_the_vehicle(tmp_path):
    """Koruma: T12 boşa çıkmasın diye kullanılan konfigürasyonun gerçekten
    belirsizlik taşıdığını doğrular."""
    spec = load_vehicle_spec(SHIPPED_VEHICLE)
    assert any(p.has_uncertainty for p in spec.params.values())
    a = sample_spec(spec, make_rng(1))
    b = sample_spec(spec, make_rng(2))
    assert any(not np.array_equal(a[k], b[k]) for k in a)


def test_two_runs_with_same_seed_produce_identical_files(tmp_path):
    """T12 kabul kriteri: örnekleme + integrasyon + yazma zinciri deterministik."""
    a = _one_run(tmp_path / "a", SHIPPED_VEHICLE, SHIPPED_ENV, seed=4242)
    b = _one_run(tmp_path / "b", SHIPPED_VEHICLE, SHIPPED_ENV, seed=4242)
    assert a[0].read_bytes() == b[0].read_bytes(), "CSV dosyaları farklı"
    assert a[1].read_bytes() == b[1].read_bytes(), "meta veri dosyaları farklı"


def test_different_seed_changes_the_output(tmp_path):
    a = _one_run(tmp_path / "a", SHIPPED_VEHICLE, SHIPPED_ENV, seed=1)
    b = _one_run(tmp_path / "b", SHIPPED_VEHICLE, SHIPPED_ENV, seed=2)
    assert a[0].read_bytes() != b[0].read_bytes()


def test_template_vehicle_has_no_uncertainty_so_seed_is_irrelevant(tmp_path):
    """Test şablonu bilinçli olarak belirsizliksizdir; seed sonucu değiştirmemeli."""
    veh, env = write_vehicle(tmp_path), write_env(tmp_path)
    a = _one_run(tmp_path / "a", veh, env, seed=1)
    b = _one_run(tmp_path / "b", veh, env, seed=2)
    assert a[0].read_bytes() == b[0].read_bytes()


def test_nominal_runs_are_identical_without_a_seed(tmp_path):
    from uwsim.params.loader import load_env, load_vehicle

    veh_path, env_path = write_vehicle(tmp_path), write_env(tmp_path)
    states = []
    for _ in range(2):
        env = load_env(env_path)
        vehicle = load_vehicle(veh_path, env)
        res = Simulator(vehicle, env).run(duration=5.0, dt=DT, state0=START, log_interval=0.1)
        states.append(res.states)
    np.testing.assert_array_equal(states[0], states[1])


def test_trajectory_is_bitwise_reproducible_across_processes(tmp_path):
    """Aynı konfigürasyon ayrı Python süreçlerinde de aynı sonucu vermeli."""
    import subprocess
    import sys

    veh_path, env_path = write_vehicle(tmp_path), write_env(tmp_path)
    script = (
        "import hashlib,sys;"
        "from uwsim.params.loader import load_env, load_vehicle;"
        "from uwsim.core.simulator import Simulator;"
        "from uwsim.core.state import State;"
        f"env=load_env(r'{env_path}');veh=load_vehicle(r'{veh_path}', env);"
        "res=Simulator(veh,env).run(5.0,1e-3,"
        "State.from_euler([0.0,0.0,5.0],0.15,-0.1,0.4),log_interval=0.1);"
        "sys.stdout.write(hashlib.sha256(res.states.tobytes()).hexdigest())"
    )
    outs = [
        subprocess.run(
            [sys.executable, "-c", script], capture_output=True, text=True, check=True
        ).stdout
        for _ in range(2)
    ]
    assert outs[0] == outs[1] and len(outs[0]) == 64


def test_log_interval_does_not_change_the_trajectory(tmp_path):
    """Kayıt sıklığı yalnızca örneklemeyi etkilemeli, integrasyonu değil."""
    from uwsim.params.loader import load_env, load_vehicle

    env = load_env(write_env(tmp_path))
    vehicle = load_vehicle(write_vehicle(tmp_path), env)
    fine = Simulator(vehicle, env).run(duration=5.0, dt=DT, state0=START, log_interval=DT)
    coarse = Simulator(vehicle, env).run(duration=5.0, dt=DT, state0=START, log_interval=0.5)
    idx = np.searchsorted(fine.t, coarse.t)
    np.testing.assert_array_equal(fine.states[idx], coarse.states)
