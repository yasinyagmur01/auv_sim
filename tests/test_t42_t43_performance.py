"""T42-T43: toplu türev = tekil türev, paralel = sıralı.

M13'ün kabul testleri. İkisinin de ortak gerekçesi performansın
**doğruluk pahasına** alınmaması: hızlı ama farklı sonuç veren bir yol,
yavaş doğru yoldan kötüdür, çünkü hangisinin doğru olduğu artık
bilinemez.
"""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from uwsim.core.parallel import (
    CampaignResult,
    RunSpec,
    _apply_overrides,
    results_identical,
    run_many,
    run_one,
)
from uwsim.core.simulator import STATE_SIZE, Simulator, default_sources
from uwsim.core.state import State
from uwsim.io.bridge import (
    MAVLINK_MESSAGES,
    ROS2_TOPICS,
    SOURCE_TAG,
    BridgeMappingError,
    RealTimeClock,
    manifest,
    mavlink_message,
    ros2_topic,
)
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.batch import (
    BatchSimulator,
    UnsupportedSourceError,
    coriolis_force_batch,
    cross_batch,
    damping_force_batch,
    quat_derivative_batch,
    rk4_batch,
    rotation_batch,
    run_batch,
)
from uwsim.physics.thrusters import ThrusterBank

VEHICLE = "configs/vehicles/example_auv.yaml"
#: Akıntılı ortam: türevin **bütün** terimleri aktif olsun.
ENV_TEMPLATE = """\
rho: {{value: {rho}, unit: "kg/m^3", source: "test"}}
g: {{value: 9.81, unit: "m/s^2", source: "test"}}
current_n: {{value: [{cx}, {cy}, {cz}], unit: "m/s", source: "test"}}
flat_depth: {{value: 20.0, unit: "m", source: "test"}}
"""


@pytest.fixture(scope="module")
def setup(tmp_path_factory):
    path = tmp_path_factory.mktemp("perf") / "sea.yaml"
    path.write_text(ENV_TEMPLATE.format(rho=1025.0, cx=0.2, cy=-0.15, cz=0.05), encoding="utf-8")
    env = load_env(path)
    vehicle = load_vehicle(VEHICLE, env)
    bank = ThrusterBank.from_vehicle(vehicle)
    return str(path), env, vehicle, bank


@pytest.fixture(scope="module")
def random_states(setup):
    """300 rastgele durum: M5'in çapraz doğrulama kalıbı.

    Durumlar fiziksel olarak **anlamsız** olabilir (rastgele kuaterniyon,
    rastgele itki): amaç fiziği değil, iki uygulamanın cebirsel
    eşitliğini sınamak. Bu bilinçli: fiziksel olarak dar bir kümede iki
    yol ayrışsa bile fark görünmeyebilir.
    """
    _, _, _, bank = setup
    rng = np.random.default_rng(20_260_101)
    n = 300
    x = np.zeros((n, STATE_SIZE + bank.n))
    x[:, 0:2] = rng.uniform(-50.0, 50.0, (n, 2))
    x[:, 2] = rng.uniform(0.2, 19.0, n)  # derinlik: batmış hacim tablosunun içinde
    q = rng.normal(size=(n, 4))
    x[:, 3:7] = q / np.linalg.norm(q, axis=1, keepdims=True)
    x[:, 7:13] = rng.uniform(-1.5, 1.5, (n, 6))
    x[:, STATE_SIZE:] = rng.uniform(-40.0, 40.0, (n, bank.n))
    return x


# --- T42: toplu türev = tekil türev --------------------------------------


def test_t42_batch_derivative_matches_the_reference(setup, random_states):
    """300 rastgele durumda bağıl fark < 1e-12.

    Ölçüm: mutlak en büyük fark 1.4e-14, bağıl 1.4e-13. Fark sıfır
    değil ve olmamalı: toplu yol `tau @ M⁻¹ᵀ`, tekil yol `M⁻¹ @ tau`
    hesaplıyor; matematiksel olarak aynı, kayan noktada son bitlerde
    ayrışır. Eşik bu ayrışmayı tolere eder ama **gerçek** bir
    farklılığı tolere etmez (1e-13 ile 1e-6 arası üç mertebe boşluk
    var).

    Toplama sırası referansla aynı tutuldu (hidrostatik, sönüm, C_RB,
    C_A, akıntı, iticiler); kayan nokta toplaması birleşmeli olmadığı
    için sıra son bitleri belirler.
    """
    env_path, env, vehicle, bank = setup
    reference = Simulator(vehicle, env, thrusters=bank, voltage=16.0)
    batch = BatchSimulator(vehicle, env, thrusters=bank)

    got = batch.derivative(0.0, random_states)[:, :STATE_SIZE]
    want = np.array(
        [reference.derivative(0.0, row)[:STATE_SIZE] for row in random_states], dtype=float
    )
    absolute = np.abs(got - want)
    relative = absolute / np.maximum(np.abs(want), 1e-6)
    assert relative.max() < 1e-12, (
        f"bağıl fark {relative.max():.3e}; en kötü bileşen "
        f"{np.unravel_index(np.argmax(relative), relative.shape)}"
    )
    assert absolute.max() < 1e-10


def test_t42_batch_pieces_match_their_scalar_counterparts(setup, random_states):
    """Parçaların her biri ayrı ayrı doğrulanır.

    Toplam eşleşse bile iki hata birbirini götürebilir. Her yapı taşı
    (dönüş matrisi, kuaterniyon türevi, çapraz çarpım, Coriolis, sönüm)
    tekil karşılığıyla ayrıca karşılaştırılır.
    """
    from uwsim.core.frames import cross3, quat_derivative, rotation_matrix
    from uwsim.physics.damping import damping_force
    from uwsim.physics.rigid_body import coriolis_force

    _, _, vehicle, _ = setup
    x = random_states[:50]
    q, nu = x[:, 3:7], x[:, 7:13]

    r_batch = rotation_batch(q)
    for i in range(len(x)):
        assert np.allclose(r_batch[i], rotation_matrix(q[i]), rtol=0.0, atol=1e-15)

    q_dot = quat_derivative_batch(q, nu[:, 3:6])
    for i in range(len(x)):
        assert np.allclose(q_dot[i], quat_derivative(q[i], nu[i, 3:6]), rtol=0.0, atol=1e-15)

    a, b = nu[:, 0:3], nu[:, 3:6]
    crossed = cross_batch(a, b)
    for i in range(len(x)):
        assert np.allclose(crossed[i], cross3(a[i], b[i]), rtol=0.0, atol=1e-15)

    for matrix in (vehicle.m_rb, vehicle.m_a):
        batched = coriolis_force_batch(matrix, nu)
        for i in range(len(x)):
            assert np.allclose(batched[i], coriolis_force(matrix, nu[i]), rtol=1e-14, atol=1e-12)

    damped = damping_force_batch(vehicle.d_lin, vehicle.d_quad, nu)
    for i in range(len(x)):
        assert np.allclose(
            damped[i], damping_force(vehicle.d_lin, vehicle.d_quad, nu[i]), rtol=0.0, atol=1e-15
        )


def test_t42_batch_run_matches_a_sequential_run(setup):
    """Toplu RK4 koşusu, tekil koşucunun yörüngesiyle örtüşür.

    Türevin eşleşmesi yetmez: adım fonksiyonunun ve kuaterniyon
    normalizasyonunun da aynı olması gerekir. 20 saniyelik serbest
    sönüm koşusu, 4000 adım.
    """
    env_path, env, vehicle, bank = setup
    batch = BatchSimulator(vehicle, env, thrusters=bank)
    reference = Simulator(vehicle, env, thrusters=bank, voltage=16.0, command=1500.0)

    n = 4
    rng = np.random.default_rng(5)
    x0 = np.zeros((n, STATE_SIZE + bank.n))
    x0[:, 2] = np.array([3.0, 6.0, 9.0, 12.0])
    x0[:, 3] = 1.0
    x0[:, 7:13] = rng.uniform(-0.3, 0.3, (n, 6))

    _, trajectory = run_batch(batch, x0, duration=20.0, dt=0.005, log_interval=1.0)

    for i in range(n):
        state0 = State.from_vector(x0[i])
        single = reference.run(duration=20.0, dt=0.005, state0=state0, log_interval=1.0)
        assert np.allclose(
            trajectory[:, i, :STATE_SIZE], single.states[:, :STATE_SIZE], rtol=1e-9, atol=1e-10
        ), f"durum {i} yörüngesi ayrıştı"


def test_t42_batch_is_substantially_faster(setup, random_states):
    """**Ölçülmüş kazanç**: N = 300 türevde 115 kat.

    Bu sayı M11'in yapılabilirliğini belirliyor: 200 örneklik bir
    parametre kampanyası tek çekirdekte 12 saatten dakikalara düşer.

    Eşik 20 kat kondu, 115'e değil: ölçüm makineye bağlı ve test
    makineden bağımsız olmak zorunda. 20 katın altına düşmek ise
    vektörizasyonun bozulduğu anlamına gelir.
    """
    _, env, vehicle, bank = setup
    batch = BatchSimulator(vehicle, env, thrusters=bank)
    reference = Simulator(vehicle, env, thrusters=bank, voltage=16.0)

    repeats = 20
    start = time.perf_counter()
    for _ in range(repeats):
        batch.derivative(0.0, random_states)
    batch_time = time.perf_counter() - start

    start = time.perf_counter()
    for _ in range(repeats):
        for row in random_states:
            reference.derivative(0.0, row)
    single_time = time.perf_counter() - start

    speedup = single_time / batch_time
    assert speedup > 20.0, f"hızlanma yalnızca {speedup:.1f} kat"


def test_t42_an_unknown_force_source_is_refused(setup):
    """**Sessiz atlama yok**: tanınmayan kuvvet kaynağı reddedilir.

    `tests/test_extensibility.py` özel bir `τ_ext` kaynağının `uwsim`
    içinde tek satır değiştirmeden takılabildiğini kanıtlıyor. Toplu yol
    o kaynağı hesaplayamaz; sessizce düşürmek kampanya sonuçlarını
    kimsenin farketmeyeceği biçimde yanlış yapardı. O yüzden durur.
    """
    from dataclasses import dataclass

    _, env, vehicle, bank = setup

    @dataclass(frozen=True)
    class Cable:
        name: str = "cable"

        def wrench(self, t, state, vehicle, env):
            return np.array([0.0, 0.0, -50.0, 0.0, 0.0, 0.0])

    with pytest.raises(UnsupportedSourceError, match="tanımıyor"):
        BatchSimulator(vehicle, env, thrusters=bank, sources=(*default_sources(), Cable()))

    # Yerleşik kaynaklar kabul edilir.
    BatchSimulator(vehicle, env, thrusters=bank, sources=default_sources())


def test_t42_batch_refuses_a_wrong_shaped_state(setup):
    """Yanlış sütun sayısı hata verir, sessizce kırpılmaz."""
    _, env, vehicle, bank = setup
    batch = BatchSimulator(vehicle, env, thrusters=bank)
    with pytest.raises(ValueError, match="sütun"):
        batch.derivative(0.0, np.zeros((5, STATE_SIZE)))


def test_t42_batch_keeps_the_quaternion_normalized(setup):
    """RK4 adımı kuaterniyonu normalize eder; 2000 adım sonra sapma yok."""
    _, env, vehicle, bank = setup
    batch = BatchSimulator(vehicle, env, thrusters=bank)
    x = np.zeros((3, STATE_SIZE + bank.n))
    x[:, 2] = 5.0
    x[:, 3] = 1.0
    x[:, 10:13] = 0.5  # dönüyor
    for step in range(2000):
        x = rk4_batch(batch, step * 0.005, x, 0.005)
    norms = np.linalg.norm(x[:, 3:7], axis=1)
    assert np.allclose(norms, 1.0, rtol=0.0, atol=1e-12), f"normlar {norms}"


# --- T43: paralel = sıralı -----------------------------------------------


def _specs(env_path: str, n: int = 6, duration: float = 4.0) -> list[RunSpec]:
    return [
        RunSpec(
            vehicle=VEHICLE,
            env=env_path,
            seed=seed,
            duration=duration,
            dt=0.005,
            command=tuple([1500.0 + 40.0 * seed] * 8),
            voltage=16.0,
            state0=tuple(
                State(
                    p_n=np.array([0.0, 0.0, 2.0 + seed]),
                    q=np.array([1.0, 0.0, 0.0, 0.0]),
                    nu=np.zeros(6),
                )
                .with_thrusters(8)
                .to_vector()
            ),
            log_interval=0.5,
            label=f"tohum_{seed}",
        )
        for seed in range(1, n + 1)
    ]


def test_t43_parallel_equals_sequential_bitwise(setup):
    """Süreç havuzu ile sıralı koşu **bit düzeyinde** aynı.

    `allclose` değil `array_equal`: determinizm kuralı (SIM_SPEC 2.3)
    yaklaşık eşitlik değil, birebir eşitlik ister. Bu sağlanabiliyor
    çünkü işçilere durum nesnesi değil **tarif** gönderilir; her işçi
    konfigürasyonu kendisi yükler ve hiçbir şey paylaşmaz.
    """
    env_path, *_ = setup
    specs = _specs(env_path)
    sequential = run_many(specs, workers=1)
    parallel = run_many(specs, workers=3)

    assert len(sequential) == len(parallel) == len(specs)
    for a, b in zip(sequential, parallel, strict=True):
        assert results_identical(a, b), f"tohum {a['seed']} ayrıştı"
        assert np.array_equal(a["x"], b["x"])


def test_t43_results_keep_the_input_order(setup):
    """Sonuçlar **girdi sırasıyla** döner, tamamlanma sırasıyla değil.

    Havuz tamamlanma sırasıyla döndürse, aynı küme farklı sırada gelir
    ve "bit düzeyinde aynı" iddiası anlamını yitirirdi.
    """
    env_path, *_ = setup
    specs = _specs(env_path, n=6)
    for workers in (1, 2, 4):
        got = run_many(specs, workers=workers)
        assert [run["seed"] for run in got] == [spec.seed for spec in specs]
        assert [run["label"] for run in got] == [spec.label for spec in specs]


def test_t43_worker_count_does_not_change_the_result(setup):
    """İşçi sayısı sonucu değiştirmez: 1, 2 ve 4 işçi birebir aynı."""
    env_path, *_ = setup
    specs = _specs(env_path, n=4, duration=3.0)
    baseline = run_many(specs, workers=1)
    for workers in (2, 4):
        got = run_many(specs, workers=workers)
        for a, b in zip(baseline, got, strict=True):
            assert results_identical(a, b), f"{workers} işçide tohum {a['seed']} ayrıştı"


def test_t43_results_identical_detects_a_difference(setup):
    """**Testin boş olmadığının kanıtı**: tek bitlik fark yakalanır."""
    env_path, *_ = setup
    a = run_one(_specs(env_path, n=1, duration=2.0)[0])
    b = {key: (value.copy() if hasattr(value, "copy") else value) for key, value in a.items()}
    assert results_identical(a, b)
    b["x"][-1, 2] = np.nextafter(b["x"][-1, 2], math.inf)
    assert not results_identical(a, b), "tek bitlik fark görülmedi"


def test_t43_overrides_are_applied_and_unknown_keys_refused(setup):
    """Parametre üzerine yazmaları uygulanır; tanınmayan anahtar hata verir.

    Sessizce yok saymak, kampanyanın aslında hiçbir şeyi değiştirmediğini
    saklardı: bütün koşular aynı çıkar ve duyarlılık sıfır görünür.
    """
    _, _, vehicle, _ = setup
    changed = _apply_overrides(vehicle, {"mass": 25.0})
    assert changed.mass == 25.0
    assert vehicle.mass != 25.0, "özgün araç değişti"

    indexed = _apply_overrides(vehicle, {"d_lin[2]": 123.0})
    assert indexed.d_lin[2] == 123.0
    assert indexed.d_lin[0] == vehicle.d_lin[0]

    with pytest.raises(KeyError, match="böyle bir alan yok"):
        _apply_overrides(vehicle, {"bu_alan_yok": 1.0})


def test_t43_overrides_change_the_outcome(setup):
    """Üzerine yazma gerçekten sonucu değiştirir (kampanyanın ön koşulu)."""
    env_path, *_ = setup
    base = _specs(env_path, n=1, duration=4.0)[0]
    heavy = RunSpec(**{**base.__dict__, "overrides": (("mass", 30.0),)})
    assert not np.array_equal(run_one(base)["x"], run_one(heavy)["x"])


def test_campaign_result_collects_final_states(setup):
    env_path, *_ = setup
    specs = _specs(env_path, n=3, duration=2.0)
    campaign = CampaignResult(runs=run_many(specs, workers=1), workers=1)
    assert campaign.seeds() == (1, 2, 3)
    assert campaign.final_states().shape == (3, STATE_SIZE + 8)


# --- gerçek zamanlı kip ve köprü -----------------------------------------


def test_real_time_clock_paces_the_run():
    """Duvar saatine senkron kip gerçekten bekler."""
    clock = RealTimeClock(speed=1.0)
    clock.start(0.0)
    start = time.perf_counter()
    for step in range(1, 11):
        clock.wait_until(step * 0.02)
    elapsed = time.perf_counter() - start
    assert 0.15 < elapsed < 0.45, f"0.2 s yerine {elapsed:.3f} s"
    assert clock.samples == 10


def test_real_time_clock_reports_overruns_instead_of_hiding_them():
    """Geri kalma **gizlenmez**: aşım sayılır ve raporlanır.

    Gerçek zamanlı olduğunu söyleyip sessizce yavaş koşan bir simülatör,
    zamanlamaya dayanan her sonucu bozar.
    """
    clock = RealTimeClock(speed=1.0, tolerance=0.001)
    clock.start(0.0)
    time.sleep(0.05)  # simülasyon geri kaldı
    lag = clock.wait_until(0.001)
    assert lag > 0.04, f"gecikme {lag:.4f} s"
    assert clock.overruns == 1
    assert not clock.feasible
    assert "aşım 1" in clock.report()


def test_real_time_clock_free_run_does_not_wait():
    """`speed=inf` serbest koşu: hiç beklemez."""
    clock = RealTimeClock(speed=float("inf"))
    clock.start(0.0)
    start = time.perf_counter()
    for step in range(100):
        clock.wait_until(step * 1.0)
    assert time.perf_counter() - start < 0.05
    assert clock.total_sleep == 0.0
    assert "kullanılmadı" in clock.report()


def test_bridge_mapping_is_explicit_and_refuses_unknown_channels():
    """Köprü eşlemesi açık; bilinmeyen kanal **hata verir**.

    Sessizce bir ad uydurmak, köprünün bir şey yayınladığı ama kimsenin
    dinlemediği bir duruma yol açar.
    """
    topic, msg_type = ros2_topic("depth")
    assert topic.startswith("/uwsim/")
    assert "/" in msg_type
    message, fields = mavlink_message("imu.gyro")
    assert message == "HIL_SENSOR"
    assert "xgyro" in fields

    with pytest.raises(BridgeMappingError, match="eşlemesinde yok"):
        ros2_topic("boyle_bir_kanal_yok")
    with pytest.raises(BridgeMappingError, match="eşlemesinde yok"):
        mavlink_message("boyle_bir_kanal_yok")


def test_bridge_manifest_tags_every_row_as_simulated():
    """Her satır `source: "sim"` taşır (şartname madde 7.3.1, 7.3.2.3).

    Asıl savunma `uwsim`i yarışma yazılımına hiç sokmamaktır; bu etiket
    yanlışlıkla karışmayı **görünür** yapar.
    """
    rows = manifest(["depth", "imu.gyro", "cmd.pwm", "mission.phase"])
    assert len(rows) == 4
    for row in rows:
        assert row["source"] == SOURCE_TAG == "sim"
    assert all("ros2_topic" in row for row in rows)
    gyro = next(row for row in rows if row["channel"] == "imu.gyro")
    assert gyro["mavlink_message"] == "HIL_SENSOR"


def test_bridge_imports_no_ros_or_mavlink():
    """Çekirdek ROS'a bağımlı **kalmaz** (SIM_SPEC 0.8).

    Köprü dosyası yalnızca ad eşlemesi ve zamanlama içerir; ROS ya da
    MAVLink paketleri kurulu olmasa da çalışır.
    """
    import pathlib

    source = pathlib.Path("uwsim/io/bridge.py").read_text(encoding="utf-8")
    for banned in ("import rclpy", "from rclpy", "import pymavlink", "from pymavlink"):
        assert banned not in source, f"köprü {banned!r} içeriyor"
    assert len(ROS2_TOPICS) >= 10
    assert len(MAVLINK_MESSAGES) >= 6
