"""T44 / T45 / T46 — Dalga modeli (M12'nin kalan parçası).

HANDOVER §6 madde 6 dalgayı "ölçülen en önemli eksik" diye işaretledi ve
gerekçesini sayıyla verdi. Bu dosya o sayıları **testle sabitler**:

* **T44 — alan.** Airy kinematiği kapalı çözüme karşı doğrulanır:
  dağılım bağıntısı, derin/sığ su limitleri, süreklilik (div v = 0),
  ivmenin hızın türevi olduğu, basınç yüksekliğinin yüzeyde η'ya
  gitmesi ve HANDOVER §6'daki tablonun **birebir** üretilmesi.
  O tablo bu kod yazılmadan önce elle hesaplanmıştı; dolayısıyla
  bağımsız bir çapraz doğrulamadır (M5'in kalıbı).
* **T45 — kuvvet.** Üç parça (bağıl batma, Froude-Krylov + ek kütle,
  sürükleme artışı) ayrı ayrı analitik karşılıklarına karşı ölçülür;
  dalgasız ortamda kuvvetin **birebir yok** olduğu ve toplu yolun
  dalgayı sessizce atlamadığı gösterilir.
* **T46 — sensörler.** Derinlik okumasının salınımı ve GPS fix
  kesintisi: puanın 70'ini belirleyen iki mekanizma.

Geriye uyum her üç bölümde de ayrıca sınanır: `waves` bloğu olmayan bir
ortamda hiçbir yol değişmez.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from tests.conftest import write_box_table, write_env, write_vehicle
from uwsim.core.simulator import Simulator, default_sources
from uwsim.core.state import State
from uwsim.environment.environment import build_env
from uwsim.environment.waves import (
    AiryWaves,
    WaveForce,
    fluid_velocity_n,
    jonswap_density,
    jonswap_waves,
    surface_depth,
    wave_elevation,
    wave_force_from_env,
    wave_from_env,
    wave_number,
    wave_pressure_head,
)
from uwsim.io.logger import build_metadata, read_csv, write_run
from uwsim.params.loader import load_env, load_env_spec, load_vehicle
from uwsim.params.sampling import sample_env
from uwsim.physics.batch import BatchSimulator, UnsupportedSourceError
from uwsim.sensors.depth import P_ATM, DepthSensor
from uwsim.sensors.dvl import Dvl
from uwsim.sensors.gnss import Gnss
from uwsim.verify.energy import power_by_source

G = 9.81
DEPTH = 20.0

#: HANDOVER §6 madde 6: (H, T) -> yörüngesel hız genliği z = 0.15 / 4 / 5 m
#: ve derinlik okuması salınımı (yarım genlik, z = 0.15 m). 20 m su.
HANDOVER_TABLE = (
    (0.3, 3.0, (0.294, 0.053, 0.034), 0.14),
    (0.5, 4.0, (0.378, 0.144, 0.112), 0.24),
    (0.5, 6.0, (0.263, 0.172, 0.154), 0.25),
)

REGULAR_YAML = """\
waves:
  spectrum: regular
  height: {{value: {height}, unit: m, source: "test"}}
  period: {{value: {period}, unit: s, source: "test"}}
  direction: {{value: {direction}, unit: deg, source: "test"}}
"""


def regular_env(tmp_path, *, height=0.5, period=4.0, direction=0.0, rho=1000.0, name="wave_env"):
    """Düzenli dalgalı test ortamı (kapalı çözümü olan hâl)."""
    return load_env(
        write_env(
            tmp_path,
            name=name,
            rho=rho,
            extra=REGULAR_YAML.format(height=height, period=period, direction=direction),
        )
    )


# =============================================================================
# T44 — dalga alanı
# =============================================================================


@pytest.mark.parametrize("period", [1.0, 2.5, 4.0, 6.0, 12.0])
@pytest.mark.parametrize("depth", [2.0, 20.0, 1000.0])
def test_t44_dispersion_relation_is_satisfied(period, depth):
    """Çözülen k, `w² = g·k·tanh(k·d)`yi sağlamalı."""
    omega = 2.0 * math.pi / period
    k = wave_number(omega, depth, G)
    kd = k * depth
    tanh = 1.0 if kd > 30.0 else math.tanh(kd)
    assert k > 0.0
    assert G * k * tanh == pytest.approx(omega * omega, rel=1e-12)


def test_t44_deep_and_shallow_limits_match_closed_forms():
    """Derin suda `k = w²/g`, sığ suda `k = w/sqrt(g·d)`."""
    omega = 2.0 * math.pi / 3.0
    assert wave_number(omega, 10_000.0, G) == pytest.approx(omega**2 / G, rel=1e-9)
    assert wave_number(omega, float("inf"), G) == omega**2 / G

    # Sığ su: k·d << 1 olacak kadar uzun periyot.
    omega_long = 2.0 * math.pi / 120.0
    d = 20.0
    k = wave_number(omega_long, d, G)
    assert k == pytest.approx(omega_long / math.sqrt(G * d), rel=1e-3)


def test_t44_reproduces_the_handover_table():
    """HANDOVER §6 madde 6'daki tablo birebir çıkmalı.

    Tablo bu modül yazılmadan önce elle hesaplanmıştı: eşleşme, modelin
    bağımsız bir hesapla çapraz doğrulanmasıdır. Tablo iki ondalığa
    yuvarlanmış olduğu için tolerans 0.001 m/s.
    """
    for height, period, speeds, head in HANDOVER_TABLE:
        wf = AiryWaves.regular(height=height, period=period, water_depth=DEPTH, g=G)
        for z, expected in zip((0.15, 4.0, 5.0), speeds, strict=True):
            # theta = 0 anı: yatay hız genliğinde.
            got = wf.state(0.0, [0.0, 0.0, z]).velocity_n[0]
            assert got == pytest.approx(expected, abs=1e-3)
        assert wf.state(0.0, [0.0, 0.0, 0.15]).head == pytest.approx(head, abs=5e-3)


def test_t44_pressure_head_tends_to_elevation_at_the_surface():
    """z -> 0'da dinamik basınç yüksekliği η'ya gider (hidrostatik limit)."""
    wf = AiryWaves.regular(height=0.4, period=5.0, water_depth=DEPTH, g=G)
    for t in np.linspace(0.0, 5.0, 11):
        st = wf.state(float(t), [0.0, 0.0, 0.0])
        assert st.head == pytest.approx(st.elevation, rel=1e-12)


def test_t44_velocity_field_is_divergence_free():
    """Süreklilik: `du/dx + dw/dz = 0` (doğrusal, sıkışmaz, dönümsüz)."""
    wf = AiryWaves.regular(height=0.6, period=4.5, water_depth=DEPTH, g=G)
    h = 1e-4
    for t, x, z in ((0.0, 0.0, 1.0), (1.3, 5.0, 3.0), (2.7, -2.0, 8.0)):
        du_dx = (
            wf.state(t, [x + h, 0.0, z]).velocity_n[0] - wf.state(t, [x - h, 0.0, z]).velocity_n[0]
        ) / (2 * h)
        # NED'de w aşağı pozitif; süreklilik yukarı pozitif w ile yazılır.
        dw_dz_up = -(
            wf.state(t, [x, 0.0, z - h]).velocity_n[2] - wf.state(t, [x, 0.0, z + h]).velocity_n[2]
        ) / (2 * h)
        assert du_dx + dw_dz_up == pytest.approx(0.0, abs=1e-6)


def test_t44_acceleration_is_the_time_derivative_of_velocity():
    """`a = dv/dt` (doğrusal teoride yerel türev = maddi türev)."""
    wf = jonswap_waves(hs=0.5, tp=4.0, water_depth=DEPTH, g=G, n_components=8, seed=3)
    h = 1e-5
    for t in (0.0, 1.7, 13.2):
        for z in (0.2, 3.0):
            p = [1.0, 2.0, z]
            num = (np.asarray(wf.state(t + h, p).velocity_n) - wf.state(t - h, p).velocity_n) / (
                2 * h
            )
            np.testing.assert_allclose(wf.state(t, p).accel_n, num, rtol=1e-6, atol=1e-8)


def test_t44_particle_orbits_are_closed_ellipses():
    """Yörüngeler kapalı olmalı: bir periyot sonunda yer değiştirme ~0.

    İkinci mertebe (Stokes) sürüklenme modellenmiyor; bu test o kapsam
    kararını sabitler. Doğrusal teoride yörünge kapalıdır.
    """
    wf = AiryWaves.regular(height=0.5, period=4.0, water_depth=DEPTH, g=G)
    t = np.linspace(0.0, 4.0, 4001)
    v = np.array([wf.state(float(ti), [0.0, 0.0, 2.0]).velocity_n for ti in t])
    drift = np.trapezoid(v, t, axis=0)
    assert np.linalg.norm(drift) < 1e-6


def test_t44_jonswap_discretisation_preserves_hs_and_is_deterministic():
    """Hs birebir korunur, tohum aynıysa alan aynıdır, farklıysa değildir."""
    a = jonswap_waves(hs=0.5, tp=4.0, water_depth=DEPTH, g=G, n_components=24, seed=7)
    b = jonswap_waves(hs=0.5, tp=4.0, water_depth=DEPTH, g=G, n_components=24, seed=7)
    c = jonswap_waves(hs=0.5, tp=4.0, water_depth=DEPTH, g=G, n_components=24, seed=8)

    assert a.hs == pytest.approx(0.5, rel=1e-12)
    np.testing.assert_array_equal(a.amplitude, b.amplitude)
    np.testing.assert_array_equal(a.phase, b.phase)
    assert not np.allclose(a.phase, c.phase)

    # Yüzey zaman serisinin değişintisi m0 = (Hs/4)²'yi vermeli.
    t = np.arange(0.0, 1200.0, 0.1)
    eta = np.array([a.elevation(float(ti), [0.0, 0.0, 0.0]) for ti in t])
    assert 4.0 * float(np.std(eta)) == pytest.approx(0.5, rel=0.05)


def test_t44_pierson_moskowitz_is_jonswap_with_gamma_one():
    """İki spektrum ayrı uygulama değil; PM, gamma = 1 özel hâlidir."""
    w = np.linspace(0.5, 4.0, 40)
    pm = jonswap_density(w, hs=1.0, tp=5.0, gamma=1.0)
    assert np.all(pm > 0.0)
    peaked = jonswap_density(w, hs=1.0, tp=5.0, gamma=3.3)
    # Tepe keskinleşir: wp çevresinde JONSWAP daha yüksek.
    wp = 2.0 * math.pi / 5.0
    i = int(np.argmin(np.abs(w - wp)))
    assert peaked[i] > pm[i]
    env_pm = jonswap_waves(hs=1.0, tp=5.0, gamma=1.0, seed=1)
    assert env_pm.describe()["kind"] == "pierson_moskowitz"


def test_t44_depth_factors_are_frozen_above_the_mean_surface():
    """z < 0'da çarpanlar z = 0'da dondurulur (uydurma uzatma yok)."""
    wf = AiryWaves.regular(height=0.5, period=4.0, water_depth=DEPTH, g=G)
    at_zero = wf.state(0.0, [0.0, 0.0, 0.0])
    above = wf.state(0.0, [0.0, 0.0, -0.3])
    assert above.head == pytest.approx(at_zero.head, rel=1e-12)
    np.testing.assert_allclose(above.velocity_n, at_zero.velocity_n, rtol=1e-12)


def test_t44_vertical_velocity_vanishes_at_the_seabed():
    """Dipte dikey hız sıfır (geçirimsiz sınır koşulu)."""
    wf = AiryWaves.regular(height=0.5, period=6.0, water_depth=DEPTH, g=G)
    for t in (0.0, 1.0, 2.5):
        st = wf.state(t, [0.0, 0.0, DEPTH])
        assert st.velocity_n[2] == pytest.approx(0.0, abs=1e-15)
        assert abs(st.velocity_n[0]) > 0.0 or abs(math.cos(0.0)) == 0.0


def test_t44_direction_rotates_the_field_in_the_horizontal_plane():
    """Yön açısı yatay hızı NED'de döndürür, büyüklüğünü değiştirmez."""
    north = AiryWaves.regular(height=0.5, period=4.0, water_depth=DEPTH, g=G, direction=0.0)
    east = AiryWaves.regular(
        height=0.5, period=4.0, water_depth=DEPTH, g=G, direction=math.pi / 2.0
    )
    a = north.state(0.0, [0.0, 0.0, 1.0]).velocity_n
    b = east.state(0.0, [0.0, 0.0, 1.0]).velocity_n
    assert a[0] == pytest.approx(b[1], rel=1e-12)
    assert abs(a[1]) < 1e-15 and abs(b[0]) < 1e-15


def test_t44_rejects_nonsense():
    with pytest.raises(ValueError):
        wave_number(-1.0, 10.0, G)
    with pytest.raises(ValueError):
        AiryWaves(amplitude=[0.1], period=[-1.0])
    with pytest.raises(ValueError):
        AiryWaves(amplitude=[0.1, 0.2], period=[1.0])
    with pytest.raises(ValueError):
        jonswap_waves(hs=0.5, tp=4.0, n_components=0)
    with pytest.raises(ValueError):
        jonswap_density(np.array([1.0]), hs=-1.0, tp=4.0)


# =============================================================================
# T45 — dalga kuvveti
# =============================================================================


@pytest.fixture
def submerged(tmp_path):
    """Tam batık araç (tablosuz): atalet ve sürükleme parçaları için."""
    env = regular_env(tmp_path)
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    return vehicle, env


@pytest.fixture
def floater(tmp_path):
    """Yüzen kutu + batmış hacim tablosu: bağıl batma parçası için."""
    box = (0.6, 0.4, 0.2)  # su hattı alanı 0.24 m², V = 0.048 m³
    table = write_box_table(tmp_path, *box)
    # Dalga yüksekliği kutunun yarım yüksekliğinden (0.1 m) küçük
    # seçiliyor: aksi hâlde tablo doyar ve "su hattı alanı x η" kapalı
    # formu geçerliliğini yitirir -- karşılaştırmak istediğimiz tam o form.
    env = regular_env(tmp_path, height=0.1, period=5.0)
    vehicle = load_vehicle(
        write_vehicle(
            tmp_path,
            mass=23.0,
            volume=box[0] * box[1] * box[2],
            submerged_table=f'"{table.as_posix()}"',
        ),
        env,
    )
    return vehicle, env, box


def test_t45_no_wave_means_no_wave_source_and_no_change(tmp_path):
    """`waves` bloğu yoksa kuvvet kaynağı **hiç** eklenmez."""
    env = load_env(write_env(tmp_path))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    sim = Simulator(vehicle, env)
    assert "wave" not in [s.name for s in sim.sources]
    assert wave_from_env(env) is None
    assert wave_force_from_env(env) is None
    assert wave_elevation(env, 3.0, [1.0, 2.0, 3.0]) == 0.0
    assert wave_pressure_head(env, 3.0, [1.0, 2.0, 3.0]) == 0.0
    assert surface_depth(env, 3.0, [1.0, 2.0, 3.0]) == 0.0
    # Akıntı yolu dokunulmamış: aynı dizi nesnesi dönmeli.
    assert fluid_velocity_n(env, 0.0, [0.0, 0.0, 1.0]) is env.current_n


def test_t45_wave_source_is_added_from_the_environment(submerged):
    """Ortam dosyasında dalga varsa kuvvet kendiliğinden devrede (karar 219)."""
    vehicle, env = submerged
    sim = Simulator(vehicle, env)
    assert [s.name for s in sim.sources][-1] == "wave"
    # Elle verilen kaynak listesine dokunulmaz (tau_ext sözleşmesi).
    assert Simulator(vehicle, env, sources=()).sources == ()
    assert "wave" not in [
        s.name for s in Simulator(vehicle, env, sources=default_sources()).sources
    ]


def test_t45_inertia_term_matches_froude_krylov_plus_added_mass(submerged):
    """`(rho·V + M_A)·a_w` kapalı formuna karşı."""
    vehicle, env = submerged
    force = WaveForce(wave_from_env(env), buoyancy=False, drag=False)
    state = State.rest(depth=3.0)
    t = 1.234
    ws = wave_from_env(env).state(t, state.p_n)
    expected = (env.rho * vehicle.volume) * ws.accel_n + (
        np.asarray(vehicle.m_a)[0:3, 0:3] @ ws.accel_n
    )
    got = force.wrench(t, state, vehicle, env)
    np.testing.assert_allclose(got[0:3], expected, rtol=1e-12, atol=1e-12)


def test_t45_drag_increment_cancels_damping_when_the_vehicle_drifts_with_the_wave(submerged):
    """Araç suyla birlikte sürüklenirse toplam sönüm **tam** sıfır olmalı.

    Bu, sürükleme artışının doğru tanımlandığının en keskin testi: dalga
    kuvveti `Damping`i yok etmek zorunda, yoksa suyla birlikte giden bir
    araç yine sürükleme görürdü.
    """
    vehicle, env = submerged
    t = 0.7
    wf = wave_from_env(env)
    state = State.rest(depth=2.0)
    v_w = wf.state(t, state.p_n).velocity_n
    moving = State(p_n=state.p_n, q=state.q, nu=np.concatenate([v_w, np.zeros(3)]))

    sim = Simulator(vehicle, env)
    wrenches = sim.wrenches(t, moving)
    total_drag = wrenches["damping"] + WaveForce(wf, buoyancy=False, inertia=False).wrench(
        t, moving, vehicle, env
    )
    np.testing.assert_allclose(total_drag, np.zeros(6), rtol=0.0, atol=1e-14)


def test_t45_relative_submergence_matches_the_waterplane_formula(floater):
    """Bağıl batma kuvveti küçük η için `rho·g·A_su·η` olmalı."""
    vehicle, env, box = floater
    area = box[0] * box[1]
    force = WaveForce(wave_from_env(env), inertia=False, drag=False)
    state = State.rest(depth=0.0)  # kutunun yarısı suda (su hattı orta kesit)
    for t in np.linspace(0.0, 5.0, 21):
        eta = wave_elevation(env, float(t), state.p_n)
        expected = -env.rho * env.g * area * eta  # NED'de kaldırma yukarı = negatif z
        got = force.wrench(float(t), state, vehicle, env)[2]
        assert got == pytest.approx(expected, rel=2e-3, abs=1e-9)


def test_t45_fully_submerged_vehicle_feels_no_relative_submergence_force(floater):
    """Tablo doyduğunda bağıl batma terimi **birebik** sıfır."""
    vehicle, env, _ = floater
    force = WaveForce(wave_from_env(env), inertia=False, drag=False)
    for t in (0.0, 1.0, 2.0, 3.0):
        got = force.wrench(t, State.rest(depth=5.0), vehicle, env)
        np.testing.assert_array_equal(got, np.zeros(6))


def test_t45_a_vehicle_out_of_the_water_feels_no_wave_force(floater):
    """Yüzeyin üstündeki araca dalga kuvveti uygulanmaz (ıslak oran 0)."""
    vehicle, env, _ = floater
    force = wave_force_from_env(env)
    # Kutu 0.2 m yüksek; referans noktası −0.5 m'de iken tamamen havada.
    state = State.rest(depth=-0.5)
    for t in (0.0, 1.1, 2.2):
        np.testing.assert_array_equal(force.wrench(t, state, vehicle, env), np.zeros(6))


def test_t45_first_order_force_has_zero_mean_over_a_period(submerged):
    """Doğrusal dalga net kuvvet üretmez: bir periyot ortalaması ~0.

    Araç durgunsa sürükleme |v|v simetrik olduğu için o da sıfır
    ortalamalıdır. Sıfırdan sapma ikinci mertebe bir etki olurdu ve bu
    model onu iddia etmiyor.
    """
    vehicle, env = submerged
    force = wave_force_from_env(env)
    state = State.rest(depth=2.0)
    period = 4.0
    t = np.linspace(0.0, period, 801)
    tau = np.array([force.wrench(float(ti), state, vehicle, env) for ti in t])
    mean = np.trapezoid(tau, t, axis=0) / period
    peak = np.abs(tau).max(axis=0)
    assert np.all(np.abs(mean) < 1e-3 * np.maximum(peak, 1e-9))


def test_t45_wave_force_moves_the_vehicle(submerged):
    """Kuvvet yörüngeyi değiştirmeli, yoksa model dekoratiftir."""
    vehicle, env = submerged
    plain = Simulator(vehicle, env, sources=default_sources()).run(
        20.0, 2e-3, State.rest(depth=2.0), log_interval=1.0
    )
    waved = Simulator(vehicle, env).run(20.0, 2e-3, State.rest(depth=2.0), log_interval=1.0)
    assert np.linalg.norm(waved.p_n[-1] - plain.p_n[-1]) > 0.05


def test_t45_wave_appears_in_the_breakdown_csv_metadata_and_power(tmp_path, submerged):
    """Kuvvet dökümü, CSV, meta veri ve güç denetimi -- dördü birden."""
    vehicle, env = submerged
    result = Simulator(vehicle, env).run(5.0, 2e-3, State.rest(depth=2.0), log_interval=0.1)
    total = sum(result.forces.values())
    np.testing.assert_allclose(total, result.total, rtol=1e-12, atol=1e-12)
    assert "wave" in result.forces

    csv_path, _ = write_run(tmp_path / "wave.csv", result, vehicle, env)
    header, data = read_csv(csv_path)
    for i, axis in enumerate("XYZKMN"):
        np.testing.assert_array_equal(
            data[:, header.index(f"tau_wave_{axis}")], result.forces["wave"][:, i]
        )

    meta = build_metadata(result, vehicle, env)
    assert meta["environment"]["waves"]["kind"] == "regular"
    assert meta["environment"]["waves"]["height"] == pytest.approx(0.5)

    power = power_by_source(result)
    assert "wave" in power
    others = sum(v for k, v in power.items() if k != "TOTAL")
    np.testing.assert_allclose(others, power["TOTAL"], rtol=1e-12, atol=1e-12)


def test_t45_metadata_omits_waves_when_there_is_no_wave(tmp_path):
    """Dalgasız koşunun meta verisi birebir eskisi gibi kalmalı."""
    env = load_env(write_env(tmp_path))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    result = Simulator(vehicle, env).run(1.0, 2e-3, State.rest(depth=2.0), log_interval=0.5)
    assert "waves" not in build_metadata(result, vehicle, env)["environment"]


def test_t45_batch_path_refuses_to_silently_skip_the_wave(tmp_path, submerged):
    """Toplu yol dalgayı tanımıyor ve **durur** (sessiz atlama yok)."""
    vehicle, env = submerged
    with pytest.raises(UnsupportedSourceError, match="WaveForce"):
        BatchSimulator(vehicle, env)

    # Dalgasız ortamda toplu yol çalışmaya devam eder (geriye uyum).
    plain_env = load_env(write_env(tmp_path, name="plain_batch"))
    plain_vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), plain_env)
    batch = BatchSimulator(plain_vehicle, plain_env)
    assert "wave" not in batch._names


# =============================================================================
# T46 — sensörler
# =============================================================================


def test_t46_depth_reading_oscillates_by_the_dynamic_pressure(tmp_path):
    """Derinlik okuması `η_din` kadar sallanmalı; genlik HANDOVER tablosu."""
    rng = np.random.default_rng(0)
    for height, period, _, head in HANDOVER_TABLE:
        env = regular_env(tmp_path, height=height, period=period, name=f"w{period}")
        vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
        sensor = DepthSensor(rate_hz=20.0)
        truth = State.rest(depth=0.15)
        readings = [
            sensor.sample(float(t), truth, vehicle, env, rng)[0].value[0]
            for t in np.arange(0.0, 2.0 * period, period / 200.0)
        ]
        swing = 0.5 * (max(readings) - min(readings))
        assert swing == pytest.approx(head, abs=6e-3)
        assert np.mean(readings) == pytest.approx(0.15, abs=2e-3)


def test_t46_depth_swing_is_a_large_fraction_of_the_surfacing_threshold(tmp_path):
    """Puanın 70'ini belirleyen sayı: salınım / 0.35 m eşiği.

    HANDOVER §6 madde 6 bunu "eşiğin %40-70'i" diye ölçtü. Test o aralığı
    sabitler; model değişip salınım küçülürse yüzeye çıkış kararı
    sahte bir güvenle kolaylaşır ve bunu kimse farketmez.
    """
    threshold = 0.35
    env = regular_env(tmp_path, height=0.5, period=4.0, name="swing")
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    sensor = DepthSensor(rate_hz=20.0)
    rng = np.random.default_rng(0)
    readings = [
        sensor.sample(float(t), State.rest(depth=0.15), vehicle, env, rng)[0].value[0]
        for t in np.arange(0.0, 8.0, 0.02)
    ]
    swing = 0.5 * (max(readings) - min(readings))
    assert 0.40 * threshold < swing < 0.75 * threshold


def test_t46_depth_sensor_is_unchanged_without_waves(tmp_path):
    """Dalgasız ortamda okuma birebir eski formül."""
    env = load_env(write_env(tmp_path))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    sensor = DepthSensor(rate_hz=10.0)
    truth = State.rest(depth=4.0)
    m = sensor.sample(0.0, truth, vehicle, env, np.random.default_rng(0))
    assert m[0].value[0] == pytest.approx(4.0, rel=1e-12)
    assert m[1].value[0] == pytest.approx(P_ATM + env.rho * env.g * 4.0, rel=1e-12)


def test_t46_depth_sensor_sees_the_wave_at_its_own_position(tmp_path):
    """Sensör gövde orijninde değilse dalga fazı onun konumundan okunur."""
    env = regular_env(tmp_path, height=0.5, period=4.0, name="pos")
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    rng = np.random.default_rng(0)
    truth = State.rest(depth=1.0)
    centre = DepthSensor(rate_hz=10.0).sample(0.0, truth, vehicle, env, rng)[0].value[0]
    # Dalga boyu ~25 m; 6 m öteye koymak fazı belirgin biçimde kaydırır.
    offset = DepthSensor(rate_hz=10.0, position=[6.0, 0.0, 0.0])
    shifted = offset.sample(0.0, truth, vehicle, env, rng)[0].value[0]
    assert abs(shifted - centre) > 0.05


def test_t46_gnss_fix_is_interrupted_by_the_waves(tmp_path):
    """Tepe geçerken anten ıslanır, fix düşer ve TTFF yeniden işler."""
    env = regular_env(tmp_path, height=0.5, period=4.0, name="gps")
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    rng = np.random.default_rng(0)
    truth = State.rest(depth=-0.10)  # anten ortalama seviyenin 10 cm üstünde

    gnss = Gnss(rate_hz=5.0, ttff=0.0)
    fixes = [
        gnss.sample(float(t), truth, vehicle, env, rng)[1].value[0]
        for t in np.arange(0.0, 12.0, 0.2)
    ]
    assert 0.0 in fixes and 1.0 in fixes  # kesintili

    # Dalgasız ortamda aynı araç kesintisiz fix alır (geriye uyum).
    plain_env = load_env(write_env(tmp_path, name="plain_gps"))
    plain = Gnss(rate_hz=5.0, ttff=0.0)
    plain_fixes = [
        plain.sample(float(t), truth, vehicle, plain_env, rng)[1].value[0]
        for t in np.arange(0.0, 12.0, 0.2)
    ]
    assert set(plain_fixes) == {1.0}


def test_t46_gnss_ttff_restarts_after_a_crest_wets_the_antenna(tmp_path):
    """Islanma sayacı sıfırlar: ıslandıktan sonra yeniden TTFF beklenir."""
    env = regular_env(tmp_path, height=0.5, period=4.0, name="ttff")
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    rng = np.random.default_rng(0)
    truth = State.rest(depth=-0.10)
    gnss = Gnss(rate_hz=10.0, ttff=1.0)
    fixes = np.array(
        [
            gnss.sample(float(t), truth, vehicle, env, rng)[1].value[0]
            for t in np.arange(0.0, 20.0, 0.1)
        ]
    )
    # Kesintiler var ve her kesintiden sonra fix hemen dönmüyor.
    assert fixes.min() == 0.0
    # TTFF = 1 s ve periyot 4 s: fix oranı yarıdan az olmalı.
    assert fixes.mean() < 0.5


def test_t46_dvl_water_track_includes_the_orbital_velocity(tmp_path):
    """Su kilidi akıntı **ve** dalgaya göre hız okur."""
    env = regular_env(tmp_path, height=0.5, period=4.0, name="dvl")
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.023), env)
    rng = np.random.default_rng(0)
    # Zemin kilidi menzilin dışında kalsın: dip 20 m, araç 1 m'de.
    dvl = Dvl(rate_hz=5.0, max_range=5.0, allow_water_track=True)
    truth = State.rest(depth=1.0)
    t = 0.0
    water = [m for m in dvl.sample(t, truth, vehicle, env, rng) if m.name.endswith(".water")]
    assert water and water[0].valid
    expected = -wave_from_env(env).state(t, truth.p_n).velocity_n
    np.testing.assert_allclose(water[0].value, expected, rtol=1e-9, atol=1e-9)


def test_t46_fluid_velocity_adds_current_and_waves(tmp_path):
    """`fluid_velocity_n` = akıntı + yörüngesel hız."""
    env = regular_env(tmp_path, height=0.5, period=4.0, name="fluid")
    import dataclasses

    env = dataclasses.replace(env, current_n=np.array([0.2, -0.1, 0.0]))
    p = [0.0, 0.0, 1.0]
    got = fluid_velocity_n(env, 1.0, p)
    expected = np.array([0.2, -0.1, 0.0]) + wave_from_env(env).state(1.0, p).velocity_n
    np.testing.assert_allclose(got, expected, rtol=1e-12)


def test_t46_sea_state_is_a_sampleable_parameter(tmp_path):
    """`waves.hs` düz bir `Param`: Monte Carlo onu örnekleyebilmeli (karar 220).

    Kampanya ve duyarlılık çözümlemesi deniz durumunu diğer
    parametreler gibi değiştirebilmek zorunda; yoksa "dalga puanı ne
    kadar düşürüyor" sorusu simülasyonda sorulamaz.
    """
    path = write_env(
        tmp_path,
        name="sampled",
        extra=(
            "waves:\n"
            "  spectrum: jonswap\n"
            '  hs: {value: 0.5, sigma: 0.15, unit: m, source: "test"}\n'
            '  tp: {value: 4.0, unit: s, source: "test"}\n'
            "  seed: 3\n"
        ),
    )
    spec = load_env_spec(path)
    assert "waves.hs" in spec.params

    rng = np.random.default_rng(11)
    sampled = [sample_env(spec, rng).extra["waves"].hs for _ in range(8)]
    assert len({round(h, 9) for h in sampled}) == 8  # her örnek farklı deniz durumu
    assert np.std(sampled) > 0.02
    # Nominal yol değişmedi: örneklenmemiş spec hâlâ beyan edilen Hs'yi veriyor.
    assert build_env(spec).extra["waves"].hs == pytest.approx(0.5, rel=1e-12)
