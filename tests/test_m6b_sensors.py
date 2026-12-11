"""M6b -- sensör modellerinin fiziği (SIM_SPEC_2 Bölüm 2).

Her sensör için, modelin **kapalı formla** hesaplanabilen bir özelliği
sınanır. M5'in yöntemi budur: bir modeli kendisiyle değil, bağımsız olarak
hesaplanmış bir beklentiyle karşılaştır.

Sınanan dört somut bulgu:

* **ρ uyumsuzluğu** derinlikte sistematik hata üretir: `z·(ρ_true/ρ_var − 1)`.
  Tatlı su varsayımıyla denize girmek 10 m'de 25 cm'dir ve tamamen
  yazılımsal bir hatadır.
* **Altimetre eğik araçta dikey mesafeyi ölçmez**: `h/cos(max(tilt − α, 0))`.
* **DVL'in yer ve su referansları akıntı kadar farklıdır**: 0.3 m/s'de
  10 dakikada 180 m konum hatası.
* **DVL huzme geometrisi hatayı anizotropik yapar**: Janus 30°'de yatay
  belirsizlik dikeyin 2.45 katıdır (`(DᵀD)⁻¹ = diag(2, 2, 1/3)`).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.scheduler import TruthView
from uwsim.core.state import State
from uwsim.environment.seabed import FlatSeabed, SlopedSeabed, seabed_from_env
from uwsim.params.loader import load_env, load_vehicle
from uwsim.sensors.altimeter import Altimeter
from uwsim.sensors.base import sensor_rng
from uwsim.sensors.depth import P_ATM, DepthSensor
from uwsim.sensors.dvl import Dvl, beam_directions
from uwsim.sensors.magnetometer import Magnetometer, field_ned


def _truth(state: State, nu_dot=None) -> TruthView:
    nd = np.zeros(6) if nu_dot is None else np.asarray(nu_dot, dtype=float)
    return TruthView(state, 0.0, lambda t, st: (nd, np.zeros(6)))


@pytest.fixture
def pool(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    return load_vehicle(write_vehicle(tmp_path, volume=0.0232), env), env


@pytest.fixture
def sea(tmp_path):
    env = load_env(write_env(tmp_path, name="sea", rho=1025.0))
    return load_vehicle(write_vehicle(tmp_path, name="sea_auv", volume=0.0232), env), env


# --------------------------------------------------------------------------- #
# Derinlik sensörü
# --------------------------------------------------------------------------- #


def test_an_ideally_calibrated_depth_sensor_is_exact(pool):
    vehicle, env = pool
    sensor = DepthSensor(rate_hz=10.0)  # rho_assumed=None -> ideal
    m = sensor.sample(0.0, _truth(State.rest(depth=7.5)), vehicle, env, sensor_rng(1, "d"))[0]
    assert m.value[0] == pytest.approx(7.5, abs=1e-12)


def test_density_mismatch_produces_a_systematic_depth_error(sea):
    """Tatlı su varsayımıyla denizde: 10 m'de 25 cm hata.

    `z_meas = z·ρ_true/ρ_varsayılan`. Bu, gürültüyle karışmayan,
    ortalaması alınarak yok edilemeyen bir **sistematik** hatadır.
    """
    vehicle, env = sea
    assert env.rho == pytest.approx(1025.0)
    sensor = DepthSensor(rate_hz=10.0, rho_assumed=1000.0)

    for z_true in (1.0, 5.0, 10.0, 18.0):
        m = sensor.sample(0.0, _truth(State.rest(depth=z_true)), vehicle, env, sensor_rng(1, "d"))[
            0
        ]
        expected = z_true * 1025.0 / 1000.0
        assert m.value[0] == pytest.approx(expected, rel=1e-12)
        assert m.value[0] - z_true == pytest.approx(
            sensor.depth_bias_from_density(env, z_true), rel=1e-12
        )

    m10 = sensor.sample(0.0, _truth(State.rest(depth=10.0)), vehicle, env, sensor_rng(1, "d"))[0]
    assert m10.value[0] - 10.0 == pytest.approx(0.25, abs=1e-9)


def test_dynamic_pressure_adds_about_five_centimetres_at_one_metre_per_second(pool):
    """Akışa bakan port: `½ρu²/(ρg)` = `u²/(2g)` ≈ 5.1 cm at 1 m/s."""
    vehicle, env = pool
    sensor = DepthSensor(rate_hz=10.0, k_dyn=1.0)
    state = State(
        p_n=np.array([0.0, 0.0, 5.0]),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        nu=np.array([1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    )
    m = sensor.sample(0.0, _truth(state), vehicle, env, sensor_rng(1, "d"))[0]
    assert m.value[0] - 5.0 == pytest.approx(1.0 / (2.0 * env.g), abs=1e-9)


def test_the_depth_sensor_position_matters_when_pitched(pool):
    """Sensör gövde orijninde değilse eğimde okuma değişir."""
    vehicle, env = pool
    sensor = DepthSensor(rate_hz=10.0, position=[0.5, 0.0, 0.0])
    level = State.rest(depth=5.0)
    # 30° burun aşağı (negatif pitch NED'de burun yukarı olduğundan -30° kullanıyoruz)
    pitched = State.from_euler([0.0, 0.0, 5.0], 0.0, math.radians(-30.0), 0.0)

    z_level = sensor.sample(0.0, _truth(level), vehicle, env, sensor_rng(1, "d"))[0].value[0]
    z_pitched = sensor.sample(0.0, _truth(pitched), vehicle, env, sensor_rng(1, "d"))[0].value[0]

    assert z_level == pytest.approx(5.0, abs=1e-12)
    # Burun aşağıyken öndeki sensör derinleşir: +0.5·sin(30°) = +0.25 m
    assert z_pitched == pytest.approx(5.0 + 0.25, abs=1e-9)


def test_the_raw_pressure_channel_is_published_too(pool):
    vehicle, env = pool
    sensor = DepthSensor(rate_hz=10.0)
    out = {
        m.name: m
        for m in sensor.sample(0.0, _truth(State.rest(depth=3.0)), vehicle, env, sensor_rng(1, "d"))
    }
    assert out["depth.pressure"].value[0] == pytest.approx(P_ATM + 1000.0 * env.g * 3.0)


# --------------------------------------------------------------------------- #
# Zemin geometrisi
# --------------------------------------------------------------------------- #


def test_flat_seabed_cone_range_matches_a_brute_force_scan():
    """Analitik koni çözümü, yön taramasıyla aynı sonucu verir."""
    bed = FlatSeabed(depth=20.0)
    origin = np.array([0.0, 0.0, 12.0])
    half = math.radians(10.0)

    for tilt_deg in (0.0, 5.0, 10.0, 25.0, 60.0):
        tilt = math.radians(tilt_deg)
        axis = np.array([math.sin(tilt), 0.0, math.cos(tilt)])
        analytic = bed.cone_range(origin, axis, half)
        # Kaba tarama: koni içindeki 2000 yön.
        best = np.inf
        for a in np.linspace(0.0, half, 40):
            for phi in np.linspace(0.0, 2 * math.pi, 50):
                d = np.array(
                    [
                        math.sin(tilt + a * math.cos(phi)),
                        math.sin(a) * math.sin(phi),
                        math.cos(tilt + a * math.cos(phi)),
                    ]
                )
                r = bed.ray_range(origin, d / np.linalg.norm(d))
                best = min(best, r)
        assert analytic == pytest.approx(best, rel=2e-3)


def test_a_cone_containing_vertical_reads_the_vertical_distance():
    """Eksen dikeyden α'dan az eğikse ilk eko tam dikey mesafedir."""
    bed = FlatSeabed(depth=20.0)
    origin = np.array([0.0, 0.0, 15.0])
    half = math.radians(10.0)
    tilt = math.radians(6.0)
    axis = np.array([math.sin(tilt), 0.0, math.cos(tilt)])
    assert bed.cone_range(origin, axis, half) == pytest.approx(5.0, abs=1e-12)


def test_sloped_seabed_ray_range_matches_the_closed_form():
    bed = SlopedSeabed(depth0=20.0, gradient=[0.2, 0.0])
    origin = np.array([0.0, 0.0, 10.0])
    # Dikey ışın: zemin x=0'da 20 m, irtifa 10 m.
    assert bed.ray_range(origin, [0, 0, 1]) == pytest.approx(10.0)
    # Kuzeye 45° eğik ışın: s·0.707 ileri, s·0.707 aşağı.
    # z = 10 + s/√2, zemin = 20 + 0.2·s/√2  ->  s/√2·(1−0.2) = 10
    d = np.array([1.0, 0.0, 1.0]) / math.sqrt(2.0)
    assert bed.ray_range(origin, d) == pytest.approx(10.0 * math.sqrt(2.0) / 0.8, rel=1e-12)


def test_seabed_from_env_gives_a_flat_bed(pool):
    _, env = pool
    bed = seabed_from_env(env)
    assert isinstance(bed, FlatSeabed)
    assert bed.depth_at(5.0, -3.0) == pytest.approx(20.0)
    assert bed.altitude([0.0, 0.0, 12.0]) == pytest.approx(8.0)


# --------------------------------------------------------------------------- #
# Altimetre
# --------------------------------------------------------------------------- #


def test_the_altimeter_reads_slant_range_not_vertical_distance(pool):
    """Eğik araçta kalem huzme `h/cos(tilt)` okur."""
    vehicle, env = pool
    alt = Altimeter(rate_hz=10.0, half_angle=0.0)
    tilt = math.radians(20.0)
    state = State.from_euler([0.0, 0.0, 12.0], 0.0, tilt, 0.0)

    m = alt.sample(0.0, _truth(state), vehicle, env, sensor_rng(1, "a"))[0]
    assert m.valid
    assert m.value[0] == pytest.approx(8.0 / math.cos(tilt), rel=1e-9)
    assert m.value[0] > 8.0


def test_a_wide_beam_hides_small_tilts(pool):
    """Huzme konisi dikeyi içeriyorsa eğim okumayı değiştirmez."""
    vehicle, env = pool
    alt = Altimeter(rate_hz=10.0, half_angle=math.radians(10.0))
    for tilt_deg in (0.0, 4.0, 9.9):
        state = State.from_euler([0.0, 0.0, 12.0], 0.0, math.radians(tilt_deg), 0.0)
        m = alt.sample(0.0, _truth(state), vehicle, env, sensor_rng(1, "a"))[0]
        assert m.value[0] == pytest.approx(8.0, abs=1e-9)


def test_out_of_gate_measurements_are_invalid_not_zero(pool):
    """Menzil dışında `valid=False`; sıfır ya da son değer döndürülmez."""
    vehicle, env = pool
    alt = Altimeter(rate_hz=10.0, min_range=1.0, max_range=5.0)

    far = alt.sample(0.0, _truth(State.rest(depth=2.0)), vehicle, env, sensor_rng(1, "a"))[0]
    assert not far.valid  # irtifa 18 m > max_range

    near = alt.sample(0.0, _truth(State.rest(depth=19.5)), vehicle, env, sensor_rng(1, "a"))[0]
    assert not near.valid  # irtifa 0.5 m < min_range

    good = alt.sample(0.0, _truth(State.rest(depth=17.0)), vehicle, env, sensor_rng(1, "a"))[0]
    assert good.valid and good.value[0] == pytest.approx(3.0, abs=1e-9)


def test_dropout_rate_is_honoured(pool):
    vehicle, env = pool
    alt = Altimeter(rate_hz=10.0, dropout=0.25, min_range=0.1, max_range=50.0)
    rng = sensor_rng(4, "alt")
    n = 20_000
    valid = sum(
        alt.sample(i * 0.1, _truth(State.rest(depth=15.0)), vehicle, env, rng)[0].valid
        for i in range(n)
    )
    assert valid / n == pytest.approx(0.75, abs=0.02)


def test_a_beam_pointing_up_has_no_return(pool):
    """Araç ters dönerse aşağı bakan huzme yukarı bakar: dönüş yok."""
    vehicle, env = pool
    alt = Altimeter(rate_hz=10.0)
    upside_down = State.from_euler([0.0, 0.0, 10.0], math.pi, 0.0, 0.0)
    m = alt.sample(0.0, _truth(upside_down), vehicle, env, sensor_rng(1, "a"))[0]
    assert not m.valid


# --------------------------------------------------------------------------- #
# DVL
# --------------------------------------------------------------------------- #


def test_janus_geometry_gives_the_expected_gram_matrix():
    """30° Janus: `DᵀD = diag(0.5, 0.5, 3)`, tersi `diag(2, 2, 1/3)`.

    Yatay belirsizlik dikeyin `√(2/(1/3)) = 2.449` katıdır. Köşegen bir σ
    ile taklit etmek bu anizotropiyi yok eder.
    """
    dirs = beam_directions(math.radians(30.0))
    gram = dirs.T @ dirs
    np.testing.assert_allclose(gram, np.diag([0.5, 0.5, 3.0]), atol=1e-12)
    inv = np.linalg.inv(gram)
    np.testing.assert_allclose(np.diag(inv), [2.0, 2.0, 1.0 / 3.0], atol=1e-12)
    assert math.sqrt(2.0 / (1.0 / 3.0)) == pytest.approx(2.449, abs=1e-3)


def test_the_declared_sigma_carries_the_beam_anisotropy(pool):
    vehicle, env = pool
    beam_sigma = 0.01
    dvl = Dvl(rate_hz=5.0, beam_sigma=beam_sigma, beam_angle=math.radians(30.0))
    out = {
        m.name: m
        for m in dvl.sample(0.0, _truth(State.rest(depth=10.0)), vehicle, env, sensor_rng(1, "dvl"))
    }
    sigma = out["dvl.ground"].sigma
    np.testing.assert_allclose(sigma, beam_sigma * np.sqrt([2.0, 2.0, 1.0 / 3.0]), rtol=1e-12)
    assert sigma[0] / sigma[2] == pytest.approx(2.449, abs=1e-3)


def test_bottom_lock_measures_velocity_over_ground(pool):
    vehicle, env = pool
    dvl = Dvl(rate_hz=5.0, beam_angle=math.radians(30.0))
    state = State(
        p_n=np.array([0.0, 0.0, 10.0]),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        nu=np.array([0.8, -0.2, 0.1, 0.0, 0.0, 0.0]),
    )
    out = {m.name: m for m in dvl.sample(0.0, _truth(state), vehicle, env, sensor_rng(1, "dvl"))}

    assert out["dvl.lock"].value[0] == 1.0
    assert out["dvl.ground"].valid
    np.testing.assert_allclose(out["dvl.ground"].value, [0.8, -0.2, 0.1], atol=1e-12)
    assert not out["dvl.water"].valid


def test_ground_and_water_references_differ_by_the_current(tmp_path):
    """Asıl bulgu: 0.3 m/s akıntıda iki referans 0.3 m/s farklıdır.

    10 dakikada bu 180 m'dir. Kestirimci hangisini aldığını bilmezse konum
    hatası tam olarak bu kadar birikir.
    """
    env = load_env(write_env(tmp_path, name="cur", rho=1000.0, current="[0.3, 0.0, 0.0]"))
    vehicle = load_vehicle(write_vehicle(tmp_path, name="cur_auv", volume=0.0232), env)

    state = State.rest(depth=10.0)  # yere göre hareketsiz
    locked = Dvl(rate_hz=5.0, max_range=60.0)
    out = {m.name: m for m in locked.sample(0.0, _truth(state), vehicle, env, sensor_rng(1, "dvl"))}
    np.testing.assert_allclose(out["dvl.ground"].value, np.zeros(3), atol=1e-12)

    # Zemin menzil dışı -> water track: suya göre hız = −akıntı
    unlocked = Dvl(rate_hz=5.0, name="dvl2", max_range=2.0)
    out2 = {
        m.name: m for m in unlocked.sample(0.0, _truth(state), vehicle, env, sensor_rng(1, "dvl2"))
    }
    assert out2["dvl2.lock"].value[0] == 0.0
    assert out2["dvl2.water"].valid and not out2["dvl2.ground"].valid
    np.testing.assert_allclose(out2["dvl2.water"].value, [-0.3, 0.0, 0.0], atol=1e-12)

    drift = abs(out2["dvl2.water"].value[0] - out["dvl.ground"].value[0]) * 600.0
    assert drift == pytest.approx(180.0, abs=1e-6)


def test_losing_lock_switches_channels_not_values(pool):
    """Kilit kaybında `ground` kanalı **geçersiz** yayınlanır, susmaz."""
    vehicle, env = pool
    dvl = Dvl(rate_hz=5.0, max_range=3.0, allow_water_track=True)
    out = {
        m.name: m
        for m in dvl.sample(0.0, _truth(State.rest(depth=5.0)), vehicle, env, sensor_rng(1, "dvl"))
    }
    assert "dvl.ground" in out and not out["dvl.ground"].valid
    assert out["dvl.water"].valid


def test_water_track_can_be_disabled(pool):
    vehicle, env = pool
    dvl = Dvl(rate_hz=5.0, max_range=3.0, allow_water_track=False)
    out = {
        m.name: m
        for m in dvl.sample(0.0, _truth(State.rest(depth=5.0)), vehicle, env, sensor_rng(1, "dvl"))
    }
    assert not out["dvl.ground"].valid
    assert out["dvl.lock"].value[0] == 0.0


def test_the_lever_arm_shows_up_in_the_dvl(pool):
    """DVL gövde altındaysa dönme ek hız gösterir: `ω × r`."""
    vehicle, env = pool
    dvl = Dvl(rate_hz=5.0, position=[0.0, 0.0, 0.3])
    state = State(
        p_n=np.array([0.0, 0.0, 10.0]),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        nu=np.array([0.0, 0.0, 0.0, 0.0, 1.0, 0.0]),  # pitch hızı
    )
    out = {m.name: m for m in dvl.sample(0.0, _truth(state), vehicle, env, sensor_rng(1, "dvl"))}
    # ω × r = [0,1,0] × [0,0,0.3] = [0.3, 0, 0]
    np.testing.assert_allclose(out["dvl.ground"].value, [0.3, 0.0, 0.0], atol=1e-12)


def test_a_vertical_beam_set_is_rejected():
    """`beam_angle = 0` yatay hızı gözlemlenemez yapar; kurulumda hata."""
    with pytest.raises(ValueError, match="yatay hız gözlemlenemez"):
        Dvl(beam_angle=0.0)


# --------------------------------------------------------------------------- #
# Manyetometre
# --------------------------------------------------------------------------- #


def test_the_magnetic_field_rotates_with_heading(pool):
    vehicle, env = pool
    mag = Magnetometer(
        rate_hz=10.0, field_n=field_ned(strength=50000.0, inclination=0.0, declination=0.0)
    )
    rng = sensor_rng(1, "mag")

    north = mag.sample(0.0, _truth(State.rest(depth=5.0)), vehicle, env, rng)[0]
    np.testing.assert_allclose(north.value, [50000.0, 0.0, 0.0], atol=1e-6)

    east = State.from_euler([0.0, 0.0, 5.0], 0.0, 0.0, math.pi / 2.0)
    turned = mag.sample(0.0, _truth(east), vehicle, env, rng)[0]
    # Doğuya dönünce kuzey alanı gövde −y'de görünür.
    np.testing.assert_allclose(turned.value, [0.0, -50000.0, 0.0], atol=1e-6)


def test_hard_iron_is_a_constant_body_frame_offset(pool):
    vehicle, env = pool
    offset = np.array([300.0, -150.0, 200.0])
    mag = Magnetometer(rate_hz=10.0, hard_iron=offset)
    rng = sensor_rng(1, "mag")

    for yaw in (0.0, 1.0, 2.5):
        state = State.from_euler([0.0, 0.0, 5.0], 0.0, 0.0, yaw)
        clean = Magnetometer(rate_hz=10.0).sample(0.0, _truth(state), vehicle, env, rng)[0]
        dirty = mag.sample(0.0, _truth(state), vehicle, env, rng)[0]
        np.testing.assert_allclose(dirty.value - clean.value, offset, atol=1e-6)


def test_thruster_current_disturbs_the_compass(pool):
    """İtici akımı kerterizi komutla ilintili hâle getirir."""
    vehicle, env = pool
    coupling = np.array([2.0, 1.0, -1.5])
    mag = Magnetometer(rate_hz=10.0, current_coupling=coupling)
    rng = sensor_rng(1, "mag")

    idle = State.rest(depth=5.0, n_thrusters=8)
    loaded = State(p_n=idle.p_n, q=idle.q, nu=idle.nu, f_thr=np.full(8, 5.0))
    quiet = mag.sample(0.0, _truth(idle), vehicle, env, rng)[0]
    busy = mag.sample(0.0, _truth(loaded), vehicle, env, rng)[0]

    np.testing.assert_allclose(busy.value - quiet.value, coupling * 40.0, atol=1e-6)
