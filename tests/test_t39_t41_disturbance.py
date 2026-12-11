"""T39-T41: kablo kateneri, eğimli zeminde altimetre, akıntı profili.

M12'nin kabul testleri. Üçünün ortak gerekçesi, yeni bir bozucunun eski
davranışı **bozmadan** eklenmesi: her yeni model, eski modelin bir özel
hâli olarak onu içermek zorunda. İçermiyorsa eski doğrulama sonuçları
geçersizdir ve bu sessizce olur.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from uwsim.core.simulator import Simulator, default_sources
from uwsim.core.state import State
from uwsim.environment.cable import (
    CableForce,
    CableParams,
    catenary_analytic,
    solve_static,
)
from uwsim.environment.current import (
    GustCurrent,
    ShearCurrent,
    UniformCurrent,
    current_at,
    profile_from_env,
)
from uwsim.environment.seabed import NO_RETURN, FlatSeabed, SlopedSeabed
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.batch import BatchSimulator, UnsupportedSourceError
from uwsim.physics.thrusters import ThrusterBank

VEHICLE = "configs/vehicles/example_auv.yaml"
ENV_TEMPLATE = """\
rho: {{value: {rho}, unit: "kg/m^3", source: "test"}}
g: {{value: 9.81, unit: "m/s^2", source: "test"}}
current_n: {{value: [{cx}, {cy}, {cz}], unit: "m/s", source: "test"}}
flat_depth: {{value: 20.0, unit: "m", source: "test"}}
"""


def write_env(tmp_path, name="sea", rho=1025.0, current=(0.0, 0.0, 0.0)):
    path = tmp_path / f"{name}.yaml"
    path.write_text(
        ENV_TEMPLATE.format(rho=rho, cx=current[0], cy=current[1], cz=current[2]),
        encoding="utf-8",
    )
    return path


# --- T39: kablo kateneri -------------------------------------------------


def test_t39_the_chain_converges_to_the_analytic_catenary():
    """Ayrık zincir, eleman sayısıyla analitik katenere yakınsar.

    **Test döngüsel değil:** çözücü katener formülünü hiç kullanmıyor.
    Gerilim özyinelemesi `T_{i+1} = T_i − f_i` ile ayrık zincirin
    gerçek kuvvet dengesi çözülüyor; sürekli katener onun `n → ∞`
    limiti ve yalnızca karşılaştırmada çıkıyor.

    Ölçülen sarkma hatası (50 m kablo, 40 m açıklık, analitik 13.2719 m):

    | n   | sarkma (m) | hata (m) |
    |-----|-----------|----------|
    | 10  | 13.3432   | 7.1e-2   |
    | 20  | 13.2896   | 1.8e-2   |
    | 40  | 13.2763   | 4.4e-3   |
    | 80  | 13.2730   | 1.1e-3   |
    | 160 | 13.2722   | 2.8e-4   |

    Eleman boyu yarıya inince hata **dörde** bölünüyor: ikinci
    mertebeden yakınsama. Yalnızca "yakınsıyor" demek yetmez, mertebe
    de doğru olmak zorunda -- birinci mertebe bir ayrıklaştırma
    hatasına, üçüncü mertebe bir şans eseri iptale işaret ederdi.
    """
    params = CableParams(length=50.0)
    anchor = np.zeros(3)
    attach = np.array([40.0, 0.0, 0.0])
    _, sag_reference, _ = catenary_analytic(params.length, 40.0)

    errors = {}
    for n in (10, 20, 40, 80, 160):
        shape = solve_static(params, anchor, attach, n_elements=n)
        assert shape.converged, f"n={n} yakınsamadı (artık {shape.residual:.2e})"
        assert shape.residual < 1e-6
        errors[n] = abs(shape.sag - sag_reference)

    # Monoton azalan hata.
    counts = sorted(errors)
    for coarse, fine in zip(counts, counts[1:], strict=False):
        assert errors[fine] < errors[coarse], f"n={fine} hatası n={coarse}'dan büyük"

    # İkinci mertebe: ardışık oran ~4.
    for coarse, fine in zip(counts, counts[1:], strict=False):
        ratio = errors[coarse] / errors[fine]
        assert 3.2 < ratio < 4.8, f"n {coarse}->{fine} oranı {ratio:.2f}, ~4 beklenirdi"

    assert errors[160] < 1e-3


def test_t39_the_submerged_weight_is_used_not_the_dry_weight():
    """Katenerde `w` **batmış** ağırlıktır, havadaki değil.

    Ölçüm: 8 mm çaplı, 0.09 kg/m kablo için havada 0.883 N/m, suda
    0.378 N/m -- 2.3 kat fark. Karıştırmak kablo gerilimini ve
    sarkmasını aynı oranda yanlış verir.
    """
    params = CableParams(diameter=0.008, mass_per_length=0.09, rho=1025.0)
    dry = params.mass_per_length * params.g
    assert params.submerged_weight_per_length < dry
    assert params.submerged_weight_per_length == pytest.approx(
        dry - params.rho * params.g * params.volume_per_length
    )
    assert dry / params.submerged_weight_per_length > 2.0


def test_t39_a_cable_shorter_than_the_span_is_refused():
    """Uçlar arası mesafe kablo boyundan büyükse gergin çözüm **yok**.

    Gevşek bir kabloyu gergin gibi çözmek sessizce yanlış bir gerilim
    üretirdi.
    """
    params = CableParams(length=10.0)
    with pytest.raises(ValueError, match="kablo yetmiyor"):
        solve_static(params, np.zeros(3), np.array([20.0, 0.0, 0.0]))
    with pytest.raises(ValueError, match="en az 2 eleman"):
        solve_static(params, np.zeros(3), np.array([5.0, 0.0, 0.0]), n_elements=1)


def test_t39_current_pushes_the_chain_downstream():
    """Akıntı zinciri akış yönüne iter ve gerilimi artırır.

    Sürükleme yalnızca eksene **dik** bileşene uygulanıyor; teğetsel
    sürükleme silindirde ~%2 ve ihmal edildi (modelin yazılı sınırı).
    """
    params = CableParams(length=50.0)
    anchor = np.zeros(3)
    attach = np.array([40.0, 0.0, 0.0])
    still = solve_static(params, anchor, attach, n_elements=40)
    flow = solve_static(params, anchor, attach, current=(0.0, 0.8, 0.0), n_elements=40)

    assert flow.converged
    # Akıntı +y yönünde: zincir +y'ye sürüklenir.
    assert flow.nodes[:, 1].max() > 0.5, "zincir akıntıyla hiç sürüklenmedi"
    assert still.nodes[:, 1].max() == pytest.approx(0.0, abs=1e-9), "akıntısız düzlem dışı çıktı"
    # Gerilim büyür: sürükleme ek yük.
    assert np.linalg.norm(flow.tension_top) > np.linalg.norm(still.tension_top)


def test_t39_the_cable_plugs_in_as_an_external_force(tmp_path):
    """Kablo `ForceSource` olarak **tek satır değiştirmeden** takılır.

    `tests/test_extensibility.py`'nin koruduğu sözleşme. Kuvvet
    dökümünde kendi adıyla görünür.
    """
    env = load_env(write_env(tmp_path))
    vehicle = load_vehicle(VEHICLE, env)
    bank = ThrusterBank.from_vehicle(vehicle)
    cable = CableForce(
        params=CableParams(length=50.0),
        anchor=np.array([-30.0, 0.0, 0.0]),
        attachment_b=np.array([-0.3, 0.0, 0.0]),
        n_elements=20,
    )
    sim = Simulator(vehicle, env, thrusters=bank, voltage=16.0, sources=(*default_sources(), cable))
    state = State(p_n=np.array([0.0, 0.0, 5.0]), q=np.array([1.0, 0.0, 0.0, 0.0]), nu=np.zeros(6))
    state = state.with_thrusters(bank.n)
    parts = sim.wrenches(0.0, state)
    assert "cable" in parts, f"kuvvet dökümünde kablo yok: {sorted(parts)}"
    force = parts["cable"][0:3]
    assert np.linalg.norm(force) > 0.5, f"kablo kuvveti ihmal edilebilir: {force}"
    # Çapa -x ve yukarıda: kuvvet aracı -x'e ve yukarı (-z) çeker.
    assert force[0] < 0.0, "kablo aracı çapaya doğru çekmiyor"
    # Bağlantı noktası merkez dışı: moment sıfır olmamalı.
    assert np.linalg.norm(parts["cable"][3:6]) > 0.0


def test_t39_the_batch_path_refuses_the_cable(tmp_path):
    """Toplu yol kabloyu tanımaz ve **reddeder** (karar 165).

    Sessizce düşürmek, kablolu bir kampanyayı kablosuz koşup sonucu
    kablolu diye raporlamak olurdu.
    """
    env = load_env(write_env(tmp_path))
    vehicle = load_vehicle(VEHICLE, env)
    bank = ThrusterBank.from_vehicle(vehicle)
    cable = CableForce(params=CableParams(), anchor=np.zeros(3), n_elements=10)
    with pytest.raises(UnsupportedSourceError, match="tanımıyor"):
        BatchSimulator(vehicle, env, thrusters=bank, sources=(*default_sources(), cable))


# --- T40: eğimli zeminde altimetre ---------------------------------------


def test_t40_a_sloped_seabed_reads_the_shortest_cone_return():
    """Eğimli zeminde okuma, huzme konisi içindeki **en kısa** mesafedir.

    Echo sounder ilk ekoyu okur ve eğimli zeminde en yakın nokta dikey
    altta **değildir**: yokuş yukarı tarafta daha yakındır. Dikey
    mesafeyi okumak irtifayı sistematik olarak fazla gösterir.
    """
    slope = 0.3  # 16.7°
    seabed = SlopedSeabed(depth0=20.0, gradient=np.array([slope, 0.0]))
    origin = np.array([0.0, 0.0, 10.0])
    vertical = seabed.depth_at(0.0, 0.0) - origin[2]
    assert vertical == pytest.approx(10.0)

    # Dar huzme (yarı açı 0): dikeyi okur.
    narrow = seabed.cone_range(origin, np.array([0.0, 0.0, 1.0]), half_angle=0.0)
    assert narrow == pytest.approx(10.0, rel=1e-9)

    # Geniş huzme: yokuş yukarı tarafta daha yakın bir nokta bulur.
    wide = seabed.cone_range(origin, np.array([0.0, 0.0, 1.0]), half_angle=math.radians(15.0))
    assert wide < narrow, f"geniş huzme daha kısa okumadı: {wide:.4f} vs {narrow:.4f}"
    # Kapalı form: eğimli düzleme en kısa mesafe h/√(1+s²) = 9.578 m.
    assert wide == pytest.approx(10.0 / math.sqrt(1.0 + slope**2), rel=0.02)


def test_t40_a_sloped_seabed_reduces_to_the_flat_case():
    """Eğim sıfırlanınca düz zemin davranışı **birebir** geri gelir."""
    flat = FlatSeabed(depth=20.0)
    sloped = SlopedSeabed(depth0=20.0, gradient=np.array([0.0, 0.0]))
    rng = np.random.default_rng(0)
    for _ in range(50):
        origin = np.array([rng.uniform(-30, 30), rng.uniform(-30, 30), rng.uniform(0.5, 18.0)])
        axis = np.array([rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), 1.0])
        for half_angle in (0.0, math.radians(10.0)):
            assert sloped.cone_range(origin, axis, half_angle) == pytest.approx(
                flat.cone_range(origin, axis, half_angle), rel=1e-12
            )
        assert sloped.depth_at(origin[0], origin[1]) == pytest.approx(
            flat.depth_at(origin[0], origin[1])
        )
        assert sloped.altitude(origin) == pytest.approx(flat.altitude(origin))


def test_t40_the_ray_intersection_is_exact():
    """Düzlem-ışın kesişimi kapalı formla birebir; paralel ışın dönüş vermez."""
    seabed = SlopedSeabed(depth0=20.0, gradient=np.array([0.5, -0.25]))
    origin = np.array([2.0, -3.0, 6.0])
    direction = np.array([0.2, 0.1, 1.0])
    unit = direction / np.linalg.norm(direction)
    r = seabed.ray_range(origin, direction)
    hit = origin + r * unit
    assert seabed.depth_at(hit[0], hit[1]) == pytest.approx(hit[2], abs=1e-9)

    # Zemine paralel ışın: dönüş yok.
    parallel = np.array([1.0, 0.0, 0.5])
    assert seabed.ray_range(origin, parallel) == NO_RETURN
    # Yukarı bakan ışın: dönüş yok.
    assert seabed.ray_range(origin, np.array([0.0, 0.0, -1.0])) == NO_RETURN


def test_t40_the_altimeter_sees_the_slope(tmp_path):
    """Altimetre sensörü eğimli zeminde eğimi görür.

    Zemin modeli `env.extra["seabed_model"]` ile veriliyor (M6b'nin
    `seabed_from_env` yolu); sensörde değişiklik gerekmedi.
    """
    from uwsim.sensors.altimeter import Altimeter
    from uwsim.sensors.base import sensor_rng

    env = load_env(write_env(tmp_path))
    vehicle = load_vehicle(VEHICLE, env)
    sloped = SlopedSeabed(depth0=20.0, gradient=np.array([0.4, 0.0]))
    env_sloped = type(env)(
        name=env.name,
        rho=env.rho,
        g=env.g,
        current_n=env.current_n,
        flat_depth=env.flat_depth,
        config_hash=env.config_hash,
        extra={**dict(env.extra), "seabed_model": sloped},
    )

    altimeter = Altimeter(name="altimeter", rate_hz=10.0, max_range=50.0, sigma=0.0)

    class Truth:
        def __init__(self, state):
            self._state = state
            self.nu_dot = np.zeros(6)

        def __getattr__(self, name):
            return getattr(self._state, name)

    readings = {}
    for x in (-20.0, 0.0, 20.0):
        state = State(
            p_n=np.array([x, 0.0, 10.0]), q=np.array([1.0, 0.0, 0.0, 0.0]), nu=np.zeros(6)
        )
        rng = sensor_rng(1, "altimeter")
        measurements = list(altimeter.sample(0.0, Truth(state), vehicle, env_sloped, rng))
        value = next(m for m in measurements if m.name == "altimeter")
        readings[x] = float(np.atleast_1d(value.value)[0])

    # Zemin +x'e doğru derinleşiyor: irtifa artar.
    assert readings[-20.0] < readings[0.0] < readings[20.0], readings
    # Düz zeminde aynı sensör sabit okur.
    flat_readings = []
    for x in (-20.0, 0.0, 20.0):
        state = State(
            p_n=np.array([x, 0.0, 10.0]), q=np.array([1.0, 0.0, 0.0, 0.0]), nu=np.zeros(6)
        )
        rng = sensor_rng(1, "altimeter")
        value = next(
            m
            for m in altimeter.sample(0.0, Truth(state), vehicle, env, rng)
            if m.name == "altimeter"
        )
        flat_readings.append(float(np.atleast_1d(value.value)[0]))
    assert len(set(round(v, 9) for v in flat_readings)) == 1, flat_readings


# --- T41: akıntı profili geriye uyum -------------------------------------


def test_t41_a_uniform_profile_is_bit_identical_to_the_old_path(tmp_path):
    """Profil üniforma indirgenince mevcut davranış **birebir** geri gelir.

    Geriye uyum ödün verilmez: profil `env.extra`da yoksa kod eski
    yolu kullanır -- yeni bir dal değil, **aynı** dal. Burada iki yol
    `array_equal` ile karşılaştırılıyor.
    """
    current = (0.3, -0.2, 0.05)
    env_old = load_env(write_env(tmp_path, name="old", current=current))
    vehicle = load_vehicle(VEHICLE, env_old)
    bank = ThrusterBank.from_vehicle(vehicle)

    env_new = type(env_old)(
        name=env_old.name,
        rho=env_old.rho,
        g=env_old.g,
        current_n=env_old.current_n,
        flat_depth=env_old.flat_depth,
        config_hash=env_old.config_hash,
        extra={**dict(env_old.extra), "current_profile": UniformCurrent(np.array(current))},
    )
    assert profile_from_env(env_old) is None
    assert profile_from_env(env_new) is not None

    sim_old = Simulator(vehicle, env_old, thrusters=bank, voltage=16.0, command=1560.0)
    sim_new = Simulator(vehicle, env_new, thrusters=bank, voltage=16.0, command=1560.0)
    state = (
        State(
            p_n=np.array([1.0, 2.0, 7.0]),
            q=np.array([0.98, 0.1, 0.05, 0.17]),
            nu=np.array([0.6, -0.1, 0.05, 0.02, -0.03, 0.08]),
        )
        .with_thrusters(bank.n)
        .normalized()
    )

    old_parts = sim_old.wrenches(3.0, state)
    new_parts = sim_new.wrenches(3.0, state)
    assert set(old_parts) == set(new_parts)
    for name in old_parts:
        assert np.array_equal(old_parts[name], new_parts[name]), f"{name} bit düzeyinde ayrıştı"

    # Yörünge de birebir.
    a = sim_old.run(duration=5.0, dt=0.005, state0=state, log_interval=0.5)
    b = sim_new.run(duration=5.0, dt=0.005, state0=state, log_interval=0.5)
    assert np.array_equal(a.states, b.states)


def test_t41_the_old_path_returns_the_same_array_object(tmp_path):
    """Profil yoksa `current_at` `env.current_n`'i **kopyalamadan** döner.

    Eski yolun tek bir ek işlem bile yapmaması, geriye uyumun
    performans tarafı: akıntısız koşular hiçbir şey ödemez.
    """
    env = load_env(write_env(tmp_path, current=(0.1, 0.0, 0.0)))
    assert current_at(env, 0.0, 5.0) is env.current_n
    assert current_at(env, 99.0, 18.0) is env.current_n


def test_t41_the_shear_profile_is_monotone_and_clamped():
    """Kayma profili: yüzeyden dibe monoton, tablo dışında **sabit**.

    Ekstrapolasyon yok: tablonun dışında uydurmak M3'ün batmış hacim
    tablosunda da reddedilen şey.
    """
    profile = ShearCurrent(surface=np.array([0.5, 0.0, 0.0]), bottom=np.zeros(3), depth_scale=20.0)
    values = [profile.velocity(0.0, h)[0] for h in (0.0, 5.0, 10.0, 15.0, 20.0)]
    assert values[0] == pytest.approx(0.5)
    assert values[-1] == pytest.approx(0.0)
    assert all(a > b for a, b in zip(values, values[1:], strict=False)), values
    # Doğrusal profil (p=1): 10 m'de tam yarı.
    assert values[2] == pytest.approx(0.25)
    # Tablo dışı: kırpılır.
    assert profile.velocity(0.0, 30.0)[0] == pytest.approx(0.0)
    assert profile.velocity(0.0, -5.0)[0] == pytest.approx(0.5)

    # Sınır tabakası üssü (1/7): yüzeye yakın daha dolgun.
    boundary = ShearCurrent(
        surface=np.array([0.5, 0.0, 0.0]),
        bottom=np.zeros(3),
        depth_scale=20.0,
        exponent=1.0 / 7.0,
    )
    assert boundary.velocity(0.0, 10.0)[0] > values[2]

    with pytest.raises(ValueError, match="depth_scale"):
        ShearCurrent(surface=np.zeros(3), bottom=np.zeros(3), depth_scale=0.0)


def test_t41_the_gust_is_multiplicative_not_additive():
    """Gust çarpımsal: akıntı yön değiştirmeden şiddet değiştirir.

    Toplamsal bir gust **sıfır akıntıda bile** akıntı üretirdi.
    """
    base = UniformCurrent(np.array([0.4, 0.0, 0.0]))
    gust = GustCurrent(base=base, amplitude=0.25, frequency=0.5, phase=0.0)
    # t=0: sin=0, taban değeri.
    assert gust.velocity(0.0, 5.0)[0] == pytest.approx(0.4)
    # Çeyrek periyot: tepe.
    assert gust.velocity(0.5, 5.0)[0] == pytest.approx(0.4 * 1.25)
    assert gust.velocity(1.5, 5.0)[0] == pytest.approx(0.4 * 0.75)
    # Yön hiç değişmez.
    for t in np.linspace(0.0, 10.0, 50):
        v = gust.velocity(float(t), 5.0)
        assert v[0] > 0.0 and v[1] == 0.0 and v[2] == 0.0

    # Sıfır akıntıda gust de sıfır.
    zero = GustCurrent(base=UniformCurrent(np.zeros(3)), amplitude=0.9)
    for t in np.linspace(0.0, 10.0, 20):
        assert np.all(zero.velocity(float(t), 5.0) == 0.0)

    with pytest.raises(ValueError, match="amplitude"):
        GustCurrent(base=base, amplitude=1.0)


def test_t41_a_depth_profile_actually_changes_the_dynamics(tmp_path):
    """**Testin boş olmadığının kanıtı**: profil sonucu değiştirir.

    Aynı araç, aynı tohum; yalnızca akıntı derinliğe bağlı. Yüzeyde
    0.5 m/s, dipte 0 olan bir profilde 3 m derinlikte sönüm kuvveti
    üniform 0.5 m/s'den belirgin farklı olmak zorunda.
    """
    env = load_env(write_env(tmp_path, current=(0.5, 0.0, 0.0)))
    vehicle = load_vehicle(VEHICLE, env)
    bank = ThrusterBank.from_vehicle(vehicle)
    shear = ShearCurrent(surface=np.array([0.5, 0.0, 0.0]), bottom=np.zeros(3), depth_scale=20.0)
    env_shear = type(env)(
        name=env.name,
        rho=env.rho,
        g=env.g,
        current_n=env.current_n,
        flat_depth=env.flat_depth,
        config_hash=env.config_hash,
        extra={**dict(env.extra), "current_profile": shear},
    )
    sim_uniform = Simulator(vehicle, env, thrusters=bank, voltage=16.0)
    sim_shear = Simulator(vehicle, env_shear, thrusters=bank, voltage=16.0)
    state = State(
        p_n=np.array([0.0, 0.0, 15.0]), q=np.array([1.0, 0.0, 0.0, 0.0]), nu=np.zeros(6)
    ).with_thrusters(bank.n)

    uniform_damping = sim_uniform.wrenches(0.0, state)["damping"]
    shear_damping = sim_shear.wrenches(0.0, state)["damping"]
    assert not np.allclose(uniform_damping, shear_damping), "profil hiçbir şeyi değiştirmedi"
    # 15 m'de profil 0.125 m/s: sönüm kuvveti dörtte bir mertebesinde.
    assert abs(shear_damping[0]) < abs(uniform_damping[0])

    # Dipte (20 m) akıntı sıfır: sönüm de sıfır (araç duruyor).
    deep = State(
        p_n=np.array([0.0, 0.0, 20.0]), q=np.array([1.0, 0.0, 0.0, 0.0]), nu=np.zeros(6)
    ).with_thrusters(bank.n)
    assert np.allclose(sim_shear.wrenches(0.0, deep)["damping"], 0.0, atol=1e-12)


def test_t41_a_time_varying_current_is_seen_by_the_simulator(tmp_path):
    """Zamanla değişen akıntı türevde görünür: aynı durum, farklı `t`."""
    env = load_env(write_env(tmp_path, current=(0.4, 0.0, 0.0)))
    vehicle = load_vehicle(VEHICLE, env)
    bank = ThrusterBank.from_vehicle(vehicle)
    gust = GustCurrent(base=UniformCurrent(np.array([0.4, 0.0, 0.0])), amplitude=0.5, frequency=0.5)
    env_gust = type(env)(
        name=env.name,
        rho=env.rho,
        g=env.g,
        current_n=env.current_n,
        flat_depth=env.flat_depth,
        config_hash=env.config_hash,
        extra={**dict(env.extra), "current_profile": gust},
    )
    sim = Simulator(vehicle, env_gust, thrusters=bank, voltage=16.0)
    state = State(
        p_n=np.array([0.0, 0.0, 5.0]), q=np.array([1.0, 0.0, 0.0, 0.0]), nu=np.zeros(6)
    ).with_thrusters(bank.n)
    at_zero = sim.wrenches(0.0, state)["damping"][0]
    at_peak = sim.wrenches(0.5, state)["damping"][0]
    assert abs(at_peak) > abs(at_zero) * 1.3, f"{at_zero:.4f} -> {at_peak:.4f}"
