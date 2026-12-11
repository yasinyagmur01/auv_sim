"""T19-T22: dağıtım doğruluğu, artık bildirimi, batarya çökmesi, enerji denetimi.

M7'nin kabul testleri. Her biri **boş olmadığını kanıtlar**: doğru davranışı
göstermenin yanında, davranışın bozulduğu durumu da gösterir (T20'de
ulaşılamaz eksen, T21'de SOC düşüşü, T22'de verim sınırı).
"""

from __future__ import annotations

import numpy as np
import pytest

from uwsim.autonomy.allocation import (
    ThrusterLimits,
    achievable_set_report,
    allocate,
    pwm_from_thrust,
)
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.battery import Battery, BatteryParams, ThrustPower
from uwsim.physics.thrusters import ThrusterBank

VEHICLE = "configs/vehicles/example_auv.yaml"
POOL = "configs/environments/pool.yaml"


@pytest.fixture(scope="module")
def bank():
    env = load_env(POOL)
    veh = load_vehicle(VEHICLE, env)
    return ThrusterBank.from_vehicle(veh)


@pytest.fixture(scope="module")
def limits(bank):
    return ThrusterLimits.from_curve(bank.curve, 16.0, n=bank.n)


# --- T19: dağıtım doğruluğu -------------------------------------------------


def test_t19_reachable_wrench_is_matched_exactly(bank, limits):
    """Ulaşılabilir τ için `B·f = τ` ve bütün itkiler sınır içinde."""
    report = achievable_set_report(bank.b_thr, limits)
    # Her eksende kabiliyetin yarısını iste: kesinlikle ulaşılabilir.
    for i, axis in enumerate(("X", "Y", "Z", "K", "M", "N")):
        tau = np.zeros(6)
        tau[i] = 0.5 * report[axis]
        res = allocate(bank.b_thr, tau, limits, lam=0.0, handle_deadband=False)
        assert res.residual_norm < 1e-9 * max(1.0, abs(tau[i])), (
            f"{axis} ekseninde kabiliyetin yarısı üretilemedi: artık {res.residual_norm}"
        )
        assert np.all(res.f <= limits.f_max + 1e-9)
        assert np.all(res.f >= limits.f_min - 1e-9)


def test_t19_combined_wrench_is_matched(bank, limits):
    """Birden çok eksen aynı anda istendiğinde de artık sıfır."""
    tau = np.array([30.0, 10.0, 25.0, 3.0, 2.0, 6.0])
    res = allocate(bank.b_thr, tau, limits, lam=0.0, handle_deadband=False)
    assert res.residual_norm < 1e-9 * np.linalg.norm(tau)
    assert np.allclose(bank.b_thr @ res.f, tau, atol=1e-9)


def test_t19_regularisation_leaves_a_small_but_bounded_residual(bank, limits):
    """`lam > 0` artık bırakır; bu bedel **bilinir** ve küçüktür.

    Düzenlileştirme enerji cezası ekler, dolayısıyla tam eşleşmeyi bozar.
    Rapor fonksiyonunun ilk yazımındaki hata tam buradan çıkmıştı: roll
    ekseninin gram matrisi küçük olduğu için aynı `lam` orada göreli olarak
    büyük bir artık bırakıyordu. Test bu etkiyi sayıyla sabitler.
    """
    tau = np.array([0.0, 0.0, 0.0, 10.0, 0.0, 0.0])
    with_reg = allocate(bank.b_thr, tau, limits, lam=1e-6, handle_deadband=False)
    without = allocate(bank.b_thr, tau, limits, lam=0.0, handle_deadband=False)
    assert without.residual_norm < 1e-9
    assert 0.0 < with_reg.residual_norm < 1e-3 * np.linalg.norm(tau)
    assert with_reg.residual_norm > without.residual_norm


# --- T20: doymada artık bildirimi ------------------------------------------


def test_t20_unreachable_roll_reports_residual_without_violating_limits(bank, limits):
    """Ulaşılamaz saf roll: `f` sınır içinde, artık **bildirilmiş**."""
    report = achievable_set_report(bank.b_thr, limits)
    tau = np.array([0.0, 0.0, 0.0, 3.0 * report["K"], 0.0, 0.0])
    res = allocate(bank.b_thr, tau, limits)

    assert np.all(res.f <= limits.f_max + 1e-9), "itki ileri sınırı aştı"
    assert np.all(res.f >= limits.f_min - 1e-9), "itki geri sınırı aştı"
    assert res.residual_norm > 1e-3, "ulaşılamaz komut artıksız göründü (sessiz yutma)"
    assert res.any_saturated, "doyma bayrağı kalkmadı"
    assert not res.feasible


def test_t20_residual_is_the_actual_shortfall(bank, limits):
    """Artık, tanım gereği `τ_cmd − B·f` olmalı -- ayrı hesaplanıp denetlenir."""
    tau = np.array([0.0, 0.0, 400.0, 0.0, 0.0, 0.0])
    res = allocate(bank.b_thr, tau, limits)
    assert np.allclose(res.tau_residual, tau - bank.b_thr @ res.f, atol=1e-12)
    assert np.allclose(res.tau_achieved, bank.b_thr @ res.f, atol=1e-12)


def test_t20_deadband_zeroing_is_reported(bank):
    """Ölü bant yüzünden sıfırlanan itici **bildirilir**, sessizce düşmez."""
    limits = ThrusterLimits.symmetric(bank.n, f_max=40.0, f_dead=5.0)
    # Çok küçük bir komut: her itici ölü bandın altında kalır.
    res = allocate(bank.b_thr, np.array([0.5, 0.0, 0.0, 0.0, 0.0, 0.0]), limits)
    assert res.deadband_zeroed.any(), "ölü bant hiç devreye girmedi"
    assert np.all(np.abs(res.f[res.deadband_zeroed]) == 0.0)
    assert res.residual_norm > 0.0, "sıfırlanan itkinin kaybı artığa yansımadı"


def test_t20_lowering_an_axis_weight_is_not_enough_zeroing_it_is(bank, limits):
    """**Bulgu**: ağırlığı küçültmek ulaşılabilir eksenleri kurtarmaz.

    Beklentim şuydu: roll'a küçük bir ağırlık verince en küçük kareler
    roll'dan vazgeçip derinliği kurtarır. Ölçüm bunu **yalanladı**:
    `w_K = 0.01` ile derinlik artığı 98.0 N, `w_K = 1` ile de 98.0 N --
    birebir aynı.

    Mekanizma: ağırlığın rakibi yalnızca düzenlileştirme terimi
    `λ‖f‖²`dir. Roll ekseninin gram matrisi 0.16 (moment kolu 0.2 m),
    λ = 1e-6; `w_K² · 0.16 = 1.6e-5`, λ'dan hâlâ on kat büyük. Yani
    0.01'lik ağırlık bile roll talebini kazandırır ve dikey iticiler
    doyar. Ancak `w_K = 0` ekseni tamamen düşürür ve derinlik tam
    üretilir (artık 0.00).

    Pratik sonuç: eksen feda etmek **ikili** bir karardır. "Biraz daha az
    önemsiyorum" diye ağırlık düşürmek, ulaşılamaz eksende ısrarın
    bedelini ödemeye devam etmektir.
    """
    report = achievable_set_report(bank.b_thr, limits)
    tau = np.array([0.0, 0.0, 120.0, 4.0 * report["K"], 0.0, 0.0])

    plain = allocate(bank.b_thr, tau, limits)
    small = allocate(bank.b_thr, tau, limits, weights=np.array([1, 1, 1, 0.01, 1, 1.0]))
    dropped = allocate(bank.b_thr, tau, limits, weights=np.array([1, 1, 1, 0.0, 1, 1.0]))

    assert abs(plain.tau_residual[2]) > 50.0, "ulaşılamaz roll derinliği bozmadı, test boş"
    assert np.isclose(small.tau_residual[2], plain.tau_residual[2], atol=1e-9), (
        "küçük ağırlık beklenmedik biçimde işe yaradı; bulgu değişti, docstring güncellenmeli"
    )
    # Kalan artık yalnızca λ‖f‖² bedelidir: 120 N'de 3e-5 N, yani 2.5e-7 bağıl.
    assert abs(dropped.tau_residual[2]) < 1e-6 * abs(tau[2]), (
        f"eksen sıfırlanınca derinlik kurtarılamadı (artık {dropped.tau_residual[2]:.3e} N)"
    )
    assert abs(dropped.tau_residual[3]) == pytest.approx(tau[3], rel=1e-6), (
        "roll tamamen feda edilmemiş"
    )


# --- PWM tersi -------------------------------------------------------------


def test_pwm_inverse_round_trips_through_the_curve(bank):
    """`pwm_from_thrust` -> eğri -> aynı itki (eğrinin ölçülü bölgesinde)."""
    want = np.array([5.0, 12.0, 30.0, -5.0, -12.0, -30.0, 0.0, 0.0])
    pwm = pwm_from_thrust(bank.curve, want, 16.0)
    got = bank.curve(pwm, 16.0)
    assert np.allclose(got, want, atol=1e-9), f"gidiş-dönüş bozuldu: {got} != {want}"


def test_pwm_inverse_clips_outside_the_table(bank):
    """Tablo dışı istek sınıra kırpılır, ekstrapolasyon yapılmaz."""
    row = bank.curve.row_at(16.0)
    pwm = pwm_from_thrust(bank.curve, [10 * row.max()], 16.0)
    assert pwm[0] <= bank.curve.pwm.max() + 1e-9
    assert np.isclose(bank.curve(pwm, 16.0)[0], row.max(), atol=1e-9)


def test_pwm_inverse_refuses_a_non_monotone_branch():
    """Artan olmayan bir kol sessizce ters yön üretmek yerine hata verir."""
    from uwsim.physics.thrusters import ThrustCurve

    bad = ThrustCurve(
        voltage=np.array([16.0]),
        pwm=np.array([1100.0, 1300.0, 1500.0, 1700.0, 1900.0]),
        # İleri kolda itki 1700'de 20, 1900'de 15: fiziksel değil.
        thrust=np.array([[-20.0, -10.0, 0.0, 20.0, 15.0]]),
    )
    with pytest.raises(ValueError, match="PWM ile azalıyor"):
        pwm_from_thrust(bad, [5.0], 16.0)


def test_pwm_inverse_maps_small_thrust_to_the_deadband_edge(bank):
    """0⁺ itki, iticinin dönmeye başladığı PWM'i vermeli -- nötrü değil.

    Ölü bant platosunun yanlış ucunu kullanmak ilk yazımdaki hataydı
    (−5 N isteği −3.83 N üretiyordu). Bu test o davranışı kilitler.
    """
    row = bank.curve.row_at(16.0)
    pwm = np.asarray(bank.curve.pwm, dtype=float)
    up_edge = pwm[(pwm >= 1500.0) & (row == 0.0)].max()
    down_edge = pwm[(pwm <= 1500.0) & (row == 0.0)].min()

    tiny = pwm_from_thrust(bank.curve, [1e-9, -1e-9], 16.0)
    assert tiny[0] == pytest.approx(up_edge, abs=1e-6)
    assert tiny[1] == pytest.approx(down_edge, abs=1e-6)
    # Tam sıfır istek iticiyi durdurur.
    assert pwm_from_thrust(bank.curve, [0.0], 16.0)[0] == pytest.approx(1500.0)


# --- T21: batarya çökmesi --------------------------------------------------


def make_battery(capacity_ah: float = 10.0, r_int: float = 0.03) -> Battery:
    params = BatteryParams(capacity_ah=capacity_ah, r_internal=r_int)
    power = ThrustPower(disk_area=np.pi * 0.0381**2, efficiency=0.45, idle_power=2.0)
    return Battery(params, power, soc0=1.0)


def test_t21_voltage_follows_ohms_law(bank):
    """`V = V_oc(SOC) − I·R_int` sayıyla denetlenir."""
    batt = make_battery()
    thrust = np.full(bank.n, 20.0)
    v = batt.update(thrust, 0.1)
    expected = batt.params.ocv(batt.soc) - batt.current * batt.params.r_internal
    # SOC güncellemesi V'den sonra yapıldığı için V_oc'u güncellemeden önceki
    # SOC ile karşılaştır: fark bir adımda ihmal edilebilir olmalı.
    assert abs(v - expected) < 0.02, f"{v} != {expected}"
    assert v < batt.params.ocv(1.0), "yük altında gerilim düşmedi"


def test_t21_thrust_decreases_monotonically_as_soc_falls(bank):
    """Sabit PWM, düşen SOC: üretilen itki **monoton** azalır.

    Eş anlı çözüm (`update_from_pwm`) şart. Ardışık güncelleme (önce itki,
    sonra gerilim) bu testi `[−7.58, +2.61, −1.75, +0.26, ...]` gibi
    salınımlı farklarla düşürüyordu; cebirsel halka açık çözülemez.
    """
    batt = make_battery(capacity_ah=0.5)
    pwm = np.full(bank.n, 1800.0)
    thrusts, socs, volts = [], [], []
    for _ in range(40):
        _, f = batt.update_from_pwm(bank.curve, pwm, 1.0)
        thrusts.append(float(f[0]))
        socs.append(batt.soc)
        volts.append(batt.voltage)

    assert socs[-1] < socs[0] - 0.05, "SOC yeterince düşmedi, test boş"
    diffs = np.diff(thrusts)
    assert np.all(diffs <= 1e-9), f"itki monoton azalmadı: {diffs[diffs > 0]}"
    assert np.all(np.diff(volts) <= 1e-9), "gerilim monoton azalmadı"
    assert thrusts[-1] < thrusts[0] - 0.5, (
        f"itki kayda değer düşmedi ({thrusts[0]:.2f} -> {thrusts[-1]:.2f}); "
        f"batarya halkası kapanmamış olabilir"
    )


def test_t21_simultaneous_solution_satisfies_both_equations(bank):
    """Çözülen (V, f) çifti **iki** denklemi birlikte sağlar."""
    batt = make_battery()
    pwm = np.full(bank.n, 1850.0)
    v, i, f = batt.operating_point_for_pwm(bank.curve, pwm)
    assert np.allclose(f, bank.curve(pwm, v), atol=1e-9), "f = eğri(pwm, V) sağlanmadı"
    v_oc = batt.params.ocv(batt.soc)
    assert v == pytest.approx(v_oc - i * batt.params.r_internal, abs=1e-6), "Ohm sağlanmadı"
    assert i == pytest.approx(batt.power_model.total_power(f) / v, rel=1e-6), "V·I = P sağlanmadı"


def test_t21_sequential_update_oscillates_simultaneous_does_not(bank):
    """Bulgunun kendisi: ardışık güncelleme salınır, eş anlı çözüm salınmaz.

    Testin boş olmadığının kanıtı. Ardışık yol hâlâ `update()` olarak
    duruyor (itki **verildiğinde** doğrudur); PWM'den çözmek için
    kullanılmaz.
    """
    pwm = np.full(bank.n, 1800.0)

    seq = make_battery(capacity_ah=0.5)
    seq_thrust = []
    for _ in range(12):
        f = bank.curve(pwm, seq.voltage)
        seq_thrust.append(float(f[0]))
        seq.update(f, 1.0)

    sim = make_battery(capacity_ah=0.5)
    sim_thrust = []
    for _ in range(12):
        _, f = sim.update_from_pwm(bank.curve, pwm, 1.0)
        sim_thrust.append(float(f[0]))

    seq_diffs = np.diff(seq_thrust)
    assert np.any(seq_diffs > 1e-6), "ardışık yol salınmadı; bulgu kayboldu"
    assert np.all(np.diff(sim_thrust) <= 1e-9)


def test_t21_open_loop_voltage_misses_the_sag(bank):
    """Sabit gerilim varsayımı, görev sonundaki itki kaybını **göstermez**.

    M4'ün açık döngü varsayımının bedelini sayıyla kurar: bu fark, batarya
    modelinin ne eklediğidir.
    """
    batt = make_battery(capacity_ah=0.5)
    pwm = np.full(bank.n, 1800.0)
    for _ in range(40):
        batt.update_from_pwm(bank.curve, pwm, 1.0)

    open_loop = float(bank.curve(pwm, 16.0)[0])
    closed_loop = float(bank.curve(pwm, batt.voltage)[0])
    assert closed_loop < open_loop
    assert open_loop - closed_loop > 1.0, "fark anlamsız küçük, model bir şey eklemiyor"


def test_t21_power_demand_beyond_the_battery_is_clamped_not_nan():
    """`V_oc²/4R`ü aşan talep: akım tavana dayanır, NaN üretilmez."""
    batt = make_battery(r_int=0.5)
    ceiling = batt.params.ocv(batt.soc) / (2.0 * batt.params.r_internal)
    v = batt.update(np.full(8, 500.0), 0.01)
    assert np.isfinite(v) and np.isfinite(batt.current)
    assert batt.current <= ceiling + 1e-9
    assert batt.current == pytest.approx(ceiling, rel=1e-12), "koruma noktasına dayanmadı"


def test_t21_soc_never_leaves_the_unit_interval():
    batt = make_battery(capacity_ah=0.01)
    for _ in range(200):
        batt.update(np.full(8, 30.0), 1.0)
    assert 0.0 <= batt.soc <= 1.0
    assert batt.depleted


# --- T22: enerji denetimi (2. yasa) ---------------------------------------


def test_t22_electrical_energy_exceeds_mechanical_work(bank):
    """İntegre elektrik enerjisi ≥ pervanelerin yaptığı mekanik iş.

    Mekanik iş üst sınırı: ideal indüklenmiş güç `T^{3/2}/√(2ρA)`. Verim
    (0, 1] olduğundan elektrik gücü bundan büyük olmalıdır. Testin sıkı
    olmasının sebebi, güç modelinin tam bu eşitsizlik üzerine kurulu
    olmasıdır -- `efficiency > 1` yazılırsa test düşer.
    """
    batt = make_battery()
    power = batt.power_model
    ideal_coeff = 1.0 / np.sqrt(2.0 * power.rho * power.disk_area)

    mechanical = 0.0
    thrust = np.full(bank.n, 15.0)
    dt = 0.05
    for _ in range(400):
        batt.update(thrust, dt)
        mechanical += float(np.sum(ideal_coeff * np.abs(thrust) ** 1.5)) * dt

    assert batt.energy_j > mechanical, (
        f"elektrik enerjisi ({batt.energy_j:.1f} J) mekanik işten "
        f"({mechanical:.1f} J) küçük: 2. yasa ihlali"
    )
    efficiency = mechanical / batt.energy_j
    assert 0.0 < efficiency <= 1.0
    # Beyan edilen verim 0.45; boşta tüketim yüzünden gerçekleşen ondan küçük olmalı.
    assert efficiency < power.efficiency + 1e-9


def test_t22_efficiency_above_one_is_rejected():
    """Verim (0, 1] dışına çıkamaz -- 2. yasa parametre düzeyinde korunur."""
    with pytest.raises(ValueError, match="efficiency"):
        ThrustPower(disk_area=0.01, efficiency=1.5)
    with pytest.raises(ValueError, match="efficiency"):
        ThrustPower(disk_area=0.01, efficiency=0.0)


def test_t22_energy_and_charge_accounts_agree():
    """`∫V·I dt` ile `∫I dt`, SOC düşüşüyle tutarlı olmalı."""
    batt = make_battery(capacity_ah=2.0)
    for _ in range(100):
        batt.update(np.full(8, 10.0), 0.1)
    expected_drop = batt.charge_c / batt.params.capacity_coulomb
    assert abs((1.0 - batt.soc) - expected_drop) < 1e-9
    assert batt.energy_wh > 0.0
