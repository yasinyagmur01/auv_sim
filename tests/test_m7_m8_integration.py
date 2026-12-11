"""M7 + M8 bütünleşme: batarya kapalı döngüde, eksen başına anti-windup.

Birim testler parçaları tek tek sınar; burada parçaların **birlikte**
çalıştığı sınanır. İki şey bu dosyada ilk kez bir arada koşar: gerilim
düşüşünün kontrolcüye geri dönmesi ve dağıtım artığının integralleri
seçerek dondurması.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest_control import build, closed_loop, oscillation_amplitude, write_sea
from uwsim.autonomy.allocation import ThrusterLimits, achievable_set_report, allocate
from uwsim.autonomy.control import ControllerConfig, ControlReference
from uwsim.autonomy.stack import ControlAutonomy, FixedReference, ScheduledReference
from uwsim.physics.battery import Battery, BatteryParams, BatteryPlant, ThrustPower


@pytest.fixture(scope="module")
def sea(tmp_path_factory):
    return write_sea(tmp_path_factory.mktemp("sea_int"))


def make_plant(bank, capacity_ah=1.0):
    params = BatteryParams(capacity_ah=capacity_ah, r_internal=0.03)
    power = ThrustPower(disk_area=np.pi * 0.0381**2, efficiency=0.45, idle_power=2.0)
    return BatteryPlant(Battery(params, power, soc0=1.0), bank.curve)


# --- batarya kapalı döngüde ----------------------------------------------


def test_battery_voltage_sags_over_a_mission_and_control_still_holds(sea):
    """Gerilim düşerken derinlik tutuluyor; kontrolcü düşen gerilimi **okuyor**."""
    env, veh, bank = build(sea)
    plant = make_plant(bank, capacity_ah=0.6)
    res, autonomy = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=0.8)),
        duration=120.0,
        z0=6.0,
        plant=(plant,),
    )
    v = res.channels["batt.voltage"].values[:, 0]
    soc = res.channels["batt.soc"].values[:, 0]
    z = res.channels["truth.p_n"].column("z")

    params = plant.battery.params
    assert soc[-1] < soc[0] - 0.1, f"SOC yeterince düşmedi ({soc[0]:.3f} -> {soc[-1]:.3f})"
    # Uç gerilim kapalı döngüde **monoton değildir** ve olmamalı: yük
    # değişir (kontrolcü farklı itki ister), yük azalınca I·R küçülür ve
    # gerilim toparlanır. Monotonluk yalnızca sabit PWM'de geçerlidir ve
    # orada sınanır (T21). Burada monoton olan SOC ve V_oc'tur.
    assert np.all(np.diff(soc) <= 1e-12), "SOC arttı (enerji üretildi)"
    ocv = np.array([params.ocv(s) for s in soc])
    assert np.all(np.diff(ocv) <= 1e-12), "açık devre gerilimi arttı"
    assert np.all(v < ocv + 1e-9), "yük altındaki gerilim V_oc'u aştı"
    # Uç gerilimdeki toplam düşüş küçük görünür (0.06 V), çünkü iki etki
    # ters yönde çalışır: SOC ile V_oc düşerken yük azaldıkça I·R terimi
    # küçülür. SOC etkisini yalıtmak için açık devre gerilimine bakılır.
    assert params.ocv(soc[0]) - params.ocv(soc[-1]) > 0.3, "V_oc SOC ile düşmedi"
    assert abs(z[-1] - 6.0) < 0.02, f"gerilim düşerken derinlik kaçtı: {z[-1] - 6.0:+.4f} m"


def test_the_autonomy_uses_the_sagging_voltage_not_a_constant(sea):
    """`cmd.voltage_used`, bataryanın gerilimini takip eder.

    Sabit gerilim varsayımıyla ters dağıtım yapmak, görev sonunda istenen
    itkiden az üretmek demektir: eğri aşağı kaymışken eski PWM yetmez.
    """
    env, veh, bank = build(sea)
    plant = make_plant(bank, capacity_ah=0.5)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=1.0)),
        duration=90.0,
        z0=6.0,
        plant=(plant,),
    )
    used = res.channels["cmd.voltage_used"].values[:, 0]
    batt = res.channels["batt.voltage"].values[:, 0]
    # Otonomi bir periyot gecikmeyle okur: fizik kancası (batarya) komut
    # kurulduktan **sonra** çalışır, o yüzden kaydırarak karşılaştır.
    assert np.allclose(used[1:], batt[:-1], atol=1e-9), "otonomi batarya gerilimini okumuyor"
    assert used.max() - used.min() > 0.05, "okunan gerilim hiç değişmedi"
    assert used[0] == pytest.approx(plant.battery.params.ocv(1.0)), (
        "ilk periyotta yüksüz açık devre gerilimi okunmalı"
    )


def test_a_curve_without_a_voltage_source_is_refused(sea):
    """İtki eğrisi varken gerilim verilmemesi sessizce 0 V'a düşmez."""
    env, veh, bank = build(sea)
    with pytest.raises(ValueError, match="gerilim gerekir"):
        ControlAutonomy(
            None,
            None,
            None,
            bank.b_thr,
            ThrusterLimits.from_curve(bank.curve, 16.0, n=bank.n),
            curve=bank.curve,
            dt=0.02,
        )


def test_plant_items_must_offer_step(sea):
    """Fizik kancası sözleşmeyi sağlamazsa koşu başlamaz."""
    env, veh, bank = build(sea)
    with pytest.raises(TypeError, match="step"):
        closed_loop(
            env,
            veh,
            bank,
            FixedReference(ControlReference(depth=5.0)),
            duration=1.0,
            plant=(object(),),
        )


def test_battery_energy_accounting_survives_a_closed_loop_run(sea):
    """Kapalı döngüde de `∫V·I dt` ve SOC düşüşü tutarlı."""
    env, veh, bank = build(sea)
    plant = make_plant(bank, capacity_ah=1.0)
    closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=0.6)),
        duration=60.0,
        z0=6.0,
        plant=(plant,),
    )
    battery = plant.battery
    assert battery.energy_wh > 0.0
    drop = battery.charge_c / battery.params.capacity_coulomb
    assert abs((1.0 - battery.soc) - drop) < 1e-9
    # Ortalama gerilim, enerjiden ve yükten tutarlı çıkmalı.
    mean_v = battery.energy_j / battery.charge_c
    assert battery.voltage < mean_v < battery.params.ocv(1.0)


# --- eksen başına anti-windup --------------------------------------------


def test_only_the_short_axis_freezes_its_integral(sea):
    """Doyan eksen diğer eksenlerin integralini dondurmaz.

    Eksen seçimi önemli: pitch'i doyurmak işe yaramaz, çünkü pitch ve
    derinlik **aynı dört dikey iticiyi** paylaşır -- dikey iticiler pitch
    için doyduğunda Z gerçekten üretilemez hâle gelir ve Z'nin donması
    doğrudur (ilk denemede Z donma oranı 0.999 çıktı, kod haklıydı).

    Ayrışmayı sınamak için **ayrı aktüatör grupları** gerekir: ileri hız
    (X) yalnızca yatay iticileri, derinlik (Z) yalnızca dikeyleri kullanır.
    Ulaşılamaz bir ileri hız isteyip X'i doyuruyoruz.
    """
    env, veh, bank = build(sea)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=5.0)),
        duration=60.0,
        z0=6.0,
        config=ControllerConfig(surge_limit=400.0),
    )
    freeze = res.channels["alloc.freeze"].values
    assert freeze[:, 0].mean() > 0.9, "X ekseni doymadı, test boş"
    assert freeze[:, 2].mean() < 0.05, "Z ekseni gereksiz donduruldu"
    # Derinlik halkası çalışmaya devam etmeli.
    z = res.channels["truth.p_n"].column("z")
    assert abs(z[-1] - 6.0) < 0.05, f"X doyarken derinlik kaçtı: {z[-1] - 6.0:+.4f} m"


def test_freeze_is_quiet_when_nothing_saturates(sea):
    """Hiçbir eksen doymazken donma bayrağı **hiç** kalkmaz.

    İlk yazımdaki hatanın koruması: eşik mutlak olduğunda λ‖f‖² artığı
    bayrağı kalıcı olarak kaldırıyor ve bütün integralleri öldürüyordu.
    """
    env, veh, bank = build(sea)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=0.4)),
        duration=40.0,
        z0=6.0,
    )
    freeze = res.channels["alloc.freeze"].values
    assert freeze.mean() == 0.0, f"gereksiz donma oranı {freeze.mean():.3f}"
    # Ve integraller gerçekten çalışmış olmalı: ileri hız hedefe oturmuş.
    u = res.channels["truth.nu"].column("u")
    assert abs(u[-1] - 0.4) < 0.01, f"ileri hız hedefe oturmadı: {u[-1]:.4f} m/s"


def test_achievable_roll_matches_the_hand_calculation(sea):
    """Rapor edilen roll kabiliyeti elle hesapla birebir uyuşmalı.

    Örnek yerleşimde dört dikey itici `y = ±0.20 m`, `x = ±0.15 m`de ve
    yönleri gövde +z. Saf roll için dikey kuvvet sıfır olmalı, yani
    `f = [+a, −a, +a, −a]` (y işaretine göre). O hâlde

        K = 0.20·(2a) + 0.20·(2a) = 0.8·a

    ve `a`, **geri** itki sınırıyla (−40 N) sınırlıdır, ileri sınır 51 N
    değil: eşleşmenin iki iticisi geri itmek zorunda. Yani `K = 32.0 N·m`.
    """
    env, veh, bank = build(sea)
    limits = ThrusterLimits.from_curve(bank.curve, 16.0, n=bank.n)
    report = achievable_set_report(bank.b_thr, limits)
    assert report["K"] == pytest.approx(0.8 * abs(limits.f_min[0]), rel=1e-6)
    assert report["K"] == pytest.approx(32.0, rel=1e-6)
    # Ve o değer gerçekten üretilebiliyor olmalı.
    res = allocate(
        bank.b_thr, np.array([0, 0, 0, report["K"], 0, 0.0]), limits, lam=0.0, handle_deadband=False
    )
    # İkili aramanın toleransı 1e-7 bağıl; artık da o mertebede olmalı.
    assert res.residual_norm < 1e-6 * report["K"]
    assert abs(res.tau_achieved[2]) < 1e-7 * np.abs(res.f).max(), "saf roll dikey kuvvet üretti"


# --- güdüm çizelgesi ------------------------------------------------------


def test_scheduled_reference_switches_at_the_right_time(sea):
    """Çizelge doğru anda geçer ve `t = 0` ile başlamak zorundadır."""
    first = ControlReference(depth=4.0)
    second = ControlReference(depth=9.0)
    guidance = ScheduledReference([(0.0, first), (10.0, second)])
    assert guidance.step(0.0, None) is first
    assert guidance.step(9.999, None) is first
    assert guidance.step(10.0, None) is second
    assert guidance.step(1e6, None) is second

    with pytest.raises(ValueError, match="t=0"):
        ScheduledReference([(5.0, first)])
    with pytest.raises(ValueError, match="boş"):
        ScheduledReference([])


def test_a_scheduled_mission_tracks_every_leg(sea):
    """Derinlik, kerteriz ve irtifa bacakları sırayla izlenir."""
    env, veh, bank = build(sea)
    guidance = ScheduledReference(
        [
            (0.0, ControlReference(depth=5.0, yaw=0.0, surge=0.0)),
            (30.0, ControlReference(depth=5.0, yaw=np.deg2rad(60.0), surge=0.5)),
            (70.0, ControlReference(altitude=3.0, yaw=np.deg2rad(60.0), surge=0.5)),
        ]
    )
    res, _ = closed_loop(env, veh, bank, guidance, duration=130.0, z0=5.0)
    t = res.channels["truth.p_n"].t
    z = res.channels["truth.p_n"].column("z")
    yaw = np.rad2deg(res.channels["truth.euler"].column("yaw"))

    assert abs(z[np.argmin(np.abs(t - 29.9))] - 5.0) < 0.02, "1. bacak: derinlik"
    assert abs(yaw[np.argmin(np.abs(t - 69.9))] - 60.0) < 1.0, "2. bacak: kerteriz"
    assert abs((20.0 - z[-1]) - 3.0) < 0.05, "3. bacak: irtifa"
    assert oscillation_amplitude(t, z, since=110.0) < 0.02, "son bacakta salınım"
