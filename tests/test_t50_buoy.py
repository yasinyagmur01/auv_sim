"""T50 -- yüzey şamandırası konum modeli (`uwsim.sensors.buoy`).

Sınanan şey, mimarinin **kırılma noktaları**: ofsetin kablo statiğinden
geldiği (uydurulmadığı), azimut hatasının yatay hataya `r·Δψ` olarak
girdiği, geometri çözülemediğinde ölçümün sessizce üretilmediği ve
patentin bildirdiği hata bandının (%2-5 / 0,5-1,5 m) tutturulduğu.

Beyaz gürültünün kendisi başka yerde sınanıyor; burada tekrarı değer
katmaz. Buradaki her sayı `docs/ARASTIRMA_FAZ1.md` §4.5, §8.5 ve §8.6'ya
dayanır.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from uwsim.environment.cable import CableParams, solve_static
from uwsim.params.loader import load_env
from uwsim.sensors.buoy import BuoyPosition, buoy_drag_force, buoy_offset


class _Truth:
    """`sample` imzasının beklediği asgari gerçek durum."""

    def __init__(self, depth: float, v_b=(0.0, 0.0, 0.0), x=0.0, y=0.0):
        self.p_n = np.array([float(x), float(y), float(depth)])
        self.v_b = np.array(v_b, dtype=float)
        self.omega_b = np.zeros(3)
        self.rotation = np.eye(3)


@pytest.fixture(scope="module")
def env():
    return load_env("configs/environments/sea.yaml")  # düz zemin, akıntı yok


# --- kablo statiği -------------------------------------------------------


def test_the_surface_end_boundary_condition_balances_the_buoy_drag():
    """Ofset, kablonun yatay çekişi sürükleme kuvvetini dengeleyince durur.

    Bu, yeni `CableShape.tension_base` alanının varlık gerekçesi: eski
    model yüzey ucunu **sabit** kabul ediyordu, yani şamandıranın
    serbest yüzdüğünü hiç görmüyordu.
    """
    params = CableParams(length=12.0)
    drive = 2.0
    r = buoy_offset(params, 5.0, drive_force=drive)
    shape = solve_static(params, np.array([r, 0.0, 0.0]), np.array([0.0, 0.0, 5.0]))
    pull = -float(shape.tension_base[0])
    assert pull == pytest.approx(drive, rel=0.05), (
        f"denge sağlanmıyor: çekiş {pull:.3f} N, sürükleme {drive:.3f} N"
    )


def test_the_offset_is_bounded_by_the_taut_geometry():
    """Sürükleme ne kadar büyürse büyüsün ofset `√(L²−h²)`yi geçemez.

    Geçerse model fizik dışıdır: kablo uzamaz (eksenel rijitlik
    4,3e4 N, 7 N'luk gerilimde uzama %0,016).
    """
    params = CableParams(length=12.0)
    depth = 5.0
    r_max = math.sqrt(12.0**2 - depth**2)
    for drive in (1.0, 10.0, 1000.0):
        r = buoy_offset(params, depth, drive_force=drive)
        assert 0.0 <= r <= r_max + 1e-6, f"{drive} N'da ofset {r} > r_max {r_max}"
    assert buoy_offset(params, depth, drive_force=1000.0) == pytest.approx(r_max, rel=1e-3)


def test_no_geometry_when_the_cable_is_shorter_than_the_depth():
    """Kablo derinliğe yetmiyorsa ofset `nan`: uydurma bir sayı dönmez."""
    assert math.isnan(buoy_offset(CableParams(length=4.0), 5.0, drive_force=1.0))


def test_the_vehicles_own_speed_dominates_the_drag_not_the_current(env):
    """Durgun suda bile şamandıra geride kalır: aracı takip ediyor.

    İlk yazımda yalnız akıntı kullanılmıştı ve durgun suda ofseti sıfır
    gösteriyordu -- geometrinin tamamını kaçıran bir hata. 0,5 m/s'lik
    seyirde bağıl akış 0,5 m/s'dir ve küre şamandıra için 4 N eder.
    """
    sensor = BuoyPosition(segment_length=12.0)
    durgun = sensor.true_offset(_Truth(depth=5.0, v_b=(0.0, 0.0, 0.0)), env)
    sensor.reset()
    seyir = sensor.true_offset(_Truth(depth=5.0, v_b=(0.6, 0.0, 0.0)), env)
    assert durgun == pytest.approx(0.0, abs=1e-6)
    assert seyir > 9.0, f"0,6 m/s seyirde ofset yalnız {seyir:.2f} m"


def test_drag_scales_with_the_square_of_speed_and_the_hull_shape():
    """`F = ½ρC_dAv²`; torpido biçimi aynı çapta on kat az sürükler."""
    kure = float(np.linalg.norm(buoy_drag_force([0.5, 0.0])))
    yarim = float(np.linalg.norm(buoy_drag_force([0.25, 0.0])))
    torpido = float(np.linalg.norm(buoy_drag_force([0.5, 0.0], cd=0.1)))
    assert kure == pytest.approx(0.5 * 1025.0 * 1.0 * 0.0314 * 0.25, rel=1e-9)
    assert kure / yarim == pytest.approx(4.0, rel=1e-9)
    assert kure / torpido == pytest.approx(10.0, rel=1e-9)


# --- ölçüm zinciri -------------------------------------------------------


def test_no_measurement_when_the_cable_cannot_reach_the_surface(env):
    """Derinlik bölüm boyunu aşarsa `valid=False`.

    Yaklaşık bir konum döndürmek, olmayan bir ölçümü filtreye vermek
    olurdu -- `altimeter`in menzil kapısıyla aynı disiplin.
    """
    sensor = BuoyPosition(segment_length=12.0)
    rng = np.random.default_rng(0)
    out = {m.name: m for m in sensor.sample(0.0, _Truth(depth=15.0), None, env, rng)}
    assert not out["buoy"].valid
    assert out["buoy.fix"].value[0] == 0.0


def test_a_perfect_chain_returns_the_vehicle_position(env):
    """Hatasız parametrelerle ölçüm gerçeği **birebir** vermeli.

    Geometri yanlış kurulmuşsa bu test düşer; gürültüyle maskelenmez.
    """
    sensor = BuoyPosition(
        segment_length=12.0,
        angle_sigma=0.0,
        offset_fraction=0.0,
        azimuth_sigma=0.0,
        gps_sigma_white=0.0,
        gps_sigma_corr=0.0,
    )
    rng = np.random.default_rng(0)
    truth = _Truth(depth=5.0, v_b=(0.6, 0.0, 0.0), x=37.0, y=-12.0)
    out = {m.name: m for m in sensor.sample(0.0, truth, None, env, rng)}
    assert out["buoy"].valid
    assert out["buoy"].value == pytest.approx(truth.p_n[0:2], abs=1e-6)


def test_azimuth_error_enters_as_offset_times_angle(env):
    """Yatay hata ≈ `r·Δψ` -- mimarinin baskın kalemi.

    Ölçülen hata bu çarpımla uyuşmazsa ya ofset ya azimut yanlış
    uygulanıyordur. `azimuth_tau` kısa tutuluyor ki hata örnekler
    arasında yenilensin.
    """
    sigma_psi = 0.175  # 10°
    sensor = BuoyPosition(
        segment_length=12.0,
        angle_sigma=0.0,
        offset_fraction=0.0,
        azimuth_sigma=sigma_psi,
        azimuth_tau=1.0,
        gps_sigma_white=0.0,
        gps_sigma_corr=0.0,
        rate_hz=1.0,
    )
    truth = _Truth(depth=5.0, v_b=(0.6, 0.0, 0.0))
    rng = np.random.default_rng(7)
    r = sensor.true_offset(truth, env)
    errors = []
    for k in range(600):
        for m in sensor.sample(float(k) * 5.0, truth, None, env, rng):
            if m.name == "buoy" and m.valid:
                errors.append(float(np.linalg.norm(m.value - truth.p_n[0:2])))
    rms = float(np.sqrt(np.mean(np.square(errors))))
    beklenen = r * sigma_psi
    assert rms == pytest.approx(beklenen, rel=0.25), (
        f"rms {rms:.2f} m, beklenen r·σ_ψ = {r:.2f}·{sigma_psi} = {beklenen:.2f} m"
    )


def test_the_azimuth_error_is_correlated_not_white(env):
    """Uzun `azimuth_tau` ardışık hataları **aynı yöne** sapmalı.

    Beyaz modellemek kestirimciye "yeterince uzun ortalarsan düzelir"
    demek olurdu; URI tezi ofseti "görece tutarlı" diye tarif ediyor.
    """
    sensor = BuoyPosition(
        segment_length=12.0,
        angle_sigma=0.0,
        offset_fraction=0.0,
        azimuth_sigma=0.2,
        azimuth_tau=600.0,
        rate_hz=1.0,
    )
    truth = _Truth(depth=5.0, v_b=(0.6, 0.0, 0.0))
    rng = np.random.default_rng(3)
    cross = []
    for k in range(200):
        for m in sensor.sample(float(k), truth, None, env, rng):
            if m.name == "buoy" and m.valid:
                cross.append(float((m.value - truth.p_n[0:2])[1]))
    cross = np.asarray(cross) - np.mean(cross)
    # Gecikme-1 öz ilintisi: beyaz gürültüde ~0, τ = 600 s ve 1 Hz
    # örneklemede exp(−1/600) ≈ 0.998. Ortalamanın kendisine bakmak
    # yanıltıcıdır (pencere sıfırın iki yanına da sarkabilir).
    rho1 = float(np.corrcoef(cross[:-1], cross[1:])[0, 1])
    assert rho1 > 0.9, f"hata beyaz görünüyor: gecikme-1 öz ilintisi {rho1:.3f}"


def _rms_error(sensor, truth, env, seed=11, n=800):
    rng = np.random.default_rng(seed)
    errors = [
        float(np.linalg.norm(m.value - truth.p_n[0:2]))
        for k in range(n)
        for m in sensor.sample(float(k) * 5.0, truth, None, env, rng)
        if m.name == "buoy" and m.valid
    ]
    return float(np.sqrt(np.mean(np.square(errors))))


def test_the_error_band_matches_the_patents_absolute_figure(env):
    """Patentin **mutlak** bandı: 0,5-1,5 m (US8437979B2).

    Açı ölçülüyor senaryosunda (açı σ'sı 1°, azimut σ'sı 5°,
    `offset_fraction` 0,02, RTK GPS) toplam yatay hata bu bandın içinde
    kalmalı. Dışına çıkıyorsa model ya patentten iyimser ya da
    karamsar -- ikisi de `docs/ARASTIRMA_FAZ1.md` §8.5'in dayanağını
    geçersiz kılar.
    """
    sensor = BuoyPosition(
        segment_length=12.0,
        angle_sigma=math.radians(1.0),
        offset_fraction=0.02,
        azimuth_sigma=math.radians(5.0),
        azimuth_tau=1.0,
        gps_sigma_white=0.02,
        gps_sigma_corr=0.02,
        rate_hz=1.0,
    )
    rms = _rms_error(sensor, _Truth(depth=5.0, v_b=(0.6, 0.0, 0.0)), env)
    assert 0.5 <= rms <= 1.5, f"rms {rms:.2f} m, patent bandı 0,5-1,5 m"


def test_the_percentage_band_implies_an_azimuth_accuracy_the_patent_never_states(env):
    """Patentin "%2-5" bandı ancak azimut ~1-3°'ye biliniyorsa tutuyor.

    **Ölçülen çelişki, ve araştırmanın en zayıf halkasının sayısı.**
    Patent iki rakam veriyor: "0,5-1,5 m **ya da** kablo boyunun %2-5'i".
    12 m'lik bir bölüm için %2-5 = 0,24-0,60 m, yani mutlak bandın
    (0,5-1,5 m) **altında**. İkisi ancak L ≈ 25-30 m için uyuşuyor.

    Sebebi geometriktir: seyir hızında kablo gerilir ve ofset bölüm
    boyuna yaklaşır (12 m'lik bölüm, 5 m derinlik, 0,6 m/s -> ~10,6 m).
    Azimut hatası yatay hataya **ofsetle** çarpılarak girer, bölüm
    boyunun bir kesriyle değil. Yani %5'i tutturmak için azimutun
    `0,05·L / r` = 0,6/10,6 = 0,057 rad = **3,3°**'ye, %2'si için
    **1,3°**'ye bilinmesi gerekir.

    Bu, projenin en büyük açık sorusudur (`docs/ARASTIRMA_FAZ1.md`
    cevapsız #18): hiçbir kaynak şamandıranın araç izinden ne kadar
    saptığını ölçmemiş. Test, bandın kendisini değil **bandın
    gerektirdiği azimut doğruluğunu** sabitliyor; o doğruluk sahada
    sağlanamazsa patentin yüzde bandı bizim geometrimizde geçersizdir.
    """
    segment, depth, speed = 12.0, 5.0, 0.6
    truth = _Truth(depth=depth, v_b=(speed, 0.0, 0.0))
    probe = BuoyPosition(segment_length=segment)
    r = probe.true_offset(truth, env)
    assert r > 0.85 * segment, f"gergin ofset beklenmişti, {r:.2f} m çıktı"

    for fraction, beklenen_derece in ((0.05, 3.3), (0.02, 1.3)):
        gerekli = math.degrees(fraction * segment / r)
        assert gerekli == pytest.approx(beklenen_derece, abs=0.3), (
            f"%{fraction * 100:.0f} için gereken azimut doğruluğu {gerekli:.2f}°"
        )
        # Ve o doğrulukla koşulursa band gerçekten tutuyor.
        sensor = BuoyPosition(
            segment_length=segment,
            angle_sigma=0.0,
            offset_fraction=0.0,
            azimuth_sigma=math.radians(gerekli),
            azimuth_tau=1.0,
            rate_hz=1.0,
        )
        rms = _rms_error(sensor, truth, env, seed=5, n=600)
        assert rms == pytest.approx(fraction * segment, rel=0.2), (
            f"%{fraction * 100:.0f} hedefi {fraction * segment:.2f} m, ölçülen {rms:.2f} m"
        )


def test_the_declared_sigma_grows_with_the_offset(env):
    """Beyan edilen σ ofsetle büyümeli: filtre uzaklaşmayı görmek zorunda.

    Sabit bir σ beyan etmek, şamandıra 1 m'deyken de 10 m'deyken de
    aynı güveni iddia etmek olurdu ve azimut hatası tam o çarpımla
    girer.
    """
    sensor = BuoyPosition(segment_length=12.0, azimuth_sigma=0.175, angle_sigma=0.0)
    rng = np.random.default_rng(0)
    slow = _Truth(depth=5.0, v_b=(0.05, 0, 0))
    fast = _Truth(depth=5.0, v_b=(0.6, 0, 0))
    yakin = {m.name: m for m in sensor.sample(0.0, slow, None, env, rng)}
    sensor.reset()
    uzak = {m.name: m for m in sensor.sample(0.0, fast, None, env, rng)}
    assert uzak["buoy.offset"].value[0] > yakin["buoy.offset"].value[0]
    assert uzak["buoy"].sigma[0] > yakin["buoy"].sigma[0]


def test_a_cable_length_that_disagrees_with_the_segment_is_refused():
    """İki yerde ayrı yazılan bir boy sessizce ayrışmamalı."""
    with pytest.raises(ValueError, match="ayrışmış"):
        BuoyPosition(segment_length=12.0, cable=CableParams(length=50.0))


def test_a_cable_too_slack_to_solve_is_not_read_as_a_restraining_pull():
    """Yakınsamayan zincir çözümü sıfır çekiş sayılır, gürültü değil.

    Ofset küçükken kablonun büyük bölümü gevşek kalır ve gergin zincir
    çözümü yoktur: Newton 200 yinelemede 7-11 m artıkla duruyor ve
    döndürdüğü gerilim anlamsız. Ölçülen hâl: 12 m kablo, 5 m derinlik,
    r = 0,10 m'de ham çözücü 1,26 N veriyor, iki komşusu ~0 N. O değer
    `pull`a sızarsa ikiye bölme kökü gevşek tarafta sanır ve ofseti
    metrelerce küçük kestirir -- hata bütçesinin tamamı kadar.
    """
    params = CableParams(length=12.0)
    depth = 5.0

    # Çözücünün kendisi bu bölgede yakınsamıyor: testin dayanağı bu.
    raw = solve_static(
        params,
        np.array([0.10, 0.0, 0.0]),
        np.array([0.0, 0.0, depth]),
        current=np.zeros(3),
        n_elements=16,
    )
    assert not raw.converged
    assert raw.residual > 1.0
    assert -float(raw.tension_base[0]) > 1.0  # gürültü, gerçek bir çekiş değil

    # Buna karşın gergin dalda çözüm temiz ve monoton.
    taut = [
        -float(
            solve_static(
                params,
                np.array([r, 0.0, 0.0]),
                np.array([0.0, 0.0, depth]),
                current=np.zeros(3),
                n_elements=16,
            ).tension_base[0]
        )
        for r in (2.0, 3.0, 5.0, 8.0, 10.0)
    ]
    assert all(b > a for a, b in zip(taut, taut[1:], strict=False))

    # Sonuç: 0,5 N'luk küçük bir sürüklemede bile ofset gergin dalda
    # bulunuyor; gürültü sızsaydı santimetre mertebesinde çıkardı.
    offset = buoy_offset(params, depth, (0.0, 0.0, 0.0), drive_force=0.5)
    assert offset > 2.0
    assert offset < math.sqrt(12.0**2 - depth**2)
