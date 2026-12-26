"""T51 -- su altı optiği ve tespit olasılığı modeli.

Sınanan iddialar `uwsim/perception/optics.py` docstring'lerinden
birebir alınmıştır. Yer tutucu **değerleri** sınanmıyor (ölçülmediler);
sınanan şey modelin **biçimi**: monotonluk, birim tutarlılığı, iki
bağımsız kaynağın uyuşması ve eski modelle arayüz uyumu.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from uwsim.mission.detection import (
    DETECTION_MODE,
    DetectionModel,
    DetectionTracker,
    make_detection_model,
)
from uwsim.perception.optics import (
    HDV_NUM,
    SOURCE_TAG,
    WATER_IOR,
    CameraSpec,
    LightSpec,
    OpticalDetectionModel,
    TargetSpec,
    WaterSpec,
    apparent_contrast,
    attenuation_from_turbidity,
    cycles_on_target,
    horizontal_visibility,
    required_lumens,
    swath_width,
    transfer_probability,
    underwater_half_fov,
)

# --- 1. adım: bulanıklık -> sönüm ------------------------------------


def test_turbidity_matches_published_regression():
    """Gould v.d. Denk. 2 birebir: c = 0.78038*NTU + 1.67585."""
    assert attenuation_from_turbidity(0.0) == pytest.approx(1.67585)
    assert attenuation_from_turbidity(10.0) == pytest.approx(1.67585 + 7.8038)


def test_turbidity_rejects_negative():
    with pytest.raises(ValueError):
        attenuation_from_turbidity(-1.0)


def test_liman_turbidity_reproduces_faz1_visibility():
    """İki **bağımsız** kaynak aynı sayıya çıkıyor.

    Faz 1 (Eksen 8) bambaşka kaynaklardan liman suyu için 4-8 NTU ve
    görüş 0,5-1 m buluyordu. Gould Denk. 1-2 zincirinden 4 NTU'da
    1.03 m, 8 NTU'da 0.63 m çıkıyor. Bu testin kırılması, modelin tek
    bir makaleye bağlı kalması demektir ve o zaman `attenuation_from_
    turbidity` yer tutucuya döner.
    """
    low = horizontal_visibility(attenuation_from_turbidity(4.0))
    high = horizontal_visibility(attenuation_from_turbidity(8.0))
    assert 0.9 < low < 1.2
    assert 0.5 < high < 0.75
    assert high < low  # bulanık su daha kısa görüş


def test_visibility_agrees_with_duntley_rule_of_thumb():
    """`HDV` ile pratik dalgıç kuralı `4.8/c` %10 içinde uyuşuyor."""
    for c in (3.0, 5.0, 8.0):
        assert horizontal_visibility(c) == pytest.approx(4.8 / c, rel=0.12)


def test_hdv_implies_human_threshold_contrast():
    """Gould Denk. 1'in örtük eşik kontrastı ~0.01'dir, 0.05 değil.

    Duntley zincirinde siyah bir hedefin (C0 = 1) görüş menzili
    `ln(1/C_esik)/(c - Kd)`. Gould `4.55/(c - Kd)` veriyor, yani
    `C_esik = exp(-4.55) = 0.0106`. Bu, modelin varsayılan
    `contrast_th = 0.05` (CNN yer tutucusu) değerinin insan gözünden
    **1.5 kat kötü** olduğunu söylüyor ve `contrast_th`nin neden yer
    tutucu işaretli olduğunun gerekçesidir.
    """
    assert math.exp(-HDV_NUM) == pytest.approx(0.0106, abs=0.001)


# --- kırılma ve geometri ---------------------------------------------


def test_refraction_narrows_fov():
    """Snell: `n*sin(theta_su) = sin(theta_hava)`; 110° -> ~75.8°.

    `tan` biçimi (efektif odak uzaklığı × n) bu açıda 93.9° verir ve
    **iyimserdir**; fark %24. Geniş açılı kamerada Snell alındı.
    """
    air = math.radians(55.0)
    water = underwater_half_fov(air)
    assert water < air
    assert math.degrees(2.0 * water) == pytest.approx(75.8, abs=0.5)
    assert math.sin(water) == pytest.approx(math.sin(air) / WATER_IOR)
    # Dar FOV'da iki biçim yakınsıyor: D435'in 69°'si için %8 fark.
    narrow = underwater_half_fov(math.radians(34.5))
    tan_form = math.atan(math.tan(math.radians(34.5)) / WATER_IOR)
    assert abs(math.degrees(narrow - tan_form)) < 2.5


def test_swath_scales_with_altitude_and_shrinks_with_tilt():
    half = underwater_half_fov(math.radians(55.0))
    assert swath_width(2.0, half) == pytest.approx(2.0 * swath_width(1.0, half))
    tilted = swath_width(1.0, half, tilt=math.radians(60.0))
    assert tilted == pytest.approx(0.5 * swath_width(1.0, half), rel=1e-6)
    with pytest.raises(ValueError):
        swath_width(0.0, half)


def test_cycles_fall_with_range_and_with_grazing():
    target, camera = TargetSpec(), CameraSpec()
    near = cycles_on_target(0.5, math.pi / 2.0, target, camera)
    far = cycles_on_target(1.0, math.pi / 2.0, target, camera)
    oblique = cycles_on_target(0.5, math.radians(30.0), target, camera)
    assert near == pytest.approx(2.0 * far)  # 1/R
    assert oblique == pytest.approx(0.5 * near)  # sin(30°) = 0.5
    with pytest.raises(ValueError):
        cycles_on_target(0.0, 1.0, target, camera)


# --- kontrast ---------------------------------------------------------


def test_contrast_decays_exponentially_and_light_separation_helps():
    water, target = WaterSpec(turbidity_ntu=6.0), TargetSpec()
    bare = apparent_contrast(0.5, water, target, None)
    coaxial = apparent_contrast(0.5, water, target, LightSpec(separation=0.0))
    separated = apparent_contrast(0.5, water, target, LightSpec(separation=0.25))
    assert bare == pytest.approx(coaxial)  # ayrım 0 -> kazanç 1.0
    assert separated > coaxial
    # Beer-Lambert: iki kat mesafe -> kontrastın karesi.
    half = apparent_contrast(0.25, water, target, None)
    assert bare == pytest.approx(half**2 / target.contrast)


def test_separation_gain_saturates():
    """Kazanç `separation_gain_max`ı aşamaz; biçim doygun."""
    gains = [LightSpec(separation=s).contrast_range_gain for s in (0.0, 0.25, 1.0, 100.0)]
    assert gains[0] == pytest.approx(1.0)
    assert gains[1] == pytest.approx(1.5)  # separation_half'ta yarı yol
    assert gains == sorted(gains)
    assert gains[-1] < LightSpec().separation_gain_max + 1e-6


# --- TTP geçiş işlevi --------------------------------------------------


def test_transfer_probability_is_half_at_n50():
    assert transfer_probability(1.0) == pytest.approx(0.5)
    assert transfer_probability(0.0) == 0.0
    assert transfer_probability(2.0) > 0.9
    assert transfer_probability(0.5) < 0.2
    assert transfer_probability(1e6) == pytest.approx(1.0)
    values = [transfer_probability(x) for x in np.linspace(0.05, 5.0, 40)]
    assert values == sorted(values)  # monoton


# --- lümen ve doygunluk ------------------------------------------------


def test_required_lumens_grows_with_range_and_turbidity():
    clear, murky = WaterSpec(turbidity_ntu=1.0), WaterSpec(turbidity_ntu=8.0)
    light = LightSpec()
    assert required_lumens(1.0, clear, light) > required_lumens(0.5, clear, light)
    assert required_lumens(0.5, murky, light) > required_lumens(0.5, clear, light)
    # Ters: verilen lümen o menzilde tam `required_target_lux` üretmeli.
    need = required_lumens(0.5, murky, light)
    probe = LightSpec(lumens=need)
    got = probe.target_illuminance(0.5, murky.beam_attenuation)
    assert got == pytest.approx(light.required_target_lux, rel=1e-9)
    with pytest.raises(ValueError):
        required_lumens(0.0, clear, light)


def test_lumens_do_not_change_detection_range():
    """Doygunluk iddiası: kontrast lümenden **bağımsız**.

    Objeden dönen ışık da geri saçılma perdesi de lümenle aynı oranda
    ölçeklenir, yani oranları sabittir. Modelde lümen bu yüzden
    `apparent_contrast`e hiç girmez; bu test o yapısal seçimi kilitler.
    Lümen bir gün kontrasta girerse (ör. sensör gürültü tabanı
    eklenirse) bu test kırılır ve **kırılması gerekir**.
    """
    ranges = {
        lm: OpticalDetectionModel(
            camera=CameraSpec(altitude=0.5), light=LightSpec(lumens=lm)
        ).detection_range()
        for lm in (500.0, 3000.0, 12000.0)
    }
    assert len(set(round(r, 6) for r in ranges.values())) == 1
    assert ranges[3000.0] > 0.0


# --- olasılık modeli ---------------------------------------------------


def test_probability_is_step_size_independent():
    """Karar 149 korunuyor: `P(dt) = 1 - exp(-lambda*dt)`.

    Beklenen tespit süresi `1/lambda` ve Δt'den bağımsız. Bu, optik
    modelin zincire eklediği 6. adımın tek gerekçesidir.
    """
    model = OpticalDetectionModel(camera=CameraSpec(altitude=0.4))
    distance = 0.2
    lam = model.rate(distance, 0.0)
    assert lam > 0.0
    for dt in (0.001, 0.02, 0.5):
        assert model.probability(distance, 0.0, dt) == pytest.approx(-math.expm1(-lam * dt))
    assert model.expected_time(distance, 0.0) == pytest.approx(1.0 / lam)


def test_probability_falls_with_range_and_vanishes_outside_fov():
    model = OpticalDetectionModel(camera=CameraSpec(altitude=0.4))
    near = model.frame_probability(0.1, 0.0)
    far = model.frame_probability(0.45, 0.0)
    assert near > far
    # Aşağı bakan kamera her yöne aynı görür: yandaki obje pruvadakiyle eş,
    # koninin dışındaki (45° > 37,9°) her yönde görünmez.
    side = math.radians(89.0)
    assert model.frame_probability(0.1, side) == pytest.approx(near)
    assert model.frame_probability(0.4, 0.0) == model.frame_probability(0.4, side) == 0.0
    # Öne eğik kamera önünü görür, aynı uzaklıkta arkasını görmez.
    tilted = OpticalDetectionModel(camera=CameraSpec(altitude=0.4, tilt=math.radians(20.0)))
    assert tilted.frame_probability(0.2, 0.0) > 0.5
    assert tilted.frame_probability(0.2, math.pi) == 0.0
    assert model.rate(50.0, 0.0) == 0.0
    assert model.expected_time(50.0, 0.0) == math.inf


def test_detection_impossible_at_mission_profile_altitude():
    """Ölçülen sonuç, modelin en pahalı bulgusu.

    `MissionProfile.search_depth = 4.0` m ve saha `bottom_depth = 20.0`
    m, yani arama irtifası 16 m. Liman suyunda (6 NTU) 1.5 m irtifada
    bile tespit olasılığı sıfırdır; 16 m'de sormak bile gereksiz.
    Eski zamanlama vekili bunu gizliyordu çünkü yalnız **yatay**
    mesafeye bakıyor ve `visibility = 8.0` m varsayıyordu.
    """
    for altitude in (1.5, 2.0, 4.0):
        model = OpticalDetectionModel(camera=CameraSpec(altitude=altitude))
        assert model.detection_range() == 0.0, altitude
    close = OpticalDetectionModel(camera=CameraSpec(altitude=0.4))
    assert close.detection_range() > 0.2


def test_tilt_gain_saturates_at_the_contrast_limit():
    """Eğimin ölçülen etkisi ve **neden 20°'de durduğu**.

    Aşağı bakan koni 0.4 m irtifada yatayda yalnız 0.31 m'ye ulaşıyor;
    kontrast sınırı ise 0.51 m'de. Eğim koniyi öne yatırıp aradaki
    farkı kazandırıyor: 0° -> 20° arasında tespit menzili %70 artıyor.
    20°'den sonra koni zaten kontrast sınırına dayandığı için kazanç
    **duruyor**, ama yanal tarama `cos(egim)` ile küçülmeye devam
    ediyor. Yani takas tek yönlü hale geliyor ve optimum 15-30°'dir.
    """

    def model(deg: float) -> OpticalDetectionModel:
        return OpticalDetectionModel(camera=CameraSpec(altitude=0.4, tilt=math.radians(deg)))

    flat, best, over = model(0.0), model(20.0), model(40.0)
    assert best.detection_range() > 1.5 * flat.detection_range()
    assert over.detection_range() == pytest.approx(best.detection_range())
    # Kazanç durduktan sonra yalnız maliyet kalıyor.
    assert over.swath() < best.swath() < flat.swath()
    # Çok eğimde yakın alan kayboluyor: araç objenin üstünden geçerken
    # onu göremez hale gelir.
    assert model(60.0).frame_probability(0.05, 0.0) == 0.0
    assert flat.frame_probability(0.05, 0.0) > 0.5


def test_contrast_binds_before_resolution_in_harbour_water():
    """Liman suyunda **kontrast** sınırlıyor, çözünürlük değil.

    Obje boyunu iki katına çıkarmak tespit menzilini değiştirmiyor
    (piksel zaten fazlasıyla yeterli); obje kontrastını düşürmek
    menzili sıfırlıyor. Bu, "objeyi büyütsünler" beklentisinin neden
    boşa olduğunun ve `target.contrast` yer tutucusunun neden en
    tehlikeli bilinmeyen olduğunun ölçüsüdür.
    """
    base = OpticalDetectionModel(camera=CameraSpec(altitude=0.5))
    bigger = OpticalDetectionModel(target=TargetSpec(size=0.60), camera=CameraSpec(altitude=0.5))
    fainter = OpticalDetectionModel(
        target=TargetSpec(contrast=0.2), camera=CameraSpec(altitude=0.5)
    )
    assert bigger.detection_range() == pytest.approx(base.detection_range())
    assert fainter.detection_range() == 0.0


def test_false_positive_rate_rises_with_turbidity():
    clear = OpticalDetectionModel(water=WaterSpec(turbidity_ntu=1.0))
    murky = OpticalDetectionModel(water=WaterSpec(turbidity_ntu=8.0))
    assert murky.false_positive_rate() > clear.false_positive_rate()
    assert clear.false_positive_rate() > 0.0


def test_report_carries_source_tag():
    """Madde 7.3.2.3: her çıktı `source: sim` taşır."""
    report = OpticalDetectionModel().report()
    assert report["source"] == SOURCE_TAG == "sim"
    assert "placeholders" in report


# --- eski modelle uyum -------------------------------------------------


def test_optical_model_drives_existing_tracker():
    """`DetectionTracker` değişmeden çalışıyor (karar 403)."""
    model = OpticalDetectionModel(camera=CameraSpec(altitude=0.3), confirm_time=1.0)
    tracker = DetectionTracker(model)
    rng = np.random.default_rng(7)
    t, dt = 0.0, 0.02
    while t < 60.0 and not tracker.confirmed:
        tracker.step(t, dt, 0.15, 0.0, rng)
        t += dt
    assert tracker.confirmed
    assert tracker.first_detection_t is not None
    assert tracker.confirm_t >= tracker.first_detection_t + model.confirm_time - dt


def test_factory_default_keeps_old_behaviour():
    """Varsayılan kip `surrogate`: hiçbir mevcut ölçüm değişmez."""
    assert DETECTION_MODE == "surrogate"
    assert isinstance(make_detection_model(), DetectionModel)
    assert isinstance(make_detection_model("optical"), OpticalDetectionModel)
    with pytest.raises(ValueError):
        make_detection_model("kamera")


def test_specs_validate_their_inputs():
    with pytest.raises(ValueError):
        TargetSpec(size=0.0)
    with pytest.raises(ValueError):
        TargetSpec(contrast=1.5)
    with pytest.raises(ValueError):
        CameraSpec(width_px=0)
    with pytest.raises(ValueError):
        CameraSpec(altitude=0.0)
    with pytest.raises(ValueError):
        CameraSpec(contrast_th=0.0)
    with pytest.raises(ValueError):
        LightSpec(separation=-0.1)
    with pytest.raises(ValueError):
        LightSpec(separation_gain_max=0.5)
    with pytest.raises(ValueError):
        WaterSpec(kd_ratio=1.0)
