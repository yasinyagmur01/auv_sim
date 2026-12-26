"""Üretim görev yolu: konfigürasyon dosyalarından tam görev koşusu.

Bu dosyanın varlık gerekçesi, M11 bitince ortaya çıkan bir kusurdu.
Testler kendi **tutarlı** sensör takımını elle kuruyor (T29 beyan ile
gerçeğin eşleşmesini sınarken ikisini de elinde tutmak zorunda) ve o
takımla görev 397 saniyede 100/100 ile tamamlanıyordu. Üretim yolu ise
`configs/sensors/example_suite.yaml`'ı okuyor ve o dosya **kompanze
edilmeyen sapmalar** beyan ediyor: 390 nT hard-iron, 50 Pa derinlik
kalibrasyon artığı, 0.1 m derinlik kol kolu, 0.05 s DVL gecikmesi.
Filtrenin ölçüm kovaryansı yalnızca beyaz gürültüyü içerdiği için
artıklar NIS kapısını aşıyor, kapı reddediyor, reddetme sürüklenmeyi
büyütüyor ve filtre kilitleniyordu (karar 202).

**Kusur hiçbir kabul testinde görünmüyordu** çünkü hiçbiri üretim
yolunu koşmuyordu. Ders testin kendisinden daha genel: test altyapısından
çağrılabilen ama kullanıcının çağıramadığı bir yetenek, pratikte olmayan
bir yetenektir.
"""

from __future__ import annotations

import collections

import numpy as np
import pytest

from uwsim.autonomy import eskf as eskf_module
from uwsim.autonomy.nav import REJECT_CHANNELS
from uwsim.mission.run import (
    DEFAULT_SENSORS,
    MissionSetup,
    extra_sigma_from_sensors,
    mission_runner,
    run_mission,
)
from uwsim.mission.scoring import SCORE_ITEMS, TOTAL_GP
from uwsim.sensors.config import load_sensor_spec


@pytest.fixture(scope="module")
def sensor_spec():
    return load_sensor_spec(DEFAULT_SENSORS)


def count_gate(run_callable):
    """Kanal başına kabul/red sayar. Filtrede sayaç var ama koşu sonrası
    toplamı görmek için güncellemeyi sarmak daha doğrudan."""
    accepted: collections.Counter = collections.Counter()
    rejected: collections.Counter = collections.Counter()
    original = eskf_module.Eskf._update

    def spy(self, name, innovation, h, r_cov, gate):
        report = original(self, name, innovation, h, r_cov, gate)
        (accepted if report.accepted else rejected)[name] += 1
        return report

    eskf_module.Eskf._update = spy
    try:
        result = run_callable()
    finally:
        eskf_module.Eskf._update = original
    rates = {
        name: rejected[name] / max(accepted[name] + rejected[name], 1)
        for name in set(accepted) | set(rejected)
    }
    return result, rates


# --- Beyan edilmiş sapmaların σ'ya çevrilmesi ----------------------------


def test_every_declared_systematic_becomes_an_extra_sigma(sensor_spec):
    """Dosyadaki her sapma beyanı bir ek σ'ya dönüşür.

    Ölçülen değerler (ρ = 1025, g = 9.81, eğim p95 5°, ivme p95
    0.3 m/s², itki rms 20 N):

    | kanal | ek σ | nereden |
    |---|---|---|
    | derinlik | 0.0100 m | 50 Pa / ρg = 0.0050 m ⊕ 0.1·sin5° = 0.0087 m |
    | DVL | 0.0150 m/s | 0.05 s × 0.3 m/s² |
    | mag | 394 nT | ‖(300,−150,200)‖ = 390 ⊕ 2.69×20 = 54 |
    | GPS | 1.50 m | `sigma_corr` beyanı |
    """
    extra = extra_sigma_from_sensors(sensor_spec, rho=1025.0, g=9.81)
    assert extra["depth"] == pytest.approx(0.0100343, rel=1e-3)
    assert extra["dvl"] == pytest.approx(0.015, rel=1e-6)
    assert extra["mag"] == pytest.approx(394.208, rel=1e-3)
    assert extra["gnss"] == pytest.approx(1.5, rel=1e-6)

    # Manyetometre ek σ'sı beyaz gürültüden iki mertebe büyük: beyan
    # edilen hard-iron, filtreye söylenen doğruluğun 59 katı.
    white = 30.0 / np.sqrt(20.0)
    assert extra["mag"] / white > 50.0


def test_an_undeclared_systematic_produces_no_channel(tmp_path):
    """Beyan edilmemiş sapma için kanal **hiç** görünmez.

    Sıfır eklemek de bir iddiadır: "bu sensörün sapması yok". Dosya
    öyle demiyorsa kod da dememeli.
    """
    path = tmp_path / "temiz.yaml"
    path.write_text(
        """name: temiz
sensors:
  imu:
    type: imu
    rate_hz: {value: 200.0, unit: Hz, source: "test"}
    gyro:
      noise_density: {value: 1.75e-4, unit: dimensionless, source: "test"}
      bias_density: {value: 1.0e-5, unit: dimensionless, source: "test"}
    accel:
      noise_density: {value: 9.81e-4, unit: dimensionless, source: "test"}
      bias_density: {value: 1.0e-4, unit: dimensionless, source: "test"}
  depth:
    type: depth
    rate_hz: {value: 20.0, unit: Hz, source: "test"}
    noise_density: {value: 20.0, unit: dimensionless, source: "test"}
""",
        encoding="utf-8",
    )
    spec = load_sensor_spec(path)
    assert extra_sigma_from_sensors(spec, rho=1025.0, g=9.81) == {}


def test_the_filter_config_is_derived_from_the_sensor_file(sensor_spec):
    """Filtre gürültüleri dosyadan okunur, elle yazılmaz (karar 199)."""
    from uwsim.autonomy.nav import eskf_config_from_sensors

    config = eskf_config_from_sensors(sensor_spec)
    # Dosyanın beyan ettiği değerler; test harness'ının kendi takımı
    # başka sayılar kullanıyor ve karışmamaları gerekiyor.
    assert config.gyro_density == pytest.approx(1.75e-4)
    assert config.accel_density == pytest.approx(1.2e-3)
    assert config.gyro_bias_density == pytest.approx(5.0e-6)
    assert config.accel_bias_density == pytest.approx(2.0e-5)
    # Başlangıç kovaryansı sensörden okunamaz; override ile verilir.
    assert eskf_config_from_sensors(sensor_spec, p0_position=2.0).p0_position == 2.0


def test_a_missing_noise_density_is_refused(tmp_path):
    """Beyan edilmemiş IMU gürültüsü **hata verir**, sıfır sayılmaz.

    Sıfır kabul etmek filtreye "IMU kusursuz" demek olurdu ve kovaryans
    hiç büyümezdi: filtre hiçbir düzeltmeye ihtiyaç duymadığını sanır.
    """
    from uwsim.autonomy.nav import eskf_config_from_sensors

    path = tmp_path / "eksik.yaml"
    path.write_text(
        """name: eksik
sensors:
  imu:
    type: imu
    rate_hz: {value: 200.0, unit: Hz, source: "test"}
    gyro:
      bias_density: {value: 1.0e-5, unit: dimensionless, source: "test"}
    accel:
      noise_density: {value: 9.81e-4, unit: dimensionless, source: "test"}
      bias_density: {value: 1.0e-4, unit: dimensionless, source: "test"}
""",
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="beyan edilmemiş"):
        eskf_config_from_sensors(load_sensor_spec(path))


# --- Kapı kilitlenmesi: kusurun kendisi ----------------------------------


@pytest.mark.slow
def test_the_gate_does_not_lock_out_on_the_production_path():
    """Hiçbir kanalın red oranı küçük kalmalı.

    Ölçüm (tam 600 s görev, sapmalar σ'ya katıldıktan sonra):
    derinlik **%0.0**, DVL **%0.2**, manyetometre **%0.0**.
    Düzeltmeden önce aynı koşuda %30 / %85 / %26 idi.

    Eşik %5: kapı gerçek aykırı değerleri reddetmeye devam etmeli
    (reddetmeyi tamamen kapatmak kapıyı anlamsız yapar), ama bir
    kanalın sistematik olarak dışlanması kusurdur.
    """
    _, rates = count_gate(lambda: run_mission(duration=250.0))
    assert rates, "hiç güncelleme yapılmadı"
    for name, rate in sorted(rates.items()):
        assert rate < 0.05, f"{name} red oranı {rate:.3f}; kapı kanalı dışlıyor\n{rates}"


@pytest.mark.slow
def run_without_declared_sigma(*, reacquire: bool):
    """Beyan edilen sapmaları yok sayan koşu; `reacquire` seçilebilir.

    İki anahtar da **test tarafında** çevriliyor, üretim kodu
    değişmiyor:

    * `extra_sigma_from_sensors -> {}`: dosyada beyan edilen ama
      kompanze edilmeyen sapmalar ölçüm kovaryansına katılmaz. Bu,
      karar 202'den **önceki** hâldir.
    * `reacquire_gap -> inf`: yeniden kilitlenme yolu kapanır.
      `_reacquire` boşluğu `reacquire_gap` ile karşılaştırıp erken
      dönüyor, yani sonsuz eşik şişirmeyi hiç tetiklemiyor ve
      `n_inflated` hiç artmıyor. Yapıcı parametresi zaten var; kodda
      yeni bir anahtar açılmadı.

    Returns:
        `(MissionRun, kanal başına red oranı, kanal başına şişirme sayısı)`.
    """
    import math

    import uwsim.mission.run as run_module
    from uwsim.autonomy.nav import EskfEstimator as RealEstimator

    built: list = []

    class Estimator(RealEstimator):  # type: ignore[misc, valid-type]
        def __init__(self, *args, **kwargs):
            if not reacquire:
                kwargs["reacquire_gap"] = math.inf
            super().__init__(*args, **kwargs)
            built.append(self)

    original_sigma = run_module.extra_sigma_from_sensors
    run_module.extra_sigma_from_sensors = lambda *a, **k: {}
    run_module.EskfEstimator = Estimator
    try:
        result, rates = count_gate(lambda: run_mission(duration=250.0))
    finally:
        run_module.extra_sigma_from_sensors = original_sigma
        run_module.EskfEstimator = RealEstimator

    return result, rates, dict(built[-1].n_inflated)


@pytest.mark.slow
def test_ignoring_the_declared_bias_reproduces_the_lock_out():
    """**Testin boş olmadığının kanıtı:** sapmayı yok sayınca kilitlenir.

    Aynı koşu, tek fark `extra_sigma`nın boşaltılması. Bu, düzeltmeden
    önceki hâl. Beklenen: DVL red oranı eşiğin kat kat üstünde ve yatay
    konum hatası onlarca metre.

    **Yeniden kilitlenme bilerek kapatılıyor** (karar 235). Bu testin
    ölçtüğü olgu -- "beyan edilen sapmayı ölçüm kovaryansına katmamak
    filtreyi kilitler" -- `reacquire` yolu **olmadan** tanımlıdır.
    T47/T48 o yolu ekledikten sonra kilitlenme kendiliğinden kırılıyor
    (DVL reddi 0.30 yerine 0.0575) ve test, sapma disiplini bozulsa
    bile sessiz kalır hâle geliyordu. Kapatmak eşik kırpmak değil:
    ölçülen olgu değişmedi, onu maskeleyen ikinci bir mekanizma
    devre dışı bırakıldı. O mekanizmanın **kendisi**
    `test_the_reacquire_path_breaks_the_lock_out` ile ayrıca ölçülüyor.
    """
    result, rates, inflated = run_without_declared_sigma(reacquire=False)

    assert not inflated, f"yeniden kilitlenme kapalı olmalıydı: {inflated}"
    assert rates["dvl"] > 0.30, f"sapma yok sayılınca DVL reddi beklenirdi: {rates}"
    channels = result.result.channels
    error = channels["nav.p_n"].values[:, :2] - channels["truth.p_n"].values[:, :2]
    horizontal = np.hypot(error[:, 0], error[:, 1])
    assert horizontal.max() > 10.0, f"sürüklenme beklenirdi, maks {horizontal.max():.2f} m"


@pytest.mark.slow
def test_the_reacquire_path_breaks_the_lock_out():
    """Yeniden kilitlenme yolu kilitlenmeyi **kırıyor** (karar 235).

    Yukarıdaki testin tersi: aynı bozuk koşu, tek fark `reacquire_gap`.
    Kabul edilen son güncellemeden beri geçen boşluk eşiği aştıkça ilgili
    blok `max_inflation`a (50×) kadar şişiriliyor, NIS kapısı genişliyor
    ve reddedilen kanal yeniden kilitleniyor.

    Ölçüm (250 s, tohum 1, `extra_sigma` boşaltılmış):

    | yeniden kilitlenme | DVL red oranı | `n_inflated` |
    |---|---|---|
    | kapalı | > 0.30 | {} |
    | açık | 0.0575 | {"dvl": 20} |

    Bu, T47/T48 işinin çalıştığının kanıtıdır ve ayrı bir test olmak
    zorunda: tek testle iki olgu birden ölçülemez. Biri filtrenin beyan
    disiplinine bağlı olduğunu, öteki o disiplin bozulduğunda yeniden
    kilitlenmenin kurtardığını sabitliyor.
    """
    _, locked, no_inflation = run_without_declared_sigma(reacquire=False)
    _, recovered, inflated = run_without_declared_sigma(reacquire=True)

    assert not no_inflation
    assert inflated.get("dvl", 0) > 0, f"yeniden kilitlenme hiç tetiklenmedi: {inflated}"
    # Kırılma **niteliksel**: kapıyı aşan bir red oranı eşiğin altına
    # iniyor. Eşik sayısı değil, iki hâl arasındaki oran sınanıyor.
    assert recovered["dvl"] < 0.5 * locked["dvl"], (
        f"yeniden kilitlenme reddi düşürmedi: açık {recovered['dvl']:.4f} vs "
        f"kapalı {locked['dvl']:.4f}"
    )
    assert recovered["dvl"] < 0.30, f"kilitlenme kırılmalıydı: {recovered['dvl']:.4f}"


def test_the_rejection_counter_is_reported():
    """Red sayısı kanal olarak raporlanır (karar 201).

    Bu kusur yalnızca elle enstrümantasyonla bulundu: bütün DVL
    güncellemelerini reddeden bir filtre, kanallarda DVL'si hiç olmayan
    bir filtreyle **birebir aynı** görünüyordu.
    """
    run = run_mission(duration=12.0, log_interval=0.5)
    channel = run.result.channels["nav.n_rejected"]
    assert channel.values.shape[1] == len(REJECT_CHANNELS)
    assert np.all(channel.values >= 0.0)
    # Sayaç monoton artar: red sayısı azalamaz.
    assert np.all(np.diff(channel.values, axis=0) >= 0.0)


# --- Tam görev ------------------------------------------------------------


@pytest.mark.slow
def test_the_production_mission_scores_every_item():
    """Konfigürasyon dosyalarından koşan görev tam puan alır.

    Ölçüm: görev **370.66 s**'de tamamlandı, 218.8 s kaldı,
    GP 100/100, SP 36.47. Yatay konum hatası 0.55 m (düzeltmeden önce
    104 m).

    Bu testin eşiği puan, süre değil: süre eşiği koymak her küçük
    iyileştirmede testi kırar ve ölçümü belgeye yazmak zaten o işi
    görüyor.
    """
    run = run_mission()
    assert run.card.gp == pytest.approx(TOTAL_GP), run.summary()
    for item in SCORE_ITEMS:
        assert run.card.earned[item.key], f"{item.key} alınmadı\n{run.summary()}"
    assert run.card.sp > 0.0
    assert run.card.remaining > 0.0


def test_the_campaign_runner_plugs_in():
    """M11 kampanyası artık **gerçek** koşucuyla çalışabilir (karar 179).

    Kampanya modülünün simülatörü görmediği doğrulanıyor: koşucu dışarıdan
    enjekte ediliyor ve deneme tarifi yalnızca sayı taşıyor.
    """
    from uwsim.verify.campaign import MissionTrial

    runner = mission_runner(MissionSetup(duration=12.0, log_interval=0.5))
    card = runner(MissionTrial(seed=3, overrides=(("d_lin[2]", 95.0),)))
    assert card.gp == 0.0  # 12 saniyede görev bitmez
    assert set(card.earned) == {item.key for item in SCORE_ITEMS}


# --- Hard-iron kestirimi (18 durum) --------------------------------------


def test_the_fifteen_state_path_is_untouched():
    """`estimate_mag_bias` kapalıyken filtre **birebir** eski filtredir.

    T29'un bütün ölçümleri 15 durumlu yola ait; o yol değişirse hepsi
    yeniden doğrulanmak zorunda kalırdı. Test boyutu, serbestlik
    derecesini ve `b_m`'in hiç dokunulmadığını sınıyor.
    """
    from uwsim.autonomy.eskf import N_ERROR, N_ERROR_MAG, Eskf, EskfConfig, NominalState

    field = np.array([25480.0, 2453.0, 39417.0])
    plain = Eskf(EskfConfig(), NominalState())
    assert plain.p.shape == (N_ERROR, N_ERROR)
    plain.propagate(np.zeros(3), np.array([0.0, 0.0, -9.81]), 0.01)
    report = plain.update_magnetometer(field * 1.01, field, 50.0)
    assert report.dof == 2, "15 durumlu yolda ölçüm 2 dof olmalı (karar 91)"
    assert np.array_equal(plain.nominal.b_m, np.zeros(3))

    biased = Eskf(EskfConfig(estimate_mag_bias=True), NominalState())
    assert biased.p.shape == (N_ERROR_MAG, N_ERROR_MAG)
    biased.propagate(np.zeros(3), np.array([0.0, 0.0, -9.81]), 0.01)
    report = biased.update_magnetometer(field * 1.01, field, 50.0)
    assert report.dof == 3, "sapma kestirilirken ölçüm 3 dof olmalı (karar 212)"
    assert np.any(biased.nominal.b_m != 0.0), "sapma hiç güncellenmedi"


def test_the_hard_iron_is_observable_only_through_rotation():
    """Sapmanın hangi bileşeninin gözlemlenebilir olduğu **ölçülür**.

    Araç yöneldikçe `Rᵀ·m_n` bir koni tarar, `b_m` gövdede sabit kalır;
    dönme sapmanın üç bileşenini de ayrıştırır. Ölçüm (60 s, 0.3 rad/s
    yaw): `σ_bm/σ₀` eksen başına 0.008 / 0.007 / 0.005 ve kestirim
    `[300.8, −150.5, 200.9]` -- gerçek `[300, −150, 200]`.

    **Dönme yokken bir bileşen gözlemlenebilir kalır ve hangisi
    olduğu karar 212'nin gerekçesidir:** `b_m` bloğunun kovaryansının
    özdeğerlerinin kökü 0.004 / 0.944 / 0.950 çıkıyor, yani **bir** yön
    çözülüyor, iki yön çözülmüyor. Çözülen yön tam olarak gövdedeki alan
    doğrultusu (hizalanma |cos| = 0.999993): vektörün **boyu**, yani
    2 dof'lu normalize formülasyonun attığı bilgi. Radyal bileşen 1 nT
    hassasiyetle bulunuyor (323.5 vs 322.6 nT) ama teğet düzlemdeki hata
    180 nT kalıyor.
    """
    from uwsim.autonomy.eskf import IDX_BM, Eskf, EskfConfig, NominalState
    from uwsim.core.frames import quat_from_euler, rotation_matrix

    field = np.array([25480.0, 2453.0, 39417.0])
    truth_bias = np.array([300.0, -150.0, 200.0])

    def run(rate_z: float):
        config = EskfConfig(estimate_mag_bias=True, p0_mag_bias=500.0)
        filt = Eskf(config, NominalState())
        rng = np.random.default_rng(5)
        dt, yaw = 0.02, 0.0
        for _ in range(3000):
            yaw += rate_z * dt
            filt.propagate(np.array([0.0, 0.0, rate_z]), np.array([0.0, 0.0, -9.81]), dt)
            measured = rotation_matrix(quat_from_euler(0.0, 0.0, yaw)).T @ field + truth_bias
            filt.update_magnetometer(measured + rng.normal(0.0, 30.0, 3), field, 30.0)
        block = filt.p[IDX_BM, IDX_BM]
        values, vectors = np.linalg.eigh(block)
        return np.sqrt(values) / config.p0_mag_bias, vectors, filt.nominal.b_m

    # Dönerken: üç yön de çözülür ve sapma bulunur.
    turning, _, estimate = run(0.3)
    assert np.all(turning < 0.02), f"dönerken üç yön de çözülmeli: {np.round(turning, 4)}"
    assert np.linalg.norm(estimate - truth_bias) < 5.0, f"kestirim {np.round(estimate, 1)}"

    # Dururken: bir yön çözülür, iki yön çözülmez.
    still, vectors, estimate = run(0.0)
    assert still[0] < 0.02, f"radyal yön dururken de çözülmeli: {still[0]:.4f}"
    assert np.all(still[1:] > 0.8), f"iki yön çözülmemeli: {np.round(still, 3)}"

    # Çözülen yön **alan doğrultusudur**: karar 212'nin tam gerekçesi.
    observable = vectors[:, 0] / np.linalg.norm(vectors[:, 0])
    unit_field = field / np.linalg.norm(field)
    assert abs(float(observable @ unit_field)) > 0.999, (
        f"gözlemlenebilir yön alan doğrultusu olmalı: {np.round(observable, 3)} vs "
        f"{np.round(unit_field, 3)}"
    )
    radial_error = abs(float((estimate - truth_bias) @ unit_field))
    tangential = estimate - truth_bias - float((estimate - truth_bias) @ unit_field) * unit_field
    assert radial_error < 10.0, f"radyal bileşen bulunmalı, hata {radial_error:.1f} nT"
    assert np.linalg.norm(tangential) > 50.0, "teğet bileşen dururken bulunamaz"


def test_the_estimate_recovers_the_declared_hard_iron():
    """Kestirim, dosyada beyan edilen sapmayı bulur.

    Ölçüm (tam görev): `[352.1, −154.4, 208.4]` nT. Gerçek statik
    hard-iron `[300, −150, 200]`; fazlalık itici akımı kuplajının
    soğurulmuş kısmı (itki rms ~20 N × 2.69 nT/N). Eşik gevşek tutuldu
    çünkü kuplaj zamanla değişen bir terim ve sabit bir sapmaya tam
    oturmaz.
    """
    run = run_mission(MissionSetup(estimate_mag_bias=True, duration=250.0))
    estimate = run.result.channels["nav.b_m"].values[-1]
    declared = np.array([300.0, -150.0, 200.0])
    assert np.linalg.norm(estimate - declared) < 0.35 * np.linalg.norm(declared), (
        f"kestirim {np.round(estimate, 1)}, beyan {declared}"
    )


@pytest.mark.slow
def test_estimating_the_bias_beats_ignoring_it_but_loses_to_calibration(tmp_path):
    """**Kestirim kalibrasyonun yerine geçer, yanına gelmez** (karar 214, 234).

    Ölçüm (250 s görev, 4 m kare ve döngüsel arama deseni; kararlar
    227, 232, 233 sonrası):

    | seçenek | yatay ort | yaw rms |
    |---|---|---|
    | taban | 0.3452 m | 0.4376° |
    | kestirim | 0.0485 m | 0.1653° |
    | kalibre | 0.0526 m | 0.1242° |
    | kalibre + kestirim | 0.0486 m | 0.1614° |

    Son satır testin asıl konusu: kalibre bir sensörde kestirimi açmak
    sonucu **kötüleştiriyor**. İhtiyaç duyulmayan durum bedava değildir.
    Eski yazımda bu satır docstring'de vardı ama **hiç sınanmıyordu**;
    artık sınanıyor.

    İddia **yaw rms üzerinden** sınanıyor, yatay konum üzerinden değil.
    Hard-iron doğrudan kerterizi bozar; yatay konum onun aşağı akıştaki
    ve çok daha gürültülü bir izdüşümüdür. 10 m'lik kare varsayımıyla
    ölçülen eski tabloda ikisi aynı sıralamayı veriyordu (kalibre
    0.091 m / 0.081° < kestirim 0.105 m / 0.115°); 4 m'lik karede
    **konumdaki sıralama çöktü** (0.0526 m vs 0.0485 m, kestirim lehine
    %8) ama yaw'daki sıralama %33 payla ayakta. Mekanizma karar 212'nin
    kendi gerekçesi: hard-iron yalnız dönerken gözlemlenebilir, 4 m'lik
    karedeki sıkı döngüsel desen aracı sürekli döndürüyor ve kestirim
    doyuyor. Konum sıralaması bu yüzden **sınanmıyor** -- eşik kırpmak
    yerine ölçülen büyüklük değiştirildi (karar 234).
    """
    import pathlib

    source = pathlib.Path(DEFAULT_SENSORS).read_text(encoding="utf-8")
    calibrated = source.replace("value: [300.0, -150.0, 200.0]", "value: [0.0, 0.0, 0.0]")
    assert calibrated != source, "hard-iron satırı bulunamadı"
    path = tmp_path / "kalibre.yaml"
    path.write_text(calibrated, encoding="utf-8")

    def metrics(setup) -> tuple[float, float]:
        """`(yatay hata ortalaması, yaw rms)`; ikisi de kestirim-gerçek farkı.

        Koşu nesnesi her çağrıdan **sonra** bırakılıyor: bu test dört
        görev koşuyor ve dosyanın öteki testleriyle aynı süreçte, dolu
        bir kayıt tamponu taşıyarak ilerlemek `MemoryError` verdi
        (ölçüldü). Sayılara dokunmayan tek çözüm bu; kayıt aralığını
        seyreltmek docstring'deki ölçümü değiştirirdi.
        """
        import gc

        run = run_mission(setup)
        channels = run.result.channels
        error = channels["nav.p_n"].values[:, :2] - channels["truth.p_n"].values[:, :2]
        horizontal = float(np.mean(np.hypot(error[:, 0], error[:, 1])))
        yaw = channels["nav.euler"].values[:, 2] - channels["truth.euler"].values[:, 2]
        yaw = np.arctan2(np.sin(yaw), np.cos(yaw))
        yaw_rms = float(np.degrees(np.sqrt(np.mean(yaw**2))))
        del channels, error, yaw, run
        gc.collect()
        return horizontal, yaw_rms

    base_xy, base_yaw = metrics(MissionSetup(duration=250.0))
    est_xy, est_yaw = metrics(MissionSetup(duration=250.0, estimate_mag_bias=True))
    cal_xy, cal_yaw = metrics(MissionSetup(duration=250.0, sensors=str(path)))
    both_xy, both_yaw = metrics(
        MissionSetup(duration=250.0, sensors=str(path), estimate_mag_bias=True)
    )

    # 1) Sapmayı ele almak -- hangi yolla olursa olsun -- tabanı kat kat
    #    iyileştirir. Bu testin boş olmadığının kanıtı.
    assert est_xy < 0.6 * base_xy, f"kestirim tabanı iyileştirmeli: {est_xy:.3f}/{base_xy:.3f}"
    assert cal_xy < 0.6 * base_xy, f"kalibrasyon tabanı iyileştirmeli: {cal_xy:.3f}/{base_xy:.3f}"
    assert est_yaw < 0.6 * base_yaw, f"kestirim yaw'ı iyileştirmeli: {est_yaw:.3f}/{base_yaw:.3f}"

    # 2) Karar 214'ün çekirdeği: kalibrasyon kestirimden **iyi**, ve bu
    #    hard-iron'ın doğrudan bozduğu büyüklükte ölçülüyor.
    assert cal_yaw < est_yaw, (
        f"kalibrasyon kestirimden iyi olmalı: {cal_yaw:.3f}° vs {est_yaw:.3f}°"
    )

    # 3) İhtiyaç duyulmayan durum bedava değildir: kalibre bir sensörde
    #    kestirimi açmak kerterizi kötüleştirir.
    assert both_yaw > cal_yaw, (
        f"gereksiz durum bedava çıktı: kalibre+kestirim {both_yaw:.3f}° vs kalibre {cal_yaw:.3f}°"
    )

    # 4) Yatay konumdaki sıralama 4 m'lik karede **çöktü** ve bu bir
    #    bulgudur, gizlenmez: test onu sınamıyor ama ölçümü rapora
    #    taşıyor, böylece geri geldiğinde de görünür.
    assert abs(cal_xy - est_xy) < 0.25 * min(cal_xy, est_xy), (
        f"konum sıralaması beklenmedik biçimde ayrıştı: kalibre {cal_xy:.4f} m vs "
        f"kestirim {est_xy:.4f} m -- karar 234 yeniden ölçülmeli"
    )
