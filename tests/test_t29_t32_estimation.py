"""T29-T32: filtre tutarlılığı, DVL'in değeri, gözlemlenebilirlik, kestirim altında kontrol.

M9'un kabul testleri. Hepsinin ortak yanı, filtrenin **ne bilmediğini de
doğru bilmesini** sınamak: bir kestirimcinin ortalama hatası küçük olabilir
ve yine de yanlış olabilir, eğer kovaryansı yalan söylüyorsa.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest_control import (
    eskf_config,
    eskf_estimator,
    noisy_sensors,
    oscillation_amplitude,
    sample_initial_nominal,
    write_sea,
)
from uwsim.autonomy.control import ControlReference
from uwsim.autonomy.stack import FixedReference, ScheduledReference
from uwsim.verify.filter_consistency import NeesMonitor, chi2_band, evaluate, nis_result


@pytest.fixture(scope="module")
def sea(tmp_path_factory):
    return write_sea(tmp_path_factory.mktemp("sea_nav"))


@pytest.fixture(scope="module")
def cross_current(tmp_path_factory):
    return write_sea(tmp_path_factory.mktemp("cur_nav"), name="cur", current=(0.0, 0.3, 0.0))


def nav_run(
    env_path,
    guidance,
    duration,
    *,
    z0=5.0,
    seed=1,
    dvl=True,
    mag=True,
    altimeter=False,
    config=None,
    filter_config=None,
    nominal0=None,
    nees_skip=None,
    monitor_imu=True,
):
    """ESKF'li kapalı döngü koşusu; `(sonuç, kestirimci, izleyici, imu)` döner.

    `filter_config` ayrı verilirse filtre **sensörden farklı** bir beyanla
    çalışır: T29'un bozma senaryosu.
    """
    from tests.conftest_control import build, closed_loop

    env, veh, bank = build(env_path)
    sensors, imu = noisy_sensors(dvl=dvl, mag=mag, altimeter=altimeter)
    truth_config = config or eskf_config()
    estimator = eskf_estimator(
        filter_config or truth_config,
        nominal0
        if nominal0 is not None
        else sample_initial_nominal(truth_config, z0, np.random.default_rng(10_000 + seed)),
        dvl=dvl,
        mag=mag,
        altimeter=altimeter,
    )
    monitor = NeesMonitor(
        estimator,
        imu=imu if monitor_imu else None,
        skip=duration - 0.5 if nees_skip is None else nees_skip,
    )
    result, _ = closed_loop(
        env,
        veh,
        bank,
        guidance,
        duration=duration,
        z0=z0,
        sensors=sensors,
        seed=seed,
        estimator=estimator,
        plant=(monitor,),
        log_interval=0.1,
    )
    return result, estimator, monitor, imu


CRUISE = FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.5))


# --- T29: filtre tutarlılığı (NEES) --------------------------------------


def test_t29_nees_is_consistent_over_a_monte_carlo_set(sea):
    """`N` tohumlu Monte Carlo'da NEES χ² %95 bandında.

    Protokol önemli: her koşuda `x̂₀ ~ N(x₀, P₀)` örneklenir. Filtreyi
    gerçek durumda başlatmak testi anlamsız kılar.

    Ayrıca her koşudan **tek** örnek alınır (son an). Ardışık NEES
    örnekleri bağımsız değildir; tek koşudan yüz örnek alıp bağımsız saymak
    bandı haksız biçimde daraltır.
    """
    samples = [nav_run(sea, CRUISE, 30.0, seed=seed)[2].nees[-1] for seed in range(1, 9)]
    result = evaluate(samples, dof=15)
    assert result.consistent, f"NEES tutarsız: {result}"


@pytest.mark.parametrize(
    ("factor", "expected"),
    [(0.1, "iyimser"), (10.0, "karamsar")],
)
def test_t29_a_corrupted_noise_declaration_breaks_consistency(sea, factor, expected):
    """**Testin boş olmadığının kanıtı**: beyan bozulunca NEES bandı terk eder.

    Ölçülen değerler: doğru beyanla 15.5 (band [11.4, 19.0]), beyan 10 kat
    küçükken 146.1 (iyimser), 10 kat büyükken 7.5 (karamsar). Yani test
    her iki yönde de duyarlı.
    """
    truth = eskf_config()
    corrupted = eskf_config(
        gyro_density=truth.gyro_density * factor,
        accel_density=truth.accel_density * factor,
    )
    samples = []
    for seed in range(1, 9):
        _, _, monitor, _ = nav_run(
            sea,
            CRUISE,
            30.0,
            seed=seed,
            config=truth,
            filter_config=corrupted,
            nominal0=sample_initial_nominal(truth, 5.0, np.random.default_rng(10_000 + seed)),
        )
        samples.append(monitor.nees[-1])
    result = evaluate(samples, dof=15)
    assert not result.consistent, f"bozulmuş beyan yakalanmadı: {result}"
    assert expected in result.verdict, f"yanlış yönde bozulma: {result}"


def test_t29_nis_is_consistent_for_every_channel(sea):
    """Her ölçüm kanalının NIS'i bandında.

    NIS'in NEES'ten farkı gerçek durum gerektirmemesidir: aynı ölçüt
    sahada da hesaplanabilir. İkisini birlikte raporlamak gerekir -- NIS
    tutarlı ama NEES tutarsızsa ölçüm modelleri doğru, süreç gürültüsü
    yanlıştır.
    """
    _, estimator, _, _ = nav_run(sea, CRUISE, 60.0, seed=4)
    for channel, dof in (("depth", 1), ("dvl", 3), ("mag", 2)):
        result = nis_result(estimator.filter, channel)
        assert result.dof == dof, f"{channel} serbestlik derecesi {result.dof}, beklenen {dof}"
        assert result.consistent, f"{channel} NIS tutarsız: {result}"


def test_t29_the_magnetometer_measurement_has_two_degrees_of_freedom(sea):
    """Normalize edilmiş yön ölçümü 2 serbestlik derecelidir, 3 değil.

    Birim küre üzerindeki bir nokta iki serbestlik derecesine sahiptir ve
    `H = [m̂]×` matrisinin sıfır uzayı tam olarak `m̂`dir. Üç bileşeni
    olduğu gibi vermek NIS ortalamasını 2.02'ye düşürüyordu (dof 3
    beklenirken) ve filtre haksız yere "karamsar" damgası alıyordu.
    """
    from uwsim.autonomy.eskf import Eskf, tangent_basis
    from uwsim.sensors.magnetometer import field_ned

    filt = Eskf(eskf_config())
    field = field_ned()
    report = filt.update_magnetometer(
        filt.nominal.rotation.T @ field, field, 50.0 / np.linalg.norm(field)
    )
    assert report.dof == 2

    # Teğet taban gerçekten ortonormal ve dik olmalı.
    unit = field / np.linalg.norm(field)
    basis = tangent_basis(unit)
    assert basis.shape == (2, 3)
    assert np.allclose(basis @ basis.T, np.eye(2), atol=1e-12)
    assert np.allclose(basis @ unit, np.zeros(2), atol=1e-12)


def test_t29_an_absurd_magnetometer_sigma_is_refused():
    """σ/|m| < 1e-5 kabul edilmez: daima birim hatasıdır.

    Alan vektörü "tutarlı herhangi bir birimde" kabul edildiği için (nT ya
    da T), σ'yı yanlış birimde vermek kolaydır. nT cinsinden bir alana
    tesla cinsinden σ verildiğinde oran 1e-11 oluyor, güncelleme katı bir
    kısıta dönüşüyor, kovaryans tekilleşiyor ve NEES 6e8'e çıkıyordu.
    """
    from uwsim.autonomy.eskf import Eskf
    from uwsim.sensors.magnetometer import field_ned

    filt = Eskf(eskf_config())
    field = field_ned()
    with pytest.raises(ValueError, match="birim hatasıdır"):
        filt.update_magnetometer(filt.nominal.rotation.T @ field, field, 5e-7 / 47000.0)


def test_t29_chi2_band_narrows_with_more_runs():
    """Bant `N` ile daralır: üç koşuyla tutarlılık iddia edilemez.

    Karar 53'ün aynı mantığı (`σ`nın kendi bağıl hatası `1/√(2(N−1))`):
    az örnekle her şey tutarlı görünür.
    """
    narrow = chi2_band(15, n_samples=100)
    wide = chi2_band(15, n_samples=3)
    assert (wide[1] - wide[0]) > 3.0 * (narrow[1] - narrow[0])
    assert narrow[0] < 15.0 < narrow[1]
    assert wide[0] < 15.0 < wide[1]


def test_t29_nees_uses_the_correlation_form(sea):
    """NEES, kovaryansın köşegeniyle ölçeklenerek hesaplanır.

    `P`nin birim aralığı çok geniş (yatay konumda metre, pitch hatasında
    1e-4 rad); doğrudan ters alma çift duyarlıkta anlamsızlaşır. Aynı
    değer, ölçekten arındırılmış biçimde hesaplandığında elde edilmeli.
    """
    from uwsim.autonomy.eskf import mahalanobis_squared

    rng = np.random.default_rng(0)
    scales = np.array([1e3, 1.0, 1e-4, 1e-6])
    a = rng.normal(size=(4, 4))
    base = a @ a.T + 4.0 * np.eye(4)
    cov = np.outer(scales, scales) * base
    error = scales * rng.normal(size=4)
    direct = float(error @ np.linalg.solve(cov, error))
    assert mahalanobis_squared(error, cov) == pytest.approx(direct, rel=1e-8)


# --- T30: DVL'in değeri ---------------------------------------------------


def test_t30_dvl_dominates_submerged_position_accuracy(sea):
    """DVL açık / kapalı: yatay konum **sürüklenmesi** ve filtrenin σ'sı.

    Ölçüt mutlak RMSE değil, **sürüklenme** olmak zorunda. Başlangıç
    durumu `P₀`dan örneklendiği için (T29'un protokolü) filtre 0.5 m
    mertebesinde bir sabit yatay kaymayla başlar ve GNSS olmadığı için o
    kaymayı asla düzeltemez -- yatay konum dalgınken gözlemlenemez. İlk
    yazımda eşik mutlak RMSE'ye konmuştu ve test 0.548 m ölçüp düştü;
    kod haklıydı, o 0.5 m başlangıç kaymasının kendisiydi.

    Ölçüm (3 dakika dalgın seyir, 0.6 m/s):

    * DVL açık:   yatay hata 5. saniyeden 180. saniyeye neredeyse sabit,
      filtre σ'sı 0.5 -> 0.73 m (ölü hesap, hız yardımıyla yavaş)
    * DVL kapalı: yatay hata 100 m mertebesine büyür, σ 554 m

    Asıl mesele hatanın büyümesi değil, filtrenin bunu **bilmesi**:
    σ'sı da büyüyor, yani görev katmanı "nerede olduğumu bilmiyorum"
    bilgisini alıyor. Hatayı büyütüp belirsizliği küçük tutan filtre
    tehlikeli olandır.
    """
    duration = 180.0
    cruise = FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.6))
    with_dvl = nav_run(sea, cruise, duration, seed=11, dvl=True, nees_skip=5.0)
    without = nav_run(sea, cruise, duration, seed=11, dvl=False, nees_skip=5.0)

    def drift(monitor):
        """Yatay hatanın baştan sona büyümesi (m)."""
        errors = np.asarray(monitor.errors)[:, 0:2]
        magnitude = np.linalg.norm(errors, axis=1)
        return float(magnitude[0]), float(magnitude[-1])

    start_on, end_on = drift(with_dvl[2])
    start_off, end_off = drift(without[2])
    sigma_on = float(np.linalg.norm(with_dvl[1].filter.position_sigma()[:2]))
    sigma_off = float(np.linalg.norm(without[1].filter.position_sigma()[:2]))

    assert end_on - start_on < 1.0, (
        f"DVL açıkken yatay hata {start_on:.3f} -> {end_on:.3f} m sürükledi"
    )
    assert end_off - start_off > 20.0, (
        f"DVL kapalıyken sürüklenme yalnızca {end_off - start_off:.3f} m; test boş"
    )
    assert (end_off - start_off) > 20.0 * max(end_on - start_on, 1e-3)

    # Filtre kaybolduğunu **biliyor** olmalı.
    assert sigma_off > 10.0 * sigma_on, (
        f"DVL kapalıyken σ büyümedi ({sigma_off:.2f} m vs {sigma_on:.2f} m): "
        f"filtre kaybolduğunu bilmiyor"
    )
    # σ gerçek hatayla **aynı mertebede** olmalı. "σ > hata" denemez: tek
    # koşuda hatanın 1σ'yı aşması %32 olasılıkla beklenir ve ölçümde tam
    # bu oldu (σ 256.7 m, hata 276.7 m). Mertebe iddiası doğru olandır.
    assert 0.3 * end_off < sigma_off < 3.0 * end_off, (
        f"σ {sigma_off:.1f} m ile gerçek hata {end_off:.1f} m aynı mertebede değil"
    )
    # DVL açıkken de σ büyür (ölü hesap), ama yavaş ve hatayı kapsar.
    assert sigma_on > end_on, "DVL açıkken σ hatayı kapsamıyor"
    assert sigma_on < 3.0, f"DVL açıkken σ {sigma_on:.2f} m: hız yardımı çalışmıyor"


def test_t30_depth_stays_accurate_even_without_dvl(sea):
    """DVL yoksa yatay kaybolur ama **derinlik** kaybolmaz.

    Basınç sensörü dikey ekseni bağımsız olarak gözler. Bu ayrım görev
    tasarımı için belirleyici: DVL kilidi yokken bile derinlik ve irtifa
    halkaları güvenilir, yalnızca konum tutma güvenilmez.
    """
    cruise = FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=0.6))
    _, estimator, monitor, _ = nav_run(sea, cruise, 120.0, z0=6.0, seed=12, dvl=False)
    vertical_sigma = float(estimator.filter.position_sigma()[2])
    assert vertical_sigma < 0.05, f"dikey σ {vertical_sigma:.4f} m"
    errors = np.asarray(monitor.errors)
    assert errors.size, "izleyici örnek toplamadı"
    assert float(np.sqrt(np.mean(errors[:, 2] ** 2))) < 0.1


# --- T31: gözlemlenebilirlik dürüstlüğü ----------------------------------


def test_t31_yaw_gyro_bias_needs_the_magnetometer(sea):
    """Jiro bias'ının hangi bileşeni ne zaman gözlemlenebilir.

    Şartname "manevrada yakınsar, hareketsizken yakınsamaz" diyor; ölçüm
    daha ince bir tablo veriyor ve test **ölçüleni** iddia ediyor:

    | durum                  | σ_bg,z / σ₀ |
    |------------------------|-------------|
    | hareketsiz, mag açık   | 0.052       |
    | manevralı, mag açık    | 0.052       |
    | hareketsiz, mag kapalı | **0.958**   |
    | manevralı, mag kapalı  | **0.639**   |

    Yani ayırt edici etken manevra değil, **manyetometre**. Roll/pitch
    bias'ı (x, y) her durumda yakınsıyor, çünkü yerçekimi kaçağı
    ivmeölçer -> hız -> DVL zinciriyle görünür. Yaw bias'ı ise kerteriz
    gözlenmeden ayrışmıyor; manevra tek başına kısmi bilgi veriyor
    (0.958 -> 0.639) ama yeterli değil.
    """
    still = FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.0))
    sweep = ScheduledReference(
        [
            (0.0, ControlReference(depth=5.0, yaw=0.0, surge=0.6)),
            (15.0, ControlReference(depth=5.0, yaw=np.deg2rad(90.0), surge=0.6)),
            (30.0, ControlReference(depth=8.0, yaw=np.deg2rad(180.0), surge=0.6)),
            (45.0, ControlReference(depth=5.0, yaw=np.deg2rad(-90.0), surge=0.6)),
        ]
    )
    sigma0 = eskf_config().p0_gyro_bias
    ratios = {}
    for label, guidance, mag in (
        ("still_mag", still, True),
        ("sweep_mag", sweep, True),
        ("still_nomag", still, False),
        ("sweep_nomag", sweep, False),
    ):
        _, estimator, _, _ = nav_run(sea, guidance, 60.0, seed=21, mag=mag)
        ratios[label] = estimator.filter.sigma()[9:12] / sigma0

    # Roll/pitch bias'ı her durumda yakınsar.
    for label, ratio in ratios.items():
        assert ratio[0] < 0.2 and ratio[1] < 0.2, f"{label}: roll/pitch bias yakınsamadı {ratio}"

    # Yaw bias'ı manyetometreyle yakınsar.
    assert ratios["still_mag"][2] < 0.2, "mag açıkken yaw bias yakınsamadı"
    assert ratios["sweep_mag"][2] < 0.2
    # Manyetometre yoksa hareketsizken **yakınsamaz**.
    assert ratios["still_nomag"][2] > 0.8, (
        f"mag kapalı ve hareketsizken yaw bias yakınsadı ({ratios['still_nomag'][2]:.3f}); "
        f"gözlemlenebilirlik iddiası değişti"
    )
    # Manevra kısmi bilgi verir ama yeterli değil.
    assert ratios["sweep_nomag"][2] < ratios["still_nomag"][2], "manevra hiç bilgi vermedi"
    assert ratios["sweep_nomag"][2] > 0.3, "manevra tek başına yeterli oldu; tablo değişti"


def test_t31_the_filter_reports_what_it_cannot_observe(sea):
    """Gözlemlenemeyen durumun σ'sı **büyük kalır**, sessizce küçülmez."""
    still = FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.0))
    result, estimator, _, _ = nav_run(sea, still, 40.0, seed=22, mag=False)
    sigma_bg = result.channels["nav.sigma_bg"].values[-1]
    assert sigma_bg[2] > 5.0 * sigma_bg[0], (
        "yaw bias belirsizliği roll/pitch ile aynı raporlandı; "
        "gözlemlenemeyen durum gözlemlenmiş gibi görünüyor"
    )
    assert "nav.sigma_p" in result.channels, "kovaryans kanalları kaydedilmemiş"


# --- T32: kestirim altında kontrol ---------------------------------------


def test_t32_depth_hold_survives_the_estimator(sea):
    """M8'in derinlik basamağı ESKF altında da geçer; bozulma **kayıtlı**.

    İdeal sensörle ölçülen -> ESKF ile ölçülen:

    * kalıcı hata: 0.14 mm -> 1.1 mm
    * aşım: 2.4 cm -> 2.5 cm
    * kalıcı salınım: < 0.005 m -> 1.6 mm

    Bozulma ölçülebilir ama küçük; eşikler ESKF değerlerine göre
    konulmuştur, ideal sensör değerlerine göre değil.
    """
    guidance = FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.0))
    result, _, _, _ = nav_run(sea, guidance, 60.0, z0=2.0, seed=31)
    t = result.channels["truth.p_n"].t
    z = result.channels["truth.p_n"].column("z")
    assert abs(z[-1] - 5.0) < 0.02, f"kalıcı hata {(z[-1] - 5.0) * 1000:.1f} mm"
    assert z.max() <= 5.0 + 0.06, f"aşım {(z.max() - 5.0) * 100:.2f} cm"
    assert oscillation_amplitude(t, z, since=40.0) < 0.01


def test_t32_auto_heading_survives_the_estimator(cross_current):
    """Oto Kerteriz ESKF altında: hata 0.04°, sürüklenme açısı hâlâ tam.

    Sürüklenme açısının kapalı formla uyuşmaya devam etmesi önemli: hem
    kontrol hem kestirim bozulmamış demektir (ölçüm 20.55° vs 20.54°).
    """
    guidance = FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.8))
    result, _, _, _ = nav_run(cross_current, guidance, 120.0, seed=32)
    t = result.channels["truth.euler"].t
    yaw = np.rad2deg(result.channels["truth.euler"].column("yaw"))
    nu = result.channels["truth.nu"]
    late = t > 90.0
    u = nu.column("u")[late].mean()
    v = nu.column("v")[late].mean()

    assert abs(yaw[late].mean()) < 0.3, f"kerteriz hatası {yaw[late].mean():.4f}°"
    assert oscillation_amplitude(t, yaw, since=90.0) < 0.3
    beta = np.rad2deg(np.arctan2(v, u))
    assert beta == pytest.approx(np.rad2deg(np.arctan2(0.3, u)), abs=0.3)


def test_t32_auto_altitude_survives_the_estimator(sea):
    """Oto İrtifa ESKF altında: kalıcı hata 1.1 mm, salınım 9.3 mm."""
    guidance = FixedReference(ControlReference(altitude=2.0, yaw=0.0, surge=0.0))
    result, _, _, _ = nav_run(sea, guidance, 120.0, z0=15.0, seed=33, altimeter=True)
    t = result.channels["truth.p_n"].t
    altitude = 20.0 - result.channels["truth.p_n"].column("z")
    assert abs(altitude[-1] - 2.0) < 0.05, f"kalıcı hata {(altitude[-1] - 2.0) * 1000:.1f} mm"
    assert altitude.min() > 1.8, f"zemine fazla yaklaştı: {altitude.min():.3f} m"
    assert oscillation_amplitude(t, altitude, since=90.0) < 0.03


def test_t32_the_estimator_is_a_drop_in_replacement(sea):
    """Kestirimciyi değiştirmek kontrol katmanında **tek satır** değiştirmez.

    Mimari iddianın testi: `DirectEstimator` ve `EskfEstimator` aynı
    arayüzü sunar ve `ControlAutonomy` ikisini de bilmeden kullanır.
    """
    from tests.conftest_control import build, closed_loop, ideal_sensors
    from uwsim.autonomy.estimator import DirectEstimator

    env, veh, bank = build(sea)
    guidance = FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=0.0))
    for estimator, sensors in (
        (DirectEstimator(), ideal_sensors()),
        (
            eskf_estimator(
                eskf_config(), sample_initial_nominal(eskf_config(), 6.0, np.random.default_rng(1))
            ),
            noisy_sensors()[0],
        ),
    ):
        result, _ = closed_loop(
            env,
            veh,
            bank,
            guidance,
            duration=40.0,
            z0=6.0,
            sensors=sensors,
            estimator=estimator,
            seed=5,
        )
        z = result.channels["truth.p_n"].column("z")
        assert abs(z[-1] - 6.0) < 0.05, f"{type(estimator).__name__}: {z[-1] - 6.0:+.4f} m"
