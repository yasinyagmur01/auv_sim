"""T51 -- Faz 1 araştırmasının eklediği mantık.

Dört yeni mekanizma, dördü de bir **kaynağa** dayanıyor ve dördünün de
yanlış uygulanması sessiz kalırdı:

1. `VelocityAid.scale_error_per_meter` -- perspektif modelin kırılma
   artığı sahne mesafesiyle büyür (ECCV Şekil 7).
2. `Dvl.max_tilt` -- üreticinin eğim zarfı (Tracker 650: 0-10°).
3. `Gnss.rtk_convergence` -- fix geldiği an konum hâlâ metre
   mertebesinde (u-blox ZED-F9P: RTK yakınsaması < 10 s).
4. `Eskf.update_water_velocity` + akıntı durumu -- modele dayalı ölü
   hesap **suya göre** hız verir ve akıntı gözlenebilirlik şartına bağlı
   (DFKI FlatFish, arXiv:1805.08011).

Sayıların yeri: `docs/ARASTIRMA_FAZ1.md` §4.1-§4.4 ve §8.1.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from uwsim.autonomy.eskf import Eskf, EskfConfig, NominalState, idx_current
from uwsim.params.loader import load_env
from uwsim.sensors.altimeter import Altimeter
from uwsim.sensors.dvl import Dvl
from uwsim.sensors.gnss import Gnss
from uwsim.sensors.velocity_aid import VelocityAid


class _Truth:
    def __init__(self, depth: float, v_b=(0.6, 0.0, 0.0), roll=0.0, pitch=0.0):
        self.p_n = np.array([0.0, 0.0, float(depth)])
        self.v_b = np.array(v_b, dtype=float)
        self.nu = np.concatenate([self.v_b, np.zeros(3)])
        self.omega_b = np.zeros(3)
        self.depth = float(depth)
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        self.rotation = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]]) @ np.array(
            [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]
        )
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.f_thr = np.zeros(8)


@pytest.fixture(scope="module")
def env():
    return load_env("configs/environments/sea.yaml")  # düz zemin, dip 20 m


# --- 1. mesafeye bağlı ölçek hatası --------------------------------------


def _mean_velocity(sensor, truth, env, n=3000, seed=4):
    rng = np.random.default_rng(seed)
    rows = [
        m.value
        for k in range(n)
        for m in sensor.sample(0.001 * k, truth, None, env, rng)
        if m.name.endswith(".ground") and m.valid
    ]
    return np.mean(np.asarray(rows), axis=0)


def test_scale_error_grows_with_altitude_in_the_perspective_model(env):
    """Toplam ölçek `scale_error + scale_error_per_meter·irtifa`.

    ECCV Şekil 7: düz pencere + perspektif kalibrasyonla 4 m'de 300 mm
    üçgenleme hatası (%7,5), 1,5 m'de daha az. Sabit bir oran bu ikisini
    birden veremez -- alanın varlık gerekçesi budur.
    """
    sensor = VelocityAid(
        sigma=np.zeros(3),
        scale_error=0.0,
        scale_error_per_meter=0.019,
        min_altitude=0.3,
        max_altitude=5.0,
    )
    hizli = 0.6
    # Dip 20 m: derinlik 16 m -> irtifa 4 m, derinlik 18.5 m -> irtifa 1.5 m
    dort = _mean_velocity(sensor, _Truth(depth=16.0, v_b=(hizli, 0, 0)), env)[0]
    birbucuk = _mean_velocity(sensor, _Truth(depth=18.5, v_b=(hizli, 0, 0)), env)[0]
    assert dort / hizli - 1.0 == pytest.approx(0.019 * 4.0, rel=1e-6)
    assert birbucuk / hizli - 1.0 == pytest.approx(0.019 * 1.5, rel=1e-6)
    assert dort > birbucuk, "ölçek hatası irtifayla büyümeli"


def test_the_constant_and_distance_terms_add(env):
    """İki terim toplanır, biri diğerinin yerine geçmez."""
    sensor = VelocityAid(
        sigma=np.zeros(3), scale_error=0.33, scale_error_per_meter=0.019, max_altitude=5.0
    )
    got = _mean_velocity(sensor, _Truth(depth=16.0, v_b=(0.6, 0, 0)), env)[0]
    assert got / 0.6 - 1.0 == pytest.approx(0.33 + 0.019 * 4.0, rel=1e-6)


def test_the_visibility_default_is_two_metres_not_four():
    """Varsayılan görüş penceresi araştırmadan sonra 2,0 m.

    Eski 4,0 m ölçülmüş biçimde dört kat iyimserdi (liman 4-8 NTU,
    Secchi 0,5-1 m -> klasik kamera menzili ~1 m).
    """
    assert VelocityAid().max_altitude == pytest.approx(2.0)


def test_the_ping_sonar_defaults_are_the_product_sheet():
    """Altimetre varsayılanları Ping Sonar'dan: 25° huzme, 100 m, %0,5."""
    alt = Altimeter()
    assert alt.half_angle == pytest.approx(0.218)
    assert alt.max_range == pytest.approx(100.0)


# --- 2. DVL eğim zarfı ---------------------------------------------------


def test_the_tilt_envelope_drops_the_lock(env):
    """Zarfın dışında ölçüm **yok**, huzmeler zemini görse bile.

    Tracker 650'nin zarfı dikeyden 0-10°; ölçülen görev koşusunda eğim
    maksimumu 6,21°, yani araç zarfın kenarında dolaşıyor.
    """
    dvl = Dvl(beam_angle=math.radians(20.0), max_tilt=math.radians(10.0), max_range=30.0)
    rng = np.random.default_rng(0)
    duz = {m.name: m for m in dvl.sample(0.0, _Truth(depth=10.0), None, env, rng)}
    egik = {
        m.name: m
        for m in dvl.sample(0.1, _Truth(depth=10.0, pitch=math.radians(15.0)), None, env, rng)
    }
    assert duz["dvl.ground"].valid, "5° içinde kilit bekleniyordu"
    assert not egik["dvl.ground"].valid, "15° eğimde kilit OLMAMALI (zarf 10°)"
    assert egik["dvl.lock"].value[0] == 0.0


def test_no_envelope_means_the_old_behaviour(env):
    """`max_tilt` varsayılanı `inf`: beyan edilmemiş sınır uygulanmaz.

    Sessizce bir zarf uygulamak eski bütün DVL ölçümlerini geçersiz
    kılardı.
    """
    assert Dvl().max_tilt == float("inf")
    rng = np.random.default_rng(0)
    out = {
        m.name: m
        for m in Dvl(beam_angle=math.radians(25.0)).sample(
            0.0, _Truth(depth=10.0, pitch=math.radians(30.0)), None, env, rng
        )
    }
    assert out["dvl.ground"].valid


def test_a_nonpositive_envelope_is_refused():
    with pytest.raises(ValueError, match="max_tilt"):
        Dvl(max_tilt=0.0)


# --- 3. RTK yakınsaması --------------------------------------------------


class _Surface:
    """Anteni sudan çıkmış araç."""

    def __init__(self):
        self.p_n = np.array([10.0, -5.0, -0.5])
        self.depth = -0.5
        self.rotation = np.eye(3)
        self.v_b = np.zeros(3)


def test_rtk_precision_arrives_after_the_fix_not_with_it(env):
    """Fix anında σ float çözümünkü, `rtk_convergence` sonra RTK'nınki.

    u-blox ZED-F9P: yardımlı başlatma 2 s, RTK yakınsaması < 10 s. İkisini
    tek σ ile modellemek 2 saniyede 2 cm vaat etmek olurdu.
    """
    gnss = Gnss(
        rate_hz=1.0,
        ttff=2.0,
        warm_ttff=2.0,
        warm_hold=1e9,
        sigma_white=0.02,
        sigma_corr=0.02,
        float_sigma=1.5,
        rtk_convergence=10.0,
    )
    rng = np.random.default_rng(0)
    truth = _Surface()
    sigmas = {}
    for k in range(20):
        out = {m.name: m for m in gnss.sample(float(k), truth, None, env, rng)}
        if out["gnss"].valid:
            sigmas[k] = (float(out["gnss"].sigma[0]), float(out["gnss.rtk"].value[0]))

    assert 3 in sigmas and sigmas[3][1] == 0.0, "3. saniyede fix var ama RTK yakınsamamalı"
    assert sigmas[3][0] > 1.0, f"yakınsamadan önce σ float olmalı, {sigmas[3][0]:.3f} geldi"
    assert sigmas[15][1] == 1.0, "15. saniyede RTK yakınsamış olmalı"
    assert sigmas[15][0] < 0.1, f"yakınsamadan sonra σ RTK olmalı, {sigmas[15][0]:.3f} geldi"


def test_without_float_sigma_the_old_behaviour_holds(env):
    """`float_sigma` verilmemişse yakınsama aşaması **yok**."""
    gnss = Gnss(rate_hz=1.0, ttff=1.0, sigma_white=1.0, rtk_convergence=10.0)
    rng = np.random.default_rng(0)
    truth = _Surface()
    out = [m for k in range(5) for m in gnss.sample(float(k), truth, None, env, rng)]
    valid = [m for m in out if m.name == "gnss" and m.valid]
    assert valid and all(float(m.sigma[0]) == pytest.approx(1.0) for m in valid)


def test_a_float_sigma_better_than_the_fixed_one_is_refused():
    """Yakınsamadan önceki hata, yakınsamış hâlinden iyi olamaz."""
    with pytest.raises(ValueError, match="float_sigma"):
        Gnss(sigma_white=1.0, float_sigma=0.02, rtk_convergence=10.0)


# --- 4. akıntı durumu ve gözlenebilirlik ---------------------------------


#: Gerçek yer hızı ve gerçek akıntı (m/s). Suya göre hız ikisinin farkı.
TRUE_GROUND_V = np.array([0.6, 0.0, 0.0])
TRUE_CURRENT = np.array([0.25, -0.10])


def _run_filter(cfg, *, ground: bool, water: bool, v0=None, steps=400, dt=0.05):
    """Filtreyi sabit hızda koşturur; hangi hız kaynağının verileceği seçilir.

    `v0` filtrenin **başlangıç** hız kestirimidir; gerçeğinden farklı
    verilerek "yanlış hız" ile "akıntı" ayrımının çözülüp çözülmediği
    sınanır. Gözlenemezliğin anlamı tam olarak budur: ikisi ölçümde aynı
    izi bırakır.
    """
    f = Eskf(cfg, NominalState(v_n=(TRUE_GROUND_V if v0 is None else np.asarray(v0, float)).copy()))
    v_water = TRUE_GROUND_V - np.array([TRUE_CURRENT[0], TRUE_CURRENT[1], 0.0])
    for _ in range(steps):
        f.propagate([0.0, 0.0, 0.0], [0.0, 0.0, -cfg.gravity], dt)
        if ground:
            f.update_dvl(TRUE_GROUND_V, np.full(3, 0.02))
        if water:
            f.update_water_velocity(v_water, np.full(3, 0.05))
    return f


def test_the_current_is_observable_only_with_a_ground_reference():
    """**Araştırmanın gözlenebilirlik sonucu, koşulabilir hâlde.**

    Yalnız suya göre hız ölçülürken akıntı gözlenemez: akıntı hızı ile
    SINS hız hatası **eşleşiktir**. Filtre yanlış bir hızla başlatılır
    (gerçek yer hızı eksi gerçek akıntı) ve akıntı sıfır sanılır: suya
    göre hız ölçümü bu kombinasyonu **birebir** doğrular, artık sıfırdır,
    filtre hiçbir şey düzeltmez. Sonuç sessiz bir konum sürüklenmesidir
    -- 0,25 m/s, yani 600 saniyede 150 m.

    Yere göre ikinci bir kaynak (optik akış ya da şamandıra) eklenince
    ayrım çözülür. DFKI'nin kendi cümlesi: ADCP yokken akıntı, model
    tabanlı hız ile DVL hızı **farkından** kestiriliyor
    (arXiv:1805.08011).
    """
    cfg = EskfConfig(estimate_current=True, p0_current=0.5, current_sigma=0.3)
    yanlis_v = TRUE_GROUND_V - np.array([TRUE_CURRENT[0], TRUE_CURRENT[1], 0.0])

    yalniz_su = _run_filter(cfg, ground=False, water=True, v0=yanlis_v)
    assert yalniz_su.nominal.v_n == pytest.approx(yanlis_v, abs=0.02), (
        f"yalnız suya göre hızla yanlış hız DÜZELTİLEMEZ olmalıydı: {yalniz_su.nominal.v_n}"
    )
    assert float(np.linalg.norm(yalniz_su.nominal.c_n - TRUE_CURRENT)) > 0.2, (
        f"akıntı gözlenemez olmalıydı: {yalniz_su.nominal.c_n}"
    )
    # Bedeli: 20 saniyede 0,25 m/s × 20 s = 5 m yatay sürüklenme.
    surukleme = float(np.linalg.norm(yalniz_su.nominal.p_n[0:2] - TRUE_GROUND_V[0:2] * 20.0))
    assert surukleme > 4.0, f"sessiz sürüklenme beklenmişti, {surukleme:.2f} m çıktı"

    ikisi = _run_filter(cfg, ground=True, water=True, v0=yanlis_v)
    assert ikisi.nominal.c_n == pytest.approx(TRUE_CURRENT, abs=0.03), (
        f"iki kaynakla akıntı çözülmeliydi: {ikisi.nominal.c_n}"
    )
    assert ikisi.nominal.v_n == pytest.approx(TRUE_GROUND_V, abs=0.02)


def test_the_current_state_is_appended_not_inserted():
    """Akıntı en sona eklenir: `IDX_BM`nin indisleri kaymaz.

    Bir durum eklemek yüzünden kayıt sütunlarının yeri değişirse eski
    bütün ölçümler sessizce başka bir şeyi gösterir.
    """
    assert idx_current(EskfConfig()) == slice(0, 0)
    assert idx_current(EskfConfig(estimate_current=True)) == slice(15, 17)
    cfg = EskfConfig(estimate_current=True, estimate_mag_bias=True)
    assert cfg.n_error == 20
    assert idx_current(cfg) == slice(18, 20)


def test_the_current_state_stays_bounded():
    """Gauss-Markov: varyans `σ²`de kalır, rastgele yürüyüşe kaçmaz.

    `σ²·dt` yazmak sınırsız büyüyen bir akıntı kestirimi demekti.
    """
    cfg = EskfConfig(estimate_current=True, current_sigma=0.25, current_tau=3600.0, p0_current=0.0)
    f = Eskf(cfg)
    idx = idx_current(cfg)
    for _ in range(200_000):
        f.propagate([0.0, 0.0, 0.0], [0.0, 0.0, -cfg.gravity], 0.05)
    sigma = float(np.sqrt(f.p[idx, idx].max()))
    assert sigma == pytest.approx(0.25, rel=0.05), f"kararlı hâl σ'sı {sigma:.4f}, beklenen 0.25"


def test_without_the_current_state_the_water_update_reduces_to_the_dvl_one():
    """Akıntı kapalıyken eski davranış birebir korunur (karar 211 kalıbı)."""
    v = np.array([0.55, 0.01, -0.02])
    a = Eskf(EskfConfig(), NominalState(v_n=np.array([0.6, 0.0, 0.0])))
    b = Eskf(EskfConfig(), NominalState(v_n=np.array([0.6, 0.0, 0.0])))
    a.update_dvl(v, np.full(3, 0.05))
    b.update_water_velocity(v, np.full(3, 0.05))
    assert a.nominal.v_n == pytest.approx(b.nominal.v_n)
    assert a.p == pytest.approx(b.p)
