"""T23-T28: derinlik, Oto Kerteriz, Oto İrtifa, doğrusallaştırma, çevrim, kaldırma.

M8'in kabul testleri. Hepsi **ideal sensörlerle** koşar: kontrolcü,
kestirimden izole sınanır (bkz. `uwsim/sensors/ahrs.py`). M9b'de ESKF
devreye girince aynı testler yeniden koşulur (T32).
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest_control import (
    build,
    closed_loop,
    ideal_sensors,
    oscillation_amplitude,
    settling_time,
    write_sea,
)
from uwsim.autonomy.control import (
    ControllerConfig,
    ControlReference,
    PidGains,
    feedforward_vertical,
)
from uwsim.autonomy.stack import FixedReference, ScheduledReference


@pytest.fixture(scope="module")
def sea(tmp_path_factory):
    return write_sea(tmp_path_factory.mktemp("sea"))


@pytest.fixture(scope="module")
def cross_current(tmp_path_factory):
    """Doğuya 0.3 m/s akıntı -- şartnamenin yan akıntı senaryosu."""
    return write_sea(tmp_path_factory.mktemp("cur"), name="cur", current=(0.0, 0.3, 0.0))


# --- T23: derinlik tutma ---------------------------------------------------


def test_t23_depth_step_settles_without_overshoot(sea):
    """2 m -> 5 m basamak: oturma, kalıcı hata, aşım, limit çevrimi."""
    env, veh, bank = build(sea)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.0)),
        duration=60.0,
        z0=2.0,
    )
    t = res.channels["truth.p_n"].t
    z = res.channels["truth.p_n"].column("z")

    assert settling_time(t, z, 5.0, 0.05) < 20.0, "5 cm bandına 20 s'de oturmadı"
    assert abs(z[-1] - 5.0) < 0.01, f"kalıcı hata {abs(z[-1] - 5.0) * 100:.1f} cm"
    # 3 m'lik basamakta ölçülen aşım 2.4 cm (%0.8). Eşik %1.7'ye konuldu:
    # anlamlı bir bozulmayı yakalar, ölçülen değere yapışık değil.
    assert z.max() <= 5.0 + 0.05, f"aşım {(z.max() - 5.0) * 100:.1f} cm"
    assert oscillation_amplitude(t, z, since=40.0) < 0.005, "kalıcı salınım var"


def test_t23_vertical_speed_stays_within_the_commanded_limit(sea):
    """Kademeli yapının sebebi: dikey hız **sınırlanabilir**."""
    env, veh, bank = build(sea)
    config = ControllerConfig(depth_rate_limit=0.2)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=12.0, yaw=0.0, surge=0.0)),
        duration=80.0,
        z0=2.0,
        config=config,
    )
    w = res.channels["truth.nu"].column("w")
    assert w.max() < 0.2 + 0.02, f"dikey hız sınırı aşıldı: {w.max():.3f} m/s"
    # Sınır gerçekten bağlayıcı olmalı, yoksa test boş.
    assert w.max() > 0.15, "dikey hız sınıra hiç dayanmadı, test boş"


def test_t23_depth_steps_both_ways(sea):
    """İniş ve çıkış simetrik çalışmalı (kaldırma ileri beslemesinin sınaması)."""
    env, veh, bank = build(sea)
    guidance = ScheduledReference(
        [
            (0.0, ControlReference(depth=4.0, yaw=0.0, surge=0.0)),
            (40.0, ControlReference(depth=8.0, yaw=0.0, surge=0.0)),
            (80.0, ControlReference(depth=4.0, yaw=0.0, surge=0.0)),
        ]
    )
    res, _ = closed_loop(env, veh, bank, guidance, duration=120.0, z0=4.0)
    t = res.channels["truth.p_n"].t
    z = res.channels["truth.p_n"].column("z")
    down = abs(z[np.argmin(np.abs(t - 79.9))] - 8.0)
    up = abs(z[np.argmin(np.abs(t - 119.9))] - 4.0)
    assert down < 0.01 and up < 0.01, f"iniş hatası {down:.4f} m, çıkış hatası {up:.4f} m"


# --- T24: Oto Kerteriz, akıntıda ------------------------------------------


def test_t24_heading_holds_in_a_cross_current_and_crab_angle_is_exact(cross_current):
    """Kerteriz hatası ≈ 0; sürüklenme açısı akıntıdan **kapalı formla** uyumlu.

    Kapalı form. Yan eksende hiçbir itki komut edilmez, dolayısıyla kalıcı
    rejimde yan sönüm kuvveti sıfır olmak zorundadır: `v_r = 0`, yani araç
    akıntıyla birlikte sürüklenir ve gövde yan hızı akıntının gövde
    bileşenine eşitlenir. Sürüklenme açısı

        β = atan2(v_akıntı, u) = atan2(0.3, 0.8) = 20.56°

    Bu test iki kez değerlidir: hem kontrolü hem de `ν`nin **mutlak** hız
    olduğu (akıntı kuvveti `ν_r` üzerinden girdiği) modelleme kararını
    doğrular. Sürüklenme açısı 0 çıkarsa akıntı modeli yanlıştır.
    """
    env, veh, bank = build(cross_current)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.8)),
        duration=120.0,
        z0=5.0,
    )
    t = res.channels["truth.euler"].t
    yaw = res.channels["truth.euler"].column("yaw")
    nu = res.channels["truth.nu"]
    late = t > 90.0
    u = nu.column("u")[late].mean()
    v = nu.column("v")[late].mean()

    assert abs(np.rad2deg(yaw[-1])) < 0.1, f"kalıcı kerteriz hatası {np.rad2deg(yaw[-1]):.3f}°"
    assert oscillation_amplitude(t, np.rad2deg(yaw), since=90.0) < 0.1, "kerteriz salınımda"
    assert v == pytest.approx(0.3, abs=0.01), f"yan hız akıntıya eşitlenmedi: {v:.4f} m/s"
    beta = np.rad2deg(np.arctan2(v, u))
    assert beta == pytest.approx(np.rad2deg(np.arctan2(0.3, u)), abs=0.2), (
        f"sürüklenme açısı {beta:.2f}°, kapalı form {np.rad2deg(np.arctan2(0.3, u)):.2f}°"
    )
    assert beta > 15.0, "sürüklenme açısı sıfıra yakın; akıntı modeli devrede değil"


def test_t24_heading_turn_tracks_a_step(sea):
    """90° kerteriz basamağı: oturma ve aşım."""
    env, veh, bank = build(sea)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=5.0, yaw=np.deg2rad(90.0), surge=0.0)),
        duration=40.0,
        z0=5.0,
    )
    t = res.channels["truth.euler"].t
    yaw = np.rad2deg(res.channels["truth.euler"].column("yaw"))
    assert settling_time(t, yaw, 90.0, 1.0) < 20.0, "90°'ye 20 s'de oturmadı"
    assert yaw.max() <= 90.0 + 2.0, f"aşım {yaw.max() - 90.0:.2f}°"


def test_t24_heading_wrap_takes_the_short_way(sea):
    """Kerteriz 350°'den 10°'ye: uzun yoldan dönmez.

    `wrap_angle` olmazsa hata +340° okunur ve araç ters yöne döner.
    """
    env, veh, bank = build(sea)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=5.0, yaw=np.deg2rad(10.0), surge=0.0)),
        duration=30.0,
        z0=5.0,
        yaw0=np.deg2rad(350.0),
    )
    yaw = res.channels["truth.euler"].column("yaw")
    r = res.channels["truth.nu"].column("r")
    assert r[:40].mean() > 0.0, "araç kısa yol yerine ters yöne döndü"
    assert abs(np.rad2deg(yaw[-1]) - 10.0) < 1.0


# --- T25: Oto İrtifa ------------------------------------------------------


def test_t25_altitude_hold_over_flat_seabed(sea):
    """20 m zemin, 2 m irtifa tut: kalıcı hata eşik altında."""
    env, veh, bank = build(sea)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(altitude=2.0, yaw=0.0, surge=0.0)),
        duration=90.0,
        z0=15.0,
    )
    t = res.channels["truth.p_n"].t
    altitude = 20.0 - res.channels["truth.p_n"].column("z")
    assert abs(altitude[-1] - 2.0) < 0.05, f"kalıcı irtifa hatası {altitude[-1] - 2.0:.4f} m"
    assert altitude.min() > 1.5, f"zemine fazla yaklaştı: {altitude.min():.3f} m"
    assert oscillation_amplitude(t, altitude, since=70.0) < 0.01


def test_t25_altitude_wins_over_depth_when_both_are_given(sea):
    """İkisi birden verilirse irtifa kazanır: zemine çarpmamak önce gelir."""
    env, veh, bank = build(sea)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=2.0, altitude=2.0, yaw=0.0, surge=0.0)),
        duration=90.0,
        z0=15.0,
    )
    altitude = 20.0 - res.channels["truth.p_n"].column("z")
    assert abs(altitude[-1] - 2.0) < 0.05, "irtifa referansı kazanmadı"
    mode = res.channels["ctrl.mode"].values[-1, 0]
    assert mode == 2.0, f"kipin irtifa (2.0) olması gerekirdi, {mode} raporlandı"


def test_t25_out_of_range_altimeter_is_safe(sea):
    """Altimetre menzil dışına çıkınca halka susar ve **bildirir**.

    Menzili 3 m'ye daraltıp aracı 10 m irtifada başlatıyoruz: ölçüm yok.
    Doğru davranış, son değeri sürdürmek değil, dikey halkayı sessiz
    bırakmaktır (karar 85).
    """
    env, veh, bank = build(sea)
    sensors = ideal_sensors(max_range=3.0)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(altitude=2.0, yaw=0.0, surge=0.0)),
        duration=20.0,
        z0=10.0,
        sensors=sensors,
    )
    assert "ctrl.vertical_blind" in res.channels, "kör durum bildirilmedi"
    blind = res.channels["ctrl.vertical_blind"].values[:, 0]
    assert blind[0] == 1.0, "ölçüm yokken halka kör olduğunu söylemedi"
    altitude = 20.0 - res.channels["truth.p_n"].column("z")
    # Kör haldeyken araç kaldırmayla yavaşça yükselir; fırlamaz.
    assert altitude.max() < 12.0, "kör haldeyken kontrolsüz hareket"
    assert np.all(np.isfinite(altitude))


# --- T26: doğrusallaştırma geçerliliği ------------------------------------


def test_t26_linear_model_matches_the_nonlinear_growth_rate(sea):
    """Doğrusal modelin kararsız modu, doğrusal olmayan koşuyla uyuşur.

    **Karar 42'nin analitik hâli.** Doğrusallaştırma 0.8 m/s'te sağ yarı
    düzlemde iki mod bulur:

    * `+1.692` (gerçek): baskın bileşenleri `r`, `yaw`, `v` -- **yön
      kararsızlığı** (weathercock). Kanatsız torpido gövdesinin klasik
      davranışı.
    * `0.121 ± 1.644j`: baskın bileşenleri `q`, `pitch`, `w` -- karar
      42'nin işaret ettiği **pitch** kararsızlığı, salınımlı ve zayıf.

    Doğrusal olmayan çapraz denetim bir tuzak içerir: yalnızca kerteriz
    açısını bozmak modu **tahrik etmez**, çünkü hız vektörü gövdeyle birlikte
    döner ve yan kayma doğmaz (ilk denemede yaw 6 s boyunca tam 0.50°'de
    kaldı). Modun özvektörü `v` ve `r` içerir; tahrik yan kaymadan
    verilmelidir.
    """
    import numpy as np

    from uwsim.core.integrator import rk4_step
    from uwsim.core.simulator import Simulator
    from uwsim.core.state import State
    from uwsim.verify.linearize import STATE_NAMES, linearize, trim_wrench

    env, veh, _ = build(sea)
    base = Simulator(veh, env)
    trim = State(
        p_n=np.array([0.0, 0.0, 5.0]),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        nu=np.array([0.8, 0.0, 0.0, 0.0, 0.0, 0.0]),
    )
    model = linearize(base, trim)

    assert model.residual < 1e-9, f"verilen nokta denge değil (artık {model.residual:.3e})"
    assert not model.is_stable, "doğrusal model kararsızlık bulamadı (karar 42 ile çelişir)"

    vals, vecs = np.linalg.eig(model.a)
    order = np.argsort(-vals.real)
    fastest = vals[order[0]]
    assert fastest.imag == 0.0 and fastest.real == pytest.approx(1.69, abs=0.05)

    # Baskın bileşen r olmalı: yön kararsızlığı.
    weights = np.abs(vecs[:, order[0]])
    assert STATE_NAMES[int(np.argmax(weights))] == "r"

    # Salınımlı mod pitch olmalı (karar 42).
    osc = [v for v in vals if v.imag > 0.1 and v.real > 0.0]
    assert osc, "salınımlı kararsız mod yok"
    idx = int(np.argmax([v.real for v in osc]))
    which = np.flatnonzero(np.isclose(vals, osc[idx]))[0]
    pitch_weights = np.abs(vecs[:, which])
    assert STATE_NAMES[int(np.argmax(pitch_weights))] == "q"

    # --- doğrusal olmayan çapraz denetim: yan kayma tahriki ---
    #
    # Tahrik **çok küçük** olmak zorunda. v₀ = 1e-2 m/s ile ölçülen büyüme
    # oranı 1.86 1/s çıkıyor (modelden %10 fazla), çünkü o genlik küçük
    # sinyal değil: mod o kadar güçlü kararsız ki bir saniyede ileri hızı
    # 0.80'den düşürmeye başlıyor ve doğrusal olmayan terimler devreye
    # giriyor. v₀ = 1e-6 m/s ile yerel oran t=3..5 s arasında 1.6920,
    # 1.6913, 1.6881 ölçülüyor -- özdeğerin kendisi.
    tw = trim_wrench(base, trim)

    class Fixed:
        name = "trim"

        def wrench(self, t, state, vehicle, env):
            return tw

    sim = Simulator(veh, env, sources=(*base.sources, Fixed()))
    v0 = 1e-6
    x = State(
        p_n=np.array([0.0, 0.0, 5.0]),
        q=np.array([1.0, 0.0, 0.0, 0.0]),
        nu=np.array([0.8, v0, 0.0, 0.0, 0.0, 0.0]),
    ).to_vector()
    step = 0.002
    history = {}
    checkpoints = (1.0, 2.0, 3.0, 4.0, 5.0)
    for k in range(int(max(checkpoints) / step)):
        x = rk4_step(sim.derivative, k * step, x, step)
        x[3:7] /= np.linalg.norm(x[3:7])
        now = (k + 1) * step
        for c in checkpoints:
            if abs(now - c) < step / 2:
                history[c] = State.from_vector(x)

    # Doğrusal modeli **aynı** başlangıçtan ilerlet: x(t) = exp(A·t)·x₀.
    # Büyüme oranını karşılaştırmak zayıf bir sınamadır; yörüngenin
    # kendisini karşılaştırmak güçlü olanıdır.
    from scipy.linalg import expm

    x0 = np.zeros(12)
    x0[7] = v0  # yan kayma
    for c in checkpoints:
        linear = expm(model.a * c) @ x0
        nonlinear = np.concatenate(
            [history[c].p_n - trim.p_n, history[c].euler, history[c].nu - trim.nu]
        )
        for idx in (7, 11):  # v ve r
            assert linear[idx] == pytest.approx(nonlinear[idx], rel=0.02), (
                f"t={c} s, {STATE_NAMES[idx]}: doğrusal {linear[idx]:.6e}, "
                f"doğrusal olmayan {nonlinear[idx]:.6e}"
            )

    # Asimptotik büyüme oranı da özdeğere yakınsamalı.
    r3, r5 = abs(history[3.0].nu[5]), abs(history[5.0].nu[5])
    measured = np.log(r5 / r3) / 2.0
    assert measured == pytest.approx(fastest.real, rel=0.01), (
        f"ölçülen büyüme {measured:.4f} 1/s, özdeğer {fastest.real:.4f} 1/s"
    )


def test_t26_instability_grows_linearly_above_a_critical_speed(sea):
    """Büyüme oranı `≈ 2.29·u − 0.137`: bir **kritik hız** var, 0.060 m/s.

    Mekanizma. Eklenen kütle Coriolis terimi yanal eksende `(A_v − A_u)·u·v`
    mertebesinde bir moment üretir; katsayı `u` ile doğrusal büyür, dönme
    sönümü ise sabittir. Dolayısıyla büyüme oranı hızla doğrusal olmalı ama
    **orijinden geçmemeli**: kesişim sönümün payıdır ve negatiftir.

    İlk yazımda kesişimin sıfır olmasını bekliyordum; ölçüm −0.137 verdi.
    Doğru yorum bu bir hata değil, bir **sonuç**: araç yalnızca
    `u > 0.137/2.29 = 0.060` m/s üstünde yön olarak kararsızdır. Tarama bunu
    bağımsız olarak doğruluyor -- 0.04 m/s'te hiç kararsız mod yok, 0.06'da
    +0.0028 1/s. Pratik anlamı: duraklama ve konum tutma kipi doğal olarak
    kararlıdır, kerteriz halkasının yüksek bant genişliğine yalnızca seyirde
    ihtiyaç vardır.
    """
    from uwsim.core.simulator import Simulator
    from uwsim.verify.linearize import pitch_stability_sweep

    env, veh, _ = build(sea)
    sim = Simulator(veh, env)
    fast = [0.2, 0.4, 0.8, 1.2, 1.6]
    rates = pitch_stability_sweep(sim, fast, depth=5.0)
    values = np.array([rates[s] for s in fast])

    assert np.all(values > 0.0), "seyir hızlarında kararsızlık bulunamadı"
    assert np.all(np.diff(values) > 0.0), "büyüme oranı hızla artmıyor"
    slope, intercept = np.polyfit(fast, values, 1)
    assert np.std(values - (slope * np.array(fast) + intercept)) < 1e-3, (
        "büyüme oranı hızın doğrusal fonksiyonu değil"
    )
    assert slope == pytest.approx(2.29, rel=0.05), f"eğim {slope:.4f} 1/s per m/s"
    assert intercept < 0.0, "kesişim negatif olmalı (dönme sönümünün payı)"
    critical = -intercept / slope
    assert critical == pytest.approx(0.060, abs=0.005), f"kritik hız {critical:.4f} m/s"

    # Kritik hızın iki yanını bağımsız olarak sına.
    slow = pitch_stability_sweep(sim, [0.04, 0.08], depth=5.0)
    assert slow[0.04] == 0.0, f"kritik hız altında kararsız mod var: {slow[0.04]:.5f}"
    assert slow[0.08] > 0.0, f"kritik hız üstünde kararsızlık yok: {slow[0.08]:.5f}"


def test_t26_euler_linearisation_refuses_vertical_pitch(sea):
    """θ = ±90°'de Euler parametrizasyonu tekil; sessizce yanlış A üretmez."""
    from uwsim.core.simulator import Simulator
    from uwsim.core.state import State
    from uwsim.verify.linearize import euler_rate_matrix, linearize

    env, veh, _ = build(sea)
    with pytest.raises(ValueError, match="tekil"):
        euler_rate_matrix(0.0, np.pi / 2)
    vertical = State(
        p_n=np.array([0.0, 0.0, 5.0]),
        q=np.array([np.cos(np.pi / 4), 0.0, np.sin(np.pi / 4), 0.0]),
        nu=np.zeros(6),
    )
    with pytest.raises(ValueError, match="tekil"):
        linearize(Simulator(veh, env), vertical)


# --- T27: limit çevrimi yok ----------------------------------------------


def test_t27_no_limit_cycle_with_deadband_and_quantisation(sea):
    """Ölü bant ve PWM kuantizasyonu açıkken kalıcı salınım eşik altında."""
    env, veh, bank = build(sea)
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.4)),
        duration=90.0,
        z0=5.0,
    )
    t = res.channels["truth.p_n"].t
    z = res.channels["truth.p_n"].column("z")
    pitch = np.rad2deg(res.channels["truth.euler"].column("pitch"))
    yaw = np.rad2deg(res.channels["truth.euler"].column("yaw"))

    assert oscillation_amplitude(t, z, since=60.0) < 0.005, "derinlikte limit çevrimi"
    assert oscillation_amplitude(t, pitch, since=60.0) < 0.2, "pitch'te limit çevrimi"
    assert oscillation_amplitude(t, yaw, since=60.0) < 0.2, "kerteriz'de limit çevrimi"


def test_t27_a_lagging_derivative_brings_the_limit_cycle_back(sea):
    """**Testin boş olmadığının kanıtı**: faz gecikmesi çevrimi geri getirir.

    Pitch sönümlemesi ölçülen jiro hızı yerine açının filtreli türevini
    kullanınca (ilk yazımdaki hâli) 0.8 m/s'te ±9.4° genlikli kalıcı bir
    çevrim doğuyordu. Bu test o mekanizmayı yeniden kurar: `rates`
    kestirimden çıkarılır, halka türeve düşer ve çevrim görünür.
    """
    env, veh, bank = build(sea)

    class NoRateEstimator:
        """Açısal hızı gizleyen kestirimci: halka türeve düşmek zorunda."""

        def __init__(self):
            from uwsim.autonomy.estimator import DirectEstimator

            self.inner = DirectEstimator()

        def reset(self):
            self.inner.reset()

        def update(self, t, bus):
            est = self.inner.update(t, bus)
            est.rates = None
            return est

    config = ControllerConfig(pitch=PidGains(kp=25.0, kd=12.0, tau_d=0.05))
    res, _ = closed_loop(
        env,
        veh,
        bank,
        FixedReference(ControlReference(depth=5.0, yaw=0.0, surge=0.8)),
        duration=90.0,
        z0=5.0,
        config=config,
        estimator=NoRateEstimator(),
    )
    t = res.channels["truth.euler"].t
    pitch = np.rad2deg(res.channels["truth.euler"].column("pitch"))
    assert "ctrl.pitch_rate_fallback" in res.channels, "türeve düşüş bildirilmedi"
    amplitude = oscillation_amplitude(t, pitch, since=60.0)
    assert amplitude > 1.0, (
        f"faz gecikmesi çevrimi geri getirmedi (genlik {amplitude:.3f}°); "
        f"T27 eşiği artık bir şey sınamıyor olabilir"
    )


# --- T28: kaldırma ileri beslemesi ---------------------------------------


@pytest.mark.parametrize("volume_scale", [0.97, 0.99, 1.0, 1.01, 1.03])
def test_t28_depth_holds_across_the_buoyancy_band(sea, volume_scale):
    """M5'in ±6.8 N bandının **her yerinde** kalıcı derinlik hatası sıfıra gider.

    Kurulum, M5 bulgusunun doğrudan karşılığı: hacimde %3 belirsizlik
    kaldırmada ±6.8 N eder ve net kuvvet (≈ −2 N) olduğundan **işareti bile**
    değişir. Kontrolcünün ileri beslemesi **nominal** hacimle hesaplanır,
    araç ise ölçeklenmiş hacimle koşar: yani ileri besleme kasten yanlıştır
    ve açığı integral kapatmak zorundadır.
    """
    env, veh_true, bank = build(sea, volume_scale=volume_scale)
    _, veh_nominal, _ = build(sea)

    error_n = (veh_true.volume - veh_nominal.volume) * env.rho * env.g
    res, _ = closed_loop(
        env,
        veh_true,
        bank,
        FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=0.0)),
        duration=120.0,
        z0=5.0,
        assumed_vehicle=veh_nominal,
    )
    z = res.channels["truth.p_n"].column("z")
    assert abs(z[-1] - 6.0) < 0.02, (
        f"hacim ×{volume_scale}: ileri besleme {error_n:+.2f} N yanlışken "
        f"kalıcı hata {(z[-1] - 6.0) * 100:.2f} cm"
    )

    estimate = res.channels["ctrl.buoyancy_est"].values[-1, 0]
    truth = veh_true.buoyancy(env.rho, env.g) - veh_true.weight(env.g)
    assert estimate == pytest.approx(truth, abs=0.5), (
        f"kaldırma kestirimi {estimate:.3f} N, gerçek {truth:.3f} N "
        f"(ileri besleme hatası {error_n:+.2f} N)"
    )


def test_t28_the_band_really_changes_the_sign_of_the_net_force(sea):
    """M5 bulgusunun kendisi: %3 hacim belirsizliği net kuvvetin işaretini çevirir."""
    env, nominal, _ = build(sea)
    net = []
    for scale in (0.97, 1.0, 1.03):
        _, veh, _ = build(sea, volume_scale=scale)
        net.append(veh.buoyancy(env.rho, env.g) - veh.weight(env.g))
    assert net[0] < 0.0 < net[2], f"işaret değişimi yok: {np.round(net, 3)}"
    span = net[2] - net[0]
    assert span == pytest.approx(2 * 0.03 * nominal.volume * env.rho * env.g, rel=1e-9)
    assert span == pytest.approx(13.6, abs=0.3), f"bant genişliği {span:.2f} N (M5: ~13.6 N)"


def test_t28_feedforward_matches_the_hydrostatic_wrench(sea):
    """İleri besleme, hidrostatik wrench'in dikey bileşeninin tam tersi."""
    from uwsim.core.simulator import Simulator
    from uwsim.core.state import State

    env, veh, _ = build(sea)
    ff = feedforward_vertical(veh, env)
    sim = Simulator(veh, env)
    level = State(p_n=np.array([0.0, 0.0, 5.0]), q=np.array([1.0, 0.0, 0.0, 0.0]), nu=np.zeros(6))
    hydrostatic = sim.wrenches(0.0, level)["hydrostatic"]
    assert ff == pytest.approx(-hydrostatic[2], abs=1e-9)


def test_t28_without_feedforward_the_integral_alone_still_converges(sea):
    """İleri besleme kapalıyken integral tek başına yakınsar -- daha yavaş.

    İleri beslemenin **ne kazandırdığını** ölçer: oturma süresi farkı.
    """
    env, veh, bank = build(sea)
    reference = FixedReference(ControlReference(depth=6.0, yaw=0.0, surge=0.0))
    settle = {}
    for use_ff in (True, False):
        res, _ = closed_loop(
            env, veh, bank, reference, duration=120.0, z0=5.0, use_feedforward=use_ff
        )
        t = res.channels["truth.p_n"].t
        z = res.channels["truth.p_n"].column("z")
        settle[use_ff] = settling_time(t, z, 6.0, 0.02)
        assert abs(z[-1] - 6.0) < 0.02, f"ileri besleme={use_ff}: kalıcı hata kapanmadı"
    assert settle[True] <= settle[False], (
        f"ileri besleme oturmayı hızlandırmadı: {settle[True]:.1f} s vs {settle[False]:.1f} s"
    )
