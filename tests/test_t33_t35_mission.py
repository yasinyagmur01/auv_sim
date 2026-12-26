"""T33-T35: görev tamamlanır, durum makinesi kilitlenmez, kare içi kararı.

M10'un kabul testleri. Durum makinesinin değeri, çalıştığını görmekten
çok **kilitlenemeyeceğini kanıtlamaktan** gelir: 10 dakikalık bir maçta
bir fazda takılan araç sıfır puan alır ve bunun neden olduğu sonradan
anlaşılamaz.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from tests.conftest_control import (
    build,
    closed_loop,
    eskf_config,
    eskf_estimator,
    noisy_sensors,
    write_sea,
)
from uwsim.autonomy.control import StateEstimate
from uwsim.autonomy.guidance import (
    LosConfig,
    PathFollower,
    Waypoint,
    cross_track,
    dubins_path,
    los_course,
    minimum_turn_radius,
    wrap_pi,
)
from uwsim.mission.autonomy import MissionGuidance, MissionProfile, square_search
from uwsim.mission.detection import DetectionModel, DetectionTracker, relative_geometry
from uwsim.mission.field import Square, load_field
from uwsim.mission.fsm import (
    TERMINAL,
    DeadlockError,
    MissionContext,
    MissionFsm,
    Phase,
    PhaseSpec,
    default_plan,
    verify_no_deadlock,
)

FIELD = "configs/fields/teknofest_2027.yaml"


@pytest.fixture(scope="module")
def field_geometry():
    return load_field(FIELD)


@pytest.fixture(scope="module")
def sea(tmp_path_factory):
    return write_sea(tmp_path_factory.mktemp("sea_mission"))


# --- T33: görev tamamlanır -----------------------------------------------


@pytest.fixture(scope="module")
def mission_run(sea, field_geometry):
    """Nominal parametreler, akıntısız, tam 10 dakika bütçe."""
    from uwsim.sensors.altimeter import Altimeter

    env, veh, bank = build(sea)
    sensors, _ = noisy_sensors(dvl=True, mag=True)
    sensors.append(Altimeter(name="altimeter", rate_hz=10.0, max_range=50.0, sigma=0.02))
    config = eskf_config()
    from uwsim.autonomy.eskf import NominalState

    estimator = eskf_estimator(
        config,
        NominalState(p_n=np.zeros(3), q=np.array([1.0, 0.0, 0.0, 0.0])),
        altimeter=True,
    )
    guidance = MissionGuidance(field_geometry, MissionProfile(), detection=DetectionModel(), seed=1)
    sensors.append(guidance.camera())
    result, _ = closed_loop(
        env,
        veh,
        bank,
        guidance,
        duration=600.0,
        z0=0.0,
        sensors=sensors,
        estimator=estimator,
        seed=1,
        log_interval=0.5,
    )
    return result, guidance


def test_t33_the_mission_reaches_arrival(mission_run):
    """Durum makinesi varış yüzeyine ulaşır ve **her faz girilir**.

    Ölçüm: varışa t = 397.6 s'de ulaşıldı, 202 s kaldı. Puan formülü
    `SP = GP × (kalan/600)` olduğu için kalan süre doğrudan puandır;
    görevi tamamlamak yetmez, erken tamamlamak gerekir.
    """
    _, guidance = mission_run
    assert guidance.fsm.phase is Phase.ARRIVAL, (
        f"görev {guidance.fsm.phase} fazında bitti:\n{guidance.summary()}"
    )
    visited = set(guidance.fsm.visited())
    expected = set(default_plan()) - {Phase.ABORT}
    missing = expected - visited
    assert not missing, f"girilmeyen fazlar: {sorted(str(p) for p in missing)}"
    assert Phase.ABORT not in visited, "nominal koşuda iptale gidildi"


def test_t33_the_object_is_found_only_where_it_is(mission_run):
    """Tek obje var ve kamera onu yalnız **bulunduğu** karede görür.

    Eski sürüm her karede merkezde bir hedef varsayıyordu: araç boş
    karede de "tespit" yapıp aramayı yarıda kesiyordu (karar 414). Boş
    karede desen tamamlanır, dolu karede obje bulununca biter; ikisinde
    de araç yüzeye çıkmadan önce karenin ortasına döner.
    """
    _, guidance = mission_run
    records = {r.frm: r for r in guidance.fsm.history}
    for phase in (Phase.SQUARE_1, Phase.SQUARE_2):
        record = records[phase]
        assert record.reason == "tamamlandı", f"{phase} {record.reason} ile bitti"

    assert guidance.object_found_t is not None, guidance.summary()
    full = Phase.SQUARE_1 if guidance.object_square == "kare1" else Phase.SQUARE_2
    entries = {r.to: r.t for r in guidance.fsm.history}
    assert entries[full] - 20.0 <= guidance.object_found_t <= records[full].t
    # Araç kareye girdiği anda çıkışa geçmez: önce ortaya gelir.
    for phase in (Phase.SQUARE_1, Phase.SQUARE_2):
        assert records[phase].t - entries[phase] > 1.0, f"{phase} anında bitti"


def test_t33_the_vehicle_stays_inside_the_field(mission_run):
    """Araç saha sınırları içinde kalır ve zemine çarpmaz."""
    result, guidance = mission_run
    p = result.channels["truth.p_n"]
    x, y, z = p.column("x"), p.column("y"), p.column("z")
    for xi, yi in zip(x[::20], y[::20], strict=False):
        assert guidance.field_geometry.within_bounds((xi, yi)), f"saha dışı: ({xi:.1f}, {yi:.1f})"
    assert z.max() < guidance.field_geometry.bottom_depth - 1.0, f"zemine yaklaştı: {z.max():.2f} m"
    assert z.min() > -0.5, f"su üstüne çıktı: {z.min():.2f} m"


def test_t33_phase_is_recorded_in_the_channels(mission_run):
    """Görev durumu kayda geçer: faz, çapraz yol hatası, tespit."""
    result, guidance = mission_run
    for name in (
        "mission.phase",
        "mission.t_in_phase",
        "mission.cross_track",
        "mission.detect_confirmed",
    ):
        assert name in result.channels, f"kanal yok: {name}"
    phase = result.channels["mission.phase"].values[:, 0]
    assert phase[-1] == guidance.phase_index(Phase.ARRIVAL)
    # Faz indisi monoton artar (geri dönüş yok, iptal yok).
    assert np.all(np.diff(phase) >= 0.0), "faz indisi geriye gitti"


# --- T34: durum makinesi kilitlenmez -------------------------------------


def test_t34_the_plan_is_proved_deadlock_free():
    """Yapısal kanıt: her fazdan nihai faza **zaman aşımı kenarlarıyla** ulaşılır.

    Kanıt `guard` kenarlarını hiç kullanmaz. Bir guard'ın "bir gün doğru
    olacağını" varsaymak kanıt değildir; zaman aşımı ise her zaman
    gerçekleşir.
    """
    distance = verify_no_deadlock(default_plan())
    assert set(distance) == set(default_plan()), "bazı fazlar nihaiye ulaşamıyor"
    assert distance[Phase.ARRIVAL] == 0
    assert distance[Phase.ABORT] == 0
    assert distance[Phase.PREP] == 10, f"hazırlıktan nihaiye {distance[Phase.PREP]} geçiş"


@pytest.mark.parametrize("phase", [p for p in default_plan() if p not in TERMINAL])
def test_t34_every_phase_exits_on_timeout(phase):
    """Her fazda zaman aşımı **zorlanır** ve fazdan çıkılır.

    Yapısal kanıt grafiğin doğru olduğunu gösterir; bu test kodun o
    grafiği gerçekten uyguladığını gösterir. İkisi ayrı iddialardır.
    """
    plan = default_plan()
    fsm = MissionFsm(plan=plan, phase=phase, entered_at=0.0)
    spec = plan[phase]
    # Hiçbir guard'ı tatmin etmeyen bağlam: yalnızca zaman aşımı kalır.
    context = MissionContext(t=0.0, mission_timeout=1e9)
    assert fsm.step(context) is phase, "guard yanlışlıkla tatmin oldu"
    context.t = spec.timeout + 1e-9
    assert fsm.step(context) is spec.on_timeout, f"{phase} zaman aşımında çıkmadı"


def test_t34_the_mission_always_terminates_under_random_contexts():
    """Rastgele bağlamlarla 10 dakika koşum: her tohum nihai faza varır.

    Guard'lar rastgele doğru/yanlış olur. Kilitlenme yoksa her koşu
    nihai bir fazda bitmek zorunda -- hangi tohum olursa olsun.
    """
    rng = np.random.default_rng(7)
    for trial in range(200):
        fsm = MissionFsm()
        t = 0.0
        while t < 1200.0 and not fsm.done:
            t += 0.5
            fsm.step(
                MissionContext(
                    t=t,
                    depth=float(rng.uniform(0.0, 10.0)),
                    surfaced=bool(rng.random() < 0.3),
                    gnss_fix=bool(rng.random() < 0.3),
                    inside_square=bool(rng.random() < 0.1),
                    square_done=bool(rng.random() < 0.05),
                    leg_finished=bool(rng.random() < 0.05),
                    at_arrival=bool(rng.random() < 0.05),
                    mission_timeout=600.0,
                )
            )
        assert fsm.done, f"deneme {trial}: t={t:.1f}'de hâlâ {fsm.phase}"


def test_t34_abort_is_reachable_from_every_phase():
    """İptal her fazdan erişilebilir ve her şeyin önünde gelir."""
    for phase in default_plan():
        fsm = MissionFsm(phase=phase, entered_at=0.0)
        result = fsm.step(MissionContext(t=1.0, abort_reason="deneme"))
        if phase in TERMINAL:
            assert result is phase, "nihai fazdan çıkıldı"
        else:
            assert result is Phase.ABORT, f"{phase} iptale gitmedi"
            assert "deneme" in fsm.history[-1].reason


def test_t34_mission_timeout_goes_to_abort():
    """Toplam süre dolunca iptale gidilir, varışa değil.

    Kalan süre sıfırken varışa yönelmek puan getirmez (`SP` kalan
    süreyle çarpılır) ve aracın nerede olduğunu belirsizleştirir.
    """
    fsm = MissionFsm(phase=Phase.TRANSIT_1, entered_at=0.0)
    assert fsm.step(MissionContext(t=600.0, mission_timeout=600.0)) is Phase.ABORT
    assert "görev süresi" in fsm.history[-1].reason


def test_t34_a_plan_with_a_deadlock_is_refused():
    """**Testin boş olmadığının kanıtı**: kilitli bir plan reddedilir."""
    plan = default_plan()
    # Zaman aşımı kendine dönen bir faz: sonsuz döngü.
    plan[Phase.TRANSIT_1] = PhaseSpec(
        timeout=10.0, on_timeout=Phase.TRANSIT_1, nominal=Phase.SQUARE_1
    )
    with pytest.raises(DeadlockError, match="ulaşılamıyor"):
        verify_no_deadlock(plan)

    # Zaman aşımı olmayan, nihai olmayan faz.
    plan = default_plan()
    plan[Phase.SQUARE_1] = PhaseSpec(
        timeout=None, on_timeout=Phase.SURFACE_1, nominal=Phase.SURFACE_1
    )
    with pytest.raises(DeadlockError, match="zaman aşımı yok"):
        verify_no_deadlock(plan)

    # Nihai faz yok.
    plan = {Phase.PREP: PhaseSpec(timeout=1.0, on_timeout=Phase.PREP, nominal=Phase.PREP)}
    with pytest.raises(DeadlockError):
        verify_no_deadlock(plan)


def test_t34_a_backward_timeout_is_a_deadlock():
    """Geriye dönen zaman aşımı kilitlenmedir ve yakalanır.

    `dalış -> seyir -> dalış` döngüsü en kolay kilitlenme biçimi.
    """
    plan = default_plan()
    plan[Phase.TRANSIT_1] = PhaseSpec(timeout=10.0, on_timeout=Phase.DIVE_1, nominal=Phase.SQUARE_1)
    plan[Phase.DIVE_1] = PhaseSpec(
        timeout=10.0, on_timeout=Phase.TRANSIT_1, nominal=Phase.TRANSIT_1
    )
    with pytest.raises(DeadlockError, match="ulaşılamıyor"):
        verify_no_deadlock(plan)


# --- T35: kare içi kararı ------------------------------------------------


def test_t35_square_membership_is_geometrically_correct():
    """Chebyshev metriği: kare için doğru olan budur.

    Öklit uzaklığı köşelerde yanlış karar verir. 10 m kenarlı karede
    köşe merkezden 7.07 m uzaktır ama **içeridedir**.
    """
    square = Square(name="t", x=0.0, y=0.0, size=10.0, hysteresis=0.0)
    assert square.inside((0.0, 0.0))
    assert square.inside((4.9, 4.9)), "köşeye yakın nokta içeride sayılmadı"
    assert not square.inside((5.1, 0.0))
    assert not square.inside((0.0, 5.1))
    assert not square.inside((5.1, 5.1))
    assert square.signed_distance((4.9, 4.9)) == pytest.approx(-0.1)
    assert square.signed_distance((7.0, 0.0)) == pytest.approx(2.0)
    # Köşelerin merkeze Öklit uzaklığı 7.07 m; yine de içeride.
    corners = square.corners()
    for corner in corners:
        assert np.linalg.norm(corner) == pytest.approx(5.0 * math.sqrt(2.0))
        assert square.signed_distance(corner) == pytest.approx(0.0, abs=1e-12)


def test_t35_rotated_squares_are_handled():
    """Döndürülmüş kare: karar yerel çerçevede verilir."""
    square = Square(name="t", x=10.0, y=0.0, size=10.0, heading=math.radians(45.0), hysteresis=0.0)
    assert square.inside((10.0, 0.0))
    # 45° dönmüş karenin köşeleri **eksenler üzerinde**: yerel (5, −5)
    # NED'de (+7.071, 0)'a düşer. İlk yazımda köşeyi 45° yönünde
    # sanmıştım; orası tam tersine kenarın ortasıdır ve 5 m'de biter.
    diagonal = 5.0 * math.sqrt(2.0)
    assert square.inside((10.0 + diagonal - 0.05, 0.0)), "köşeye yakın nokta içeride"
    assert not square.inside((10.0 + diagonal + 0.05, 0.0)), "köşe ucunun ötesi dışarıda"
    edge = (10.0 + 5.05 * math.cos(math.radians(45.0)), 5.05 * math.sin(math.radians(45.0)))
    assert not square.inside(edge), "kenar ortasının ötesi içeride sayıldı"


def test_t35_the_boundary_decision_is_stable_with_hysteresis():
    """Sınırda histerezis: girmek `−h`, çıkmak `+h`.

    Histerezis olmadan sınırda duran gürültülü bir konum kestirimi
    durum makinesini saniyede onlarca kez tetikler. Ölçüm (h = 0.25 m):
    tam sınırda (d = 0) girilmez ama içerideyken çıkılmaz.
    """
    square = Square(name="t", x=0.0, y=0.0, size=10.0, hysteresis=0.25)
    boundary = (5.0, 0.0)
    assert not square.inside(boundary, previously_inside=False), "sınırda girildi"
    assert square.inside(boundary, previously_inside=True), "sınırda çıkıldı"
    # Histerezis bandı: içeride kalmak için 5.25'e kadar, girmek için 4.75.
    assert square.inside((5.24, 0.0), previously_inside=True)
    assert not square.inside((5.26, 0.0), previously_inside=True)
    assert not square.inside((4.76, 0.0), previously_inside=False)
    assert square.inside((4.74, 0.0), previously_inside=False)


def test_t35_boundary_noise_does_not_chatter():
    """Sınırda gürültülü konum: histerezisli karar kaç kez değişir.

    σ = 0.1 m gürültüyle sınırda 2000 örnek. Histerezis kapalıyken
    karar yüzlerce kez değişir; açıkken birkaç kez. Bu testin amacı
    histerezisin **ölçülebilir** faydasını sabitlemek.
    """
    rng = np.random.default_rng(3)
    noise = rng.normal(0.0, 0.1, 2000)

    def flips(hysteresis: float) -> int:
        square = Square(name="t", x=0.0, y=0.0, size=10.0, hysteresis=hysteresis)
        state = True
        count = 0
        for n in noise:
            new = square.inside((5.0 + n, 0.0), previously_inside=state)
            count += int(new != state)
            state = new
        return count

    without = flips(0.0)
    with_h = flips(0.25)
    assert without > 500, f"histerezissiz yalnızca {without} kez değişti; test boş"
    # Histerezis titremeyi **bitirmez**, iki buçuk σ'ya iter: σ = 0.1 m'de
    # h = 0.25 m geçişi %0.6 olasılığa indirir. Sıfır beklemek yanlıştı.
    assert with_h < 0.05 * without, f"histerezisli {with_h} kez değişti ({without} yerine)"


# --- güdüm -----------------------------------------------------------------


def test_cross_track_geometry_is_exact():
    """Çapraz yol hatası ve ilerleme kapalı formla birebir."""
    geometry = cross_track((0.0, 0.0), (10.0, 0.0), (3.0, 2.0))
    assert geometry.s == pytest.approx(3.0)
    assert geometry.e == pytest.approx(2.0), "sağa pozitif değil"
    assert geometry.course == pytest.approx(0.0)
    assert geometry.remaining == pytest.approx(7.0)
    assert geometry.progress == pytest.approx(0.3)

    # 45°'lik ayak.
    geometry = cross_track((0.0, 0.0), (10.0, 10.0), (0.0, 10.0))
    assert geometry.course == pytest.approx(math.pi / 4.0)
    assert geometry.s == pytest.approx(10.0 / math.sqrt(2.0) * 1.0, rel=1e-9)
    assert geometry.e == pytest.approx(10.0 / math.sqrt(2.0), rel=1e-9)

    # Sıfır uzunluklu ayak: açı tanımsız, bu bildirilir.
    geometry = cross_track((1.0, 1.0), (1.0, 1.0), (1.0, 4.0))
    assert geometry.length == 0.0
    assert geometry.e == pytest.approx(3.0)


def test_los_saturates_at_ninety_degrees():
    """Büyük çapraz yol hatasında komut en çok 90° sapar.

    Oransal bir yasa 90°'yi aşıp aracı yoldan **uzaklaştırabilirdi**.
    `atan` biçimi bunu yapısal olarak engeller.
    """
    config = LosConfig(lookahead=6.0)
    for error in (0.0, 1.0, 10.0, 1000.0):
        geometry = cross_track((0.0, 0.0), (100.0, 0.0), (0.0, error))
        course = los_course(geometry, config)
        assert -math.pi / 2.0 < course <= 0.0
    # Küçük hatada eğim −1/Δ.
    small = cross_track((0.0, 0.0), (100.0, 0.0), (0.0, 0.06))
    assert los_course(small, config) == pytest.approx(-0.06 / 6.0, rel=1e-3)


def test_path_follower_advances_when_the_waypoint_is_passed():
    """Yakalama yarıçapına girilmeden geçilen waypoint de biter.

    Yalnızca yarıçap ölçütü olsaydı akıntıda ya da dar dönüşte nokta
    ıskalanır ve araç sonsuza kadar geri dönmeye çalışırdı.
    """
    follower = PathFollower(
        [
            Waypoint(x=10.0, y=0.0, depth=5.0, capture_radius=0.5, name="a"),
            Waypoint(x=20.0, y=0.0, depth=5.0, capture_radius=0.5, name="b"),
        ],
        start=np.zeros(2),
    )
    estimate = StateEstimate(t=0.0, p_xy=np.array([11.0, 5.0]), v_b=np.array([0.5, 0.0, 0.0]))
    follower.step(estimate, 0.02)
    assert follower.index == 1, "ıskalanan waypoint'te takılı kaldı"


def test_path_follower_holds_course_without_a_position_fix():
    """Yatay konum bilinmiyorsa son kerteriz korunur, (0,0) varsayılmaz.

    DVL kilidi yokken `p_xy is None` gelir. Sıfır varsaymak aracı saha
    dışına götürür.
    """
    follower = PathFollower([Waypoint(x=10.0, y=10.0, depth=5.0)], start=np.zeros(2))
    with_fix = follower.step(StateEstimate(t=0.0, p_xy=np.array([0.0, 0.0]), v_b=np.zeros(3)), 0.02)
    without = follower.step(StateEstimate(t=0.1, p_xy=None, v_b=None), 0.02)
    assert without.yaw == pytest.approx(with_fix.yaw)
    assert follower.last is not None


def test_sideslip_compensation_matches_the_closed_form():
    """Sürüklenme telafisi: kerteriz komutu `χ − β`.

    Yan akıntıda yer üstü yolu yola oturması için kerteriz yol
    açısından sapmak zorundadır; bu M3'ün akıntı modelinden
    kendiliğinden çıkar (karar 115'in güdüm karşılığı).
    """
    follower = PathFollower(
        [Waypoint(x=100.0, y=0.0, depth=5.0)],
        config=LosConfig(lookahead=6.0, compensate_sideslip=True),
        start=np.zeros(2),
    )
    estimate = StateEstimate(t=0.0, p_xy=np.array([10.0, 0.0]), v_b=np.array([0.8, 0.3, 0.0]))
    reference = follower.step(estimate, 0.02)
    beta = math.atan2(0.3, 0.8)
    assert follower.last_sideslip == pytest.approx(beta)
    assert reference.yaw == pytest.approx(wrap_pi(-beta), abs=1e-12)

    # Çok küçük hızda telafi uygulanmaz: atan2 gürültüye çok duyarlı.
    follower.reset()
    slow = StateEstimate(t=0.0, p_xy=np.array([10.0, 0.0]), v_b=np.array([0.05, 0.3, 0.0]))
    follower.step(slow, 0.02)
    assert follower.last_sideslip == 0.0


def test_waypoint_refuses_an_ambiguous_vertical_axis():
    """Derinlik **ve** irtifa birlikte verilemez: çelişki üretir."""
    with pytest.raises(ValueError, match="tam olarak biri"):
        Waypoint(x=0.0, y=0.0, depth=5.0, altitude=2.0)
    with pytest.raises(ValueError, match="tam olarak biri"):
        Waypoint(x=0.0, y=0.0)


# --- Dubins ----------------------------------------------------------------


def test_dubins_path_is_at_least_the_straight_line():
    """Dubins yolu düz çizgiden kısa olamaz ve örneklediği uç noktaya varır."""
    rng = np.random.default_rng(11)
    for _ in range(40):
        start = (0.0, 0.0, float(rng.uniform(-math.pi, math.pi)))
        goal = (
            float(rng.uniform(-30.0, 30.0)),
            float(rng.uniform(-30.0, 30.0)),
            float(rng.uniform(-math.pi, math.pi)),
        )
        path = dubins_path(start, goal, radius=1.0)
        straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
        assert path.length >= straight - 1e-9, "Dubins yolu düz çizgiden kısa"
        end = path.sample(200)[-1]
        assert end[0] == pytest.approx(goal[0], abs=1e-6)
        assert end[1] == pytest.approx(goal[1], abs=1e-6)
        assert wrap_pi(end[2] - goal[2]) == pytest.approx(0.0, abs=1e-6)


def test_dubins_constraint_is_nearly_inactive_for_this_vehicle():
    """**Ölçülmüş bulgu**: bu araçta eğrilik kısıtı neredeyse etkisiz.

    `yaw_rate_limit = 0.8 rad/s` ve seyir hızı 0.6 m/s ile en küçük
    dönüş yarıçapı `R = u/r = 0.75 m`. 10 m uzaktaki bir hedefe Dubins
    yolu düz çizgiden yalnızca birkaç yüzde uzun. Dubins yine de
    uygulandı çünkü daha hızlı bir konfigürasyonda (ya da dönüş sınırı
    düşürülürse) kısıt etkinleşir; ama bugünkü araç için waypoint'ler
    arası düz parçalar yeterlidir ve bu belgelenmek zorunda.
    """
    from uwsim.autonomy.control import ControllerConfig

    radius = minimum_turn_radius(0.6, ControllerConfig().yaw_rate_limit)
    assert radius == pytest.approx(0.75, rel=1e-9)

    # 90° dönüşle 10 m ileri: Dubins fazlası küçük.
    path = dubins_path((0.0, 0.0, 0.0), (10.0, 0.0, math.pi / 2.0), radius=radius)
    assert path.length / 10.0 < 1.15, f"fazlalık %{(path.length / 10.0 - 1) * 100:.0f}"

    # Yarıçap 10 kat büyütülürse kısıt **etkinleşir**: testin boş
    # olmadığının kanıtı.
    tight = dubins_path((0.0, 0.0, 0.0), (10.0, 0.0, math.pi / 2.0), radius=7.5)
    assert tight.length / 10.0 > 1.5


# --- tespit vekili ---------------------------------------------------------


def test_detection_rate_is_step_size_independent():
    """Tespit bir **oran**; adım boyutunu değiştirmek sonucu değiştirmez.

    Doğrudan "her adımda p olasılıkla tespit" dersek 1 kHz'de koşan bir
    simülasyon 50 Hz'de koşandan 20 kat hızlı tespit eder ve sonuç
    integrasyon adımına bağlı hale gelir.
    """
    model = DetectionModel(rate_max=0.8, visibility=8.0)
    lam = model.rate(4.0, 0.0)
    for dt in (0.001, 0.02, 0.1):
        # Beklenen tespit sayısı λ·T, adımdan bağımsız.
        steps = int(round(10.0 / dt))
        expected = steps * model.probability(4.0, 0.0, dt)
        assert expected == pytest.approx(lam * 10.0, rel=0.06)
    assert model.expected_time(4.0, 0.0) == pytest.approx(1.0 / lam)


def test_detection_respects_the_field_of_view():
    """Görüş açısı dışında tespit olmaz; kenarda oran yumuşak sıfırlanır."""
    model = DetectionModel(half_fov=math.radians(30.0))
    assert model.rate(4.0, 0.0) > 0.0
    assert model.rate(4.0, math.radians(29.0)) > 0.0
    assert model.rate(4.0, math.radians(31.0)) == 0.0
    # Kenarda kosinüs biçimi: türev de sıfır, yani titreyen bir kerteriz
    # tespit oranını zıplatmaz.
    assert model.rate(4.0, math.radians(29.9)) < 0.01 * model.rate(4.0, 0.0)
    assert model.rate(0.1, 0.0) == 0.0, "çok yakında tespit olmamalı"


def test_detection_confirmation_needs_the_target_in_view():
    """Onay: ilk tespitten sonra hedefin görüşte **kalması**.

    İlk yazımda her kaçan Bernoulli denemesi sayacı sıfırlıyordu; adım
    başına olasılık 0.02 s'de yalnızca %1 olduğu için 50 adım üst üste
    isabet beklemek pratikte imkânsızdı ve 120 saniyelik kare
    fazlarının **ikisi de** tespitsiz zaman aşımına düştü. Oran modeli
    doğruydu, onay ölçütü yanlıştı.
    """
    model = DetectionModel(rate_max=5.0, confirm_time=1.0)
    tracker = DetectionTracker(model)
    rng = np.random.default_rng(0)
    for step in range(200):
        tracker.step(step * 0.02, 0.02, 3.0, 0.0, rng)
    assert tracker.confirmed, "görüşte kalan hedef onaylanmadı"
    assert tracker.first_detection_t is not None
    # Onay, ilk tespitin **kendi adımı dahil** 1.0 s biriktiğinde gelir,
    # yani duvar saatinde geçen süre `confirm_time − dt`dir. Ayrık
    # sayımın doğru muhasebesi bu.
    assert tracker.confirm_t >= tracker.first_detection_t + 1.0 - 0.02 - 1e-9

    # Görüş açısı dışındaysa hiç onaylanmaz.
    out = DetectionTracker(model)
    for step in range(200):
        out.step(step * 0.02, 0.02, 3.0, math.pi / 2.0, rng)
    assert not out.detected and not out.confirmed


def test_detection_counter_resets_when_the_target_leaves_view():
    """Hedef görüşten çıkarsa onay sayacı sıfırlanır; onay geri alınmaz."""
    tracker = DetectionTracker(DetectionModel(rate_max=50.0, confirm_time=1.0))
    rng = np.random.default_rng(1)
    for step in range(20):  # 0.4 s görüşte
        tracker.step(step * 0.02, 0.02, 3.0, 0.0, rng)
    assert tracker.detected and not tracker.confirmed
    tracker.step(0.42, 0.02, 3.0, math.pi / 2.0, rng)  # görüşten çıktı
    assert tracker.held == 0.0
    for step in range(60):  # yeniden 1.2 s görüşte
        tracker.step(0.44 + step * 0.02, 0.02, 3.0, 0.0, rng)
    assert tracker.confirmed
    tracker.step(2.0, 0.02, 3.0, math.pi / 2.0, rng)
    assert tracker.confirmed, "onaylanmış tespit geri alındı"


def test_relative_geometry_is_body_referenced():
    """Kerteriz gövdeye göre: aracın kerterizi dönünce hedef kerterizi döner."""
    distance, bearing = relative_geometry((0.0, 0.0), 0.0, (10.0, 0.0))
    assert distance == pytest.approx(10.0)
    assert bearing == pytest.approx(0.0)
    _, bearing = relative_geometry((0.0, 0.0), math.pi / 2.0, (10.0, 0.0))
    assert bearing == pytest.approx(-math.pi / 2.0)
    _, bearing = relative_geometry((0.0, 0.0), 0.0, (0.0, 10.0))
    assert bearing == pytest.approx(math.pi / 2.0)


# --- saha ------------------------------------------------------------------


def test_the_field_declares_what_is_still_unknown(field_geometry):
    """`TBD` ile işaretli her değer raporlanır.

    Şartname saha ölçülerini sonradan açıklayacak. Tahmin edilmiş bir
    sayının ölçülmüş gibi rapora girmesi, bu projenin yapabileceği en
    kötü hatanın küçük bir örneğidir.
    """
    unknown = field_geometry.unknown_values()
    # Deniz derinliği hâlâ duyurulmadı (Madde 4.3.1); 20 m yalnızca
    # basınç dayanımı şartıdır (Madde 4.1.1).
    assert "bottom_depth" in unknown
    assert "4.3.1" in field_geometry.sources["bottom_depth"]
    # Kare **boyu** artık varsayım değil: Madde 7.2.1 "en az 4 m x 4 m".
    assert "squares.kare1" not in unknown and "squares.kare2" not in unknown
    assert len(unknown) >= 4


def test_a_hysteresis_wider_than_the_square_is_refused():
    """Yarım kenardan büyük histerezis kareye girmeyi imkânsız yapar."""
    with pytest.raises(ValueError, match="histerezis"):
        Square(name="t", x=0.0, y=0.0, size=4.0, hysteresis=2.0)


def test_search_pattern_covers_the_square(field_geometry):
    """Biçme deseni kareyi kapsar ve kare içinde kalır.

    İlk tasarım merkez çevresinde dönen bir çokgendi: yörüngede
    kerteriz teğetseldir, araç merkeze **hiç bakmaz** ve hedef 30°'lik
    görüş açısının dışında kalır. Ölçüm: iki kare fazının ikisi de 120 s
    zaman aşımına düştü.
    """
    square = field_geometry.square("kare1")
    waypoints = square_search(square, MissionProfile())
    assert len(waypoints) >= 6
    for wp in waypoints:
        assert square.signed_distance(wp.xy) <= 0.0, f"{wp.name} kare dışında"
    # Şerit aralığı kareyi kapsar: en uzak nokta bir şeride yakın olmalı.
    lanes = sorted({round(float(square.local(wp.xy)[1]), 3) for wp in waypoints})
    gaps = np.diff(lanes)
    assert gaps.max() <= MissionProfile().lane_spacing + 1e-6
    half = square.size / 2.0 - 0.5
    assert lanes[0] == pytest.approx(-half) and lanes[-1] == pytest.approx(half)
    # Şerit sayısı tek: ortadaki şerit merkezden geçer, yani o şerit
    # boyunca kare merkezinin kerterizi sıfırdır. 4 m'lik karede bu
    # tespitin **koşulu** (karar 232).
    assert len(lanes) % 2 == 1, f"çift şerit: merkezden geçen şerit yok ({lanes})"
    assert lanes[len(lanes) // 2] == pytest.approx(0.0)


def test_the_full_mission_scores_every_item(mission_run):
    """Tam görev bütün puan kalemlerini alır ve SP kalan süreyle ölçülür.

    Puanlama yörüngeden okunur, durum makinesinin iddiasından değil:
    "Kare 1 tamamlandı" demek yüzeye kare **içinde** çıkıldığı anlamına
    gelmez. Ölçüm: GP 100/100, varış t = 397.6 s, kalan 202 s,
    SP = 100 × 202/600 = 33.7.
    """
    from uwsim.mission.scoring import TOTAL_GP, score_run

    result, guidance = mission_run
    card = score_run(result, guidance)
    assert card.gp == pytest.approx(TOTAL_GP), f"eksik kalemler: {card.missing()}\n{card.summary()}"
    assert card.completed
    assert not card.aborted
    assert card.t_finish is not None and 300.0 < card.t_finish < 600.0
    assert card.sp == pytest.approx(100.0 * card.remaining / 600.0)
    # Yüzeye çıkışlar kare **içinde** olmuş olmalı; döküm zamanları taşır.
    assert "kare1_yuzey_t" in card.detail and "kare2_yuzey_t" in card.detail
    assert card.detail["kare1_yuzey_t"] < card.detail["kare2_yuzey_t"]
    # Varış, Kare 2'den **sonra**.
    assert card.detail["varis_t"] > card.detail["kare2_yuzey_t"]
    # Araç varış yarıçapından çıkmış olmalı (yoksa puan t = 0'da verilir).
    assert card.detail["ayrilis_t"] < card.detail["varis_t"]
