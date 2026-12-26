"""Görev puanı **gerçekten** kazanılmış olmalı (kararlar 414-426).

Buradaki her test, puanı ya da kestirimi sessizce şişiren ölçülmüş bir
hatanın geri dönmesini yakalar.
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

import uwsim.autonomy.nav as nav_module
from tools.kampanya import CASES, WORLD
from uwsim import SOURCE_TAG
from uwsim.autonomy.control import StateEstimate
from uwsim.core.bus import Measurement, MeasurementBus
from uwsim.core.signals import ChannelRecorder
from uwsim.io.replay import replay_from_run, write_viewer
from uwsim.mission.autonomy import MissionGuidance, MissionProfile, square_search
from uwsim.mission.detection import DetectionModel, ObjectCamera
from uwsim.mission.field import Square, load_field
from uwsim.mission.fsm import MissionContext, Phase, default_plan, verify_no_deadlock
from uwsim.mission.run import MissionSetup, run_mission
from uwsim.mission.scoring import MAX_SURFACE_SECONDS, MAX_SURFACINGS, score_run
from uwsim.params.loader import load_env, load_vehicle
from uwsim.perception.optics import CameraSpec, OpticalDetectionModel

FIELD = "configs/fields/teknofest_2027.yaml"


@pytest.fixture(scope="module")
def geometry():
    return load_field(FIELD)


# --- kamera gerçeği görür --------------------------------------------------


def _watch(model, position, seconds=60.0, yaw=0.0) -> bool:
    """Aracı bir noktada sabit tutar; kamera objeyi onayladı mı."""
    camera = ObjectCamera(model, np.array([0.0, 0.0, 20.0]))
    truth = SimpleNamespace(p_n=np.asarray(position, float), euler=np.array([0.0, 0.0, yaw]))
    rng = np.random.default_rng(0)
    out = [
        camera.sample(k * 0.1, truth, None, None, rng)[0].value[0]
        for k in range(int(seconds / 0.1))
    ]
    return bool(out[-1])


def test_the_camera_sees_from_where_the_vehicle_really_is():
    """Objeden uzaktaki araç, kestirimi ne derse desin tespit yapamaz."""
    model = DetectionModel()
    assert _watch(model, (-2.0, 0.0, 15.0))
    assert not _watch(model, (-2.0, 0.0, 15.0), yaw=np.pi), "arkasındaki objeyi gördü"
    # Sönüm kuyruğu kesilmeden önce kamera objeyi seyirde 25 m'den görüyordu.
    assert not _watch(model, (-(model.visibility + 1.0), 0.0, 15.0), seconds=600.0)


def test_the_optical_model_uses_the_real_altitude():
    """Aynı model 0,4 m'den görür, 16 m'den göremez; nominal irtifa karışmaz."""
    model = OpticalDetectionModel(camera=CameraSpec(altitude=0.4))
    assert _watch(model, (-0.2, 0.0, 19.6))
    assert not _watch(model, (-0.2, 0.0, 4.0))
    assert model.rate(0.2, 0.0, 0.4) == model.rate(0.2, 0.0)


def test_the_object_can_sit_anywhere_in_its_square(geometry):
    guidance = MissionGuidance(
        geometry, detection=DetectionModel(), object_square="kare2", object_offset=(1.0, -0.5)
    )
    expected = [*(geometry.square("kare2").center + [1.0, -0.5]), geometry.bottom_depth]
    assert guidance.camera().target == pytest.approx(expected)


# --- puan çıkışa verilir ---------------------------------------------------


def _score(geometry, path):
    """`(t, x, y, z)` satırlarından puan kartı."""
    rec = ChannelRecorder()
    for t, *p in path:
        rec.record("truth.p_n", t, np.array(p, float), columns=("x", "y", "z"))
    guidance = MissionGuidance(geometry, detection=None, object_square="kare1")
    return score_run(SimpleNamespace(channels=rec.finish()), guidance)


def _tour(geometry, transit_depth):
    """Kare 1, Kare 2 ve varışta çıkan araç; ayaklar verilen derinlikte."""
    stops = [geometry.square("kare1").center, geometry.square("kare2").center, geometry.arrival]
    here, t, path = np.zeros(2), 0.0, [(0.0, 0.0, 0.0, 0.0)]
    for stop in stops:
        for s in np.linspace(0.0, 1.0, 40):
            t += 1.0
            path.append((t, *(here + s * (stop - here)), transit_depth))
        t += 1.0
        path.append((t, *stop, 0.1))
        here = stop
    # Bitişten sonra yüzeyde bekleme.
    return path + [(t + k, *here, 0.1) for k in range(1, 100)]


def test_swimming_on_the_surface_earns_nothing(geometry):
    """Karelere yüzeyden gidilemez (Madde 7.3.1).

    Ölçüldü: dalamayan araç bütün parkuru yüzeyden gezip 100 puan alıyordu.
    """
    assert _score(geometry, _tour(geometry, 5.0)).gp == pytest.approx(70.0)
    assert _score(geometry, _tour(geometry, 0.1)).gp == 0.0


def test_waiting_after_the_finish_is_not_surface_time(geometry):
    card = _score(geometry, _tour(geometry, 5.0))
    assert card.surfacings == 3
    assert card.surface_seconds < 5.0, "bitişten sonraki bekleme bütçeye yazıldı"


# --- GPS durakları ---------------------------------------------------------


def test_the_gnss_stops_fit_the_surfacing_budget():
    """Araca takılı GPS planı kilitlenmez ve 5 çıkışı aşmaz (Madde 7.3.1)."""
    plan = default_plan(gnss_stops=True)
    assert set(verify_no_deadlock(plan)) == set(plan)
    surfacing = {Phase.FIX_1, Phase.SURFACE_1, Phase.SURFACE_2, Phase.FIX_3, Phase.ARRIVAL}
    assert surfacing <= set(plan)
    assert len(surfacing) == MAX_SURFACINGS
    # Şamandıralı seçenekte ek çıkış yasak: varsayılan plan durak içermez.
    assert not {Phase.FIX_1, Phase.FIX_3} & set(default_plan())


def test_the_wait_for_a_fix_starts_at_the_surface():
    """Çıkış süresi beklemeden yenmez.

    Ölçüldü: bekleme faz başından 25 s sayılıyordu, 7 m'den çıkmak 14 s,
    RTK 12 s sürüyor; araç her durakta konumu bir saniyeyle kaçırıyordu.
    """
    plan = default_plan(gnss_stops=True)
    waits = [plan[p] for p in (Phase.FIX_1, Phase.SURFACE_1, Phase.FIX_3)]
    rtk = 2.0 + 10.0  # warm_ttff + rtk_convergence (configs/sensors/auv_2027_akis.yaml)
    for spec in waits:
        assert not spec.guard(MissionContext(surfaced=True, surface_time=rtk))
        assert spec.guard(MissionContext(surfaced=True, surface_time=rtk, gnss_fix=True))
        assert spec.guard(MissionContext(surfaced=True, surface_time=18.0)), "sonsuz bekliyor"
    # GPS hiç gelmese bile üç bekleme 60 s'lik yüzey bütçesine sığar.
    ends = [s for s in range(60) if waits[0].guard(MissionContext(surface_time=float(s)))]
    assert 3 * ends[0] < MAX_SURFACE_SECONDS


# --- arama deseni ----------------------------------------------------------


def test_a_narrow_swath_gets_narrow_lanes(geometry):
    """0,4 m irtifada kamera ~0,57 m tarar; 1,5 m'lik taban kareyi boş bırakıyordu."""
    square = geometry.square("kare1")
    waypoints = square_search(square, MissionProfile(lane_spacing=0.57))
    lanes = np.unique([round(float(square.local(wp.xy)[1]), 6) for wp in waypoints])
    assert np.diff(lanes).max() <= 0.57
    assert all(wp.capture_radius <= np.diff(lanes).min() + 1e-6 for wp in waypoints)
    with pytest.raises(ValueError, match="lane_spacing"):
        square_search(square, MissionProfile(lane_spacing=0.0))


def test_the_search_starts_at_the_centre_and_leaves_no_gap(geometry):
    """Süre biterse kenar eksik kalmalı, merkez değil; halkalar arası boşluk kalmamalı."""
    square = geometry.square("kare1")
    path = np.array(
        [square.local(w.xy) for w in square_search(square, MissionProfile(lane_spacing=0.57))]
    )
    assert path[0] == pytest.approx([0.0, 0.0])
    walked = np.concatenate([np.linspace(a, b, 60) for a, b in zip(path, path[1:], strict=False)])
    grid = np.stack(np.meshgrid(*[np.linspace(-1.5, 1.5, 31)] * 2), axis=-1).reshape(-1, 1, 2)
    gap = np.abs(grid - walked).max(axis=2).min(axis=1)
    assert gap.max() <= 0.57 / 2 + 0.03


def test_a_glimpsed_object_is_revisited_but_not_forever(geometry):
    """Kadrajdan ~1 s'de çıkan obje onaylanamıyordu: araç gördüğü yere döner."""
    guidance = MissionGuidance(geometry, detection=DetectionModel())
    guidance.fsm.phase = Phase.SQUARE_1
    here = geometry.square("kare1").center + [0.5, 0.0]
    estimate = StateEstimate(z=7.0, altitude=0.5, yaw=0.0, p_xy=here)
    guidance.step(0.0, estimate)
    bus = MeasurementBus()
    bus.publish(Measurement("camera.glimpse", 1.0, [0.0, 1.0]))  # 1 m sancakta
    guidance.observe(bus)
    assert guidance.step(1.0, estimate).yaw == pytest.approx(math.pi / 2)
    guidance.observe(bus)  # veri yolu son değeri tutar: aynı görme süreyi uzatmaz
    assert guidance.step(10.0, estimate).yaw == pytest.approx(math.pi / 2)
    assert guidance.step(12.0, estimate).yaw != pytest.approx(math.pi / 2)


def test_a_mark_outside_the_square_is_pulled_to_its_edge():
    square = Square(name="k", x=40.0, y=-15.0, size=4.0, heading=math.radians(30.0))
    inside = square.center + [0.3, -0.7]
    assert square.clamp(inside) == pytest.approx(inside)
    pulled = square.clamp(square.center + [5.0, 1.0])
    assert square.signed_distance(pulled) == pytest.approx(0.0, abs=1e-9)


def test_the_search_altitude_keeps_the_velocity_camera_alive():
    """Ölçüldü: 0,4 m'de kamera dipten 0,25 m'de, odak sınırının (0,3 m) altında kalıyor.

    Arama hız ölçümü olmadan yapılıyor, konum ~1 m kayıyor ve obje kaçıyordu.
    """
    for name, case in CASES.items():
        world = {**WORLD, **case}
        aid = yaml.safe_load(Path(world["sensors"]).read_text(encoding="utf-8"))["sensors"]["akis"]
        clearance = world["search"] - aid["position"]["value"][2]
        assert clearance >= aid["min_altitude"]["value"] + 0.04, name


# --- derinlik kilitlenmesi -------------------------------------------------


def _depth_error(monkeypatch, *, protected: bool) -> tuple[float, object]:
    """İtkiden dikey hız uyduran modelle 25 s dalış; en büyük derinlik hatası (m).

    Bugünkü model dikey hız üretmez; hata, onu üreten eski modelle kurulur.
    """
    vehicle = load_vehicle(MissionSetup().vehicle, load_env(MissionSetup().env))
    step = nav_module.ThrustVelocityModel.step

    def with_heave(self, f, yaw_rate, dt):
        v = step(self, f, yaw_rate, dt)
        tau = float((np.asarray(vehicle.b_thr) @ np.asarray(f))[2])
        a, b = vehicle.d_lin[2], vehicle.d_quad[2]
        v[2] = 1.15 * np.sign(tau) * (np.sqrt(a * a + 4.0 * b * abs(tau)) - a) / (2.0 * b)
        return v

    monkeypatch.setattr(nav_module.ThrustVelocityModel, "step", with_heave)
    if not protected:
        monkeypatch.setattr(nav_module, "MODEL_HEAVE_SIGMA", 0.15)
        cls = nav_module.EskfEstimator
        init, estimate = cls.__init__, cls._estimate

        def without_reacquire(self, *args, **kwargs):
            init(self, *args, **{**kwargs, "reacquire_gap": np.inf})

        def without_echo_hold(self, t, bus):
            self._last_altitude = None
            return estimate(self, t, bus)

        monkeypatch.setattr(cls, "__init__", without_reacquire)
        monkeypatch.setattr(cls, "_estimate", without_echo_hold)
    run = run_mission(
        MissionSetup(
            sensors="configs/sensors/auv_2027_akis.yaml",
            duration=25.0,
            model_velocity=True,
            model_speed_scale=1.15,
            estimate_current=True,
            profile=MissionProfile(cruise_altitude=1.2, search_altitude=1.2),
        )
    )
    channels = run.result.channels
    truth = channels["truth.p_n"]
    return float(np.abs(channels["est.z"].at(truth.t)[:, 0] - truth.values[:, 2]).max()), channels


def test_a_wrong_drag_model_cannot_silence_the_depth_sensor(monkeypatch):
    """Sönüm katsayısı %15 yanlış olan araç da gerçek derinliğini bilir.

    Zincir: kaçan iskandil yankısı irtifa halkasını susturuyor, itki
    zıplıyor, itkiden türeyen dikey hız filtreyi sürüklüyor ve kapı
    derinlik ölçümünü reddediyor. Ölçülen en büyük derinlik hatası (25 s):

    | koruma | hata |
    |---|---|
    | hiçbiri | 11.89 m |
    | yalnız yeniden kilitlenme | 0.29 m |
    | yalnız yankı tutma | 0.07 m |
    | yalnız bilgisiz dikey model | 0.01 m |
    """
    error, channels = _depth_error(monkeypatch, protected=True)
    assert error < 0.1
    # İskandil yankıların %10'unu kaybediyor; irtifa halkası susmamalı.
    altitude = channels["est.altitude"]
    assert np.isfinite(altitude.values[altitude.t > 1.0]).all()


def test_the_depth_lock_out_is_real(monkeypatch):
    """**Yukarıdaki testin boş olmadığının kanıtı.**"""
    error, _ = _depth_error(monkeypatch, protected=False)
    assert error > 1.0


def test_a_converged_gps_fix_is_never_thrown_away():
    """Kendinden fazla emin filtre RTK konumunu da reddediyordu.

    Ölçüldü: hata 2,7 m, beyan 0,47 m; kapı doğru konumu aykırı sayıyor,
    araç düzelmeden dalıyor ve kareyi 5 m ile kaçırıyordu. Yakınsamamış
    (metre mertebesi) çözüm için kapı aynen çalışır.
    """

    def position_after(sigma: float) -> np.ndarray:
        est = nav_module.EskfEstimator(gnss_channel="gnss", dvl_channel=None)
        est.filter.p[:2, :2] = np.eye(2) * 0.3**2
        bus = MeasurementBus()
        bus.set_time(0.0)
        bus.publish(Measurement("gnss", 0.0, [5.0, 0.0], sigma=[sigma, sigma]))
        est.update(0.0, bus)
        return est.filter.nominal.p_n[:2]

    assert position_after(0.03) == pytest.approx([5.0, 0.0], abs=0.05)
    assert position_after(0.3) == pytest.approx([0.0, 0.0], abs=0.05)


# --- görsel ikiz -----------------------------------------------------------


def test_the_viewer_file_carries_the_run_and_the_sim_label(tmp_path):
    run = run_mission(MissionSetup(duration=5.0))
    replay = replay_from_run(run, "deneme </script>")
    page = write_viewer([replay], tmp_path / "ikiz.html").read_text(encoding="utf-8")
    data = re.search(r'<script id="veri" type="application/json">(.*?)</script>', page, re.S)
    (loaded,) = json.loads(data.group(1))
    assert loaded["source"] == SOURCE_TAG
    assert loaded["label"] == "deneme </script>"
    assert len(loaded["t"]) == len(loaded["p"]) == len(loaded["nav"])
    assert "SİMÜLASYON" in page
    assert "http://" not in page.split('<script id="veri"')[0], "dosya internete bağlı"

    with pytest.raises(ValueError, match="source"):
        write_viewer([{**replay, "source": "saha"}], tmp_path / "x.html")


def test_the_viewer_names_every_phase():
    source = Path("viewer/src/main.js").read_text(encoding="utf-8")
    missing = [str(p.value) for p in Phase if f"{p.value}:" not in source]
    assert not missing, f"ekranda adı olmayan fazlar: {missing}"
