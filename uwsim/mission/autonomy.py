"""Görev güdümü: durum makinesini yol takibine ve tespite bağlar.

Mimari seçim: bu bir **güdüm** nesnesidir, yeni bir otonomi değil.
`ControlAutonomy`'nin beklediği `step(t, estimate) -> ControlReference`
arayüzünü sunar, böylece kontrol ve dağıtım katmanı görevin varlığını
bilmeden çalışmaya devam eder. `FixedReference` ile `MissionGuidance`
arasındaki fark çağıran için görünmez.

Tespiti güdüm **yapmaz**: kamera bir sensördür (`ObjectCamera`), gerçeği
o görür. Güdüm yalnız veri yolundaki sonucu okur (`observe`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from uwsim.autonomy.control import ControlReference, StateEstimate
from uwsim.autonomy.guidance import LosConfig, PathFollower, Waypoint, wrap_pi
from uwsim.mission.detection import ObjectCamera, relative_geometry
from uwsim.mission.field import FieldGeometry
from uwsim.mission.fsm import MissionContext, MissionFsm, Phase, default_plan

# Eşikler puanlayıcıyla **aynı** olmak zorunda: iki yerde tutulurken
# şartnamenin 4 m varış yarıçapı (Madde 7.2.1) yalnızca birinde
# güncellenirse güdüm puanlamadan başka bir yere nişan alır.
from uwsim.mission.scoring import ARRIVAL_RADIUS, SURFACE_DEPTH
from uwsim.sensors.base import sensor_rng

__all__ = ["ARRIVAL_RADIUS", "SURFACE_DEPTH", "MissionGuidance", "MissionProfile", "square_search"]

#: Varışta nişan alınan yarıçap (m). Puanlayıcının 4 m'si **sınırdır**,
#: hedef değil: sınırda duran araç, kestirim hatası kadar dışarıda kalır.
#: Ölçüm (6 tohum, şamandıra + model + akıntı, kalibre pusula): 4 m'de
#: varış 0/6, 1 m'de 6/6 (karar 415).
ARRIVAL_CAPTURE = 1.0
#: Noktada durmuş sayılmak için en büyük uzaklık (m).
HOLD_RADIUS = 0.4
#: Son yüzeye çıkıştan sonra koşunun sürdüğü süre (s).
SETTLE_SECONDS = 5.0
#: GPS durağının hedefe uzaklığı (m): kalan yolda biriken hata karenin
#: yarı kenarından (2 m) küçük kalmalı.
GNSS_STOP_DISTANCE = 20.0
#: Arama deseninde bakış mesafesi (m). Seyrin 6 m'si 3 m'lik şeritte
#: aracı hatta hiç oturtmuyordu (karar 424).
SEARCH_LOOKAHEAD = 1.0
#: Bir an görülen objenin üstünde onay için en çok beklenen süre (s).
GLIMPSE_SECONDS = 10.0

_SQUARE_LEGS = (Phase.TRANSIT_1, Phase.APPROACH_1, Phase.TRANSIT_2)
_PHASE_SQUARE = {
    Phase.TRANSIT_1: "kare1",
    Phase.SQUARE_1: "kare1",
    Phase.SURFACE_1: "kare1",
    Phase.TRANSIT_2: "kare2",
    Phase.APPROACH_1: "kare1",
    Phase.SQUARE_2: "kare2",
    Phase.SURFACE_2: "kare2",
}


@dataclass
class MissionProfile:
    """Görevin fiziksel ayarları."""

    cruise_depth: float = 5.0
    search_depth: float = 4.0
    cruise_speed: float = 0.6
    search_speed: float = 0.25
    surface_depth: float = 0.15
    #: Arama deseninin halka aralığı (m). Görüş geometrisinden:
    #: 4 m menzilde 30° yarım görüş açısı yaklaşık 2·4·tan(30°) = 4.6 m
    #: yan kapsama verir; 4 m aralık örtüşmeli kapsama demektir.
    lane_spacing: float = 4.0
    #: Verilirse dikey eksen **irtifayla** sürülür (Oto İrtifa), derinlikle
    #: değil. Kamera tabanlı hız yardımı için bu bir tercih değil
    #: zorunluluktur: yardımın kilidi irtifaya bağlıdır ve derinlik
    #: tutmak zemini takip etmez. 20 m dipte 17 m derinlik tutmak,
    #: 1 m'lik bir derinlik hatasının aracı zemine sokması demektir;
    #: ölçüldü (ilk deneme aracı zeminin 2.7 m altında seyretti, model
    #: zemin çarpışmasını içermediği için de sessizce devam etti).
    cruise_altitude: float | None = None
    search_altitude: float | None = None

    def _vertical(self, altitude: float | None, depth: float) -> dict:
        """`Waypoint`in dikey eksen argümanı: irtifa varsa o, yoksa derinlik."""
        return {"altitude": float(altitude)} if altitude is not None else {"depth": float(depth)}

    def cruise_vertical(self) -> dict:
        return self._vertical(self.cruise_altitude, self.cruise_depth)

    def search_vertical(self) -> dict:
        return self._vertical(self.search_altitude, self.search_depth)


def square_search(square, profile: MissionProfile) -> list[Waypoint]:
    """Karenin merkezinden dışa açılan **kare sarmal** arama deseni.

    Araç karede olduğunu sanır ama konumu ~1 m yanlış olabilir: obje en
    çok merkez çevresinde beklenir, o yüzden arama oradan başlar ve süre
    biterse kenar eksik kalır, merkez değil. Biçme deseni (kenardan
    kenara) aynı yolda daha geç buluyordu ve 0,5 m aralıklı şeritler
    arasında 180° dönmek gerekiyordu; sarmalda dönüşler 90°'dir (karar 425).

    `lane_spacing` halkaların en büyük aralığıdır ve kameranın yanal
    taramasından gelir: geniş aralık boşluk bırakır, sık aralık süre yer.
    """
    half = square.size / 2.0 - 0.5
    spacing = float(profile.lane_spacing)
    if spacing <= 0.0:
        raise ValueError("lane_spacing pozitif olmalı")
    # ceil: istenen aralıktan **geniş** halka aralığı kapsama boşluğu bırakır.
    rings = max(1, int(math.ceil(half / spacing)))
    step = half / rings
    # Ayak boyları 1,1,2,2,3,3...; son ayak dış halkayı kapatır.
    lengths = [(k + 2) // 2 for k in range(4 * rings)] + [2 * rings]
    corners = [np.zeros(2)]
    for k, length in enumerate(lengths):
        turn = 0.5 * math.pi * k
        corners.append(corners[-1] + step * length * np.round([math.cos(turn), math.sin(turn)]))
    c, s = math.cos(square.heading), math.sin(square.heading)
    return [
        Waypoint(
            x=float(square.x + c * x - s * y),
            y=float(square.y + s * x + c * y),
            **profile.search_vertical(),
            speed=profile.search_speed,
            # Halka aralığını aşan yakalama yarıçapı köşeyi kestirir.
            capture_radius=min(1.0, 0.5 * step),
            name=f"{square.name}_kose{k}",
        )
        for k, (x, y) in enumerate(corners)
    ]


@dataclass
class MissionGuidance:
    """Görev durum makinesi + yol takibi.

    Args:
        field_geometry: Saha.
        profile: Derinlik/hız ayarları.
        detection: Kameranın tespit modeli; `None` ise kamera yoktur ve
            kareler desen bitince terk edilir (geçerli bir koşu, puan
            kaybıyla). Modeli güdüm çalıştırmaz, `camera()` sensöre verir.
        seed: Obje kurası bu tohumdan türetilir (SIM_SPEC 2.3).
        mission_timeout: Toplam görev süresi (s).
        object_square: Tespit objesinin bulunduğu karenin adı. `None`
            ise tohumdan **kurayla** çekilir (Madde 7.2.1: maçta tek
            obje var, karelerden birinde, kura ile). Bu alan
            simülasyonun **gerçeğidir**, güdümün girdisi değil: araç
            hangi karede olduğunu bilmediği için iki kareyi de aramak
            zorunda ve `step` bu alanı hiç okumaz (karar 229).
        object_offset: Objenin kare merkezine göre yeri (m, kare
            çerçevesi). Şartname "karenin içinde" diyor, ortasında değil;
            kampanya bunu kurayla dağıtır.
        gnss: GPS araçta mı. Doğruysa plan konum duraklarını içerir ve
            duraklar gerçek, yakınsamış fix bekler (`default_plan`).
    """

    field_geometry: FieldGeometry
    profile: MissionProfile = field(default_factory=MissionProfile)
    detection: object | None = None
    seed: int = 0
    mission_timeout: float = 600.0
    plan: dict | None = None
    object_square: str | None = None
    object_offset: tuple[float, float] = (0.0, 0.0)
    gnss: bool = False

    def __post_init__(self) -> None:
        if self.plan is None:
            self.plan = default_plan(gnss_stops=self.gnss)
        self.fsm = MissionFsm(plan=dict(self.plan))
        if self.object_square is None and self.field_geometry.squares:
            names = [sq.name for sq in self.field_geometry.squares]
            # Kura tespit rastgeleliğinden **ayrı** akıştan çekilir:
            # aynı kurayla farklı tespit gürültüsü koşmak mümkün olmalı.
            self.object_square = str(sensor_rng(self.seed, "kura").choice(names))
        elif self.object_square is not None:
            self.field_geometry.square(self.object_square)  # adı doğrula
        self.object_found_t: float | None = None
        self._glimpse: tuple[float, np.ndarray] | None = None
        self._seen_t = -math.inf
        self._seen_xy = np.zeros(2)
        self._gnss_fix = False
        self._surfaced_since = None
        self._homing = False
        self._final_surface_t: float | None = None
        self._followers: dict[Phase, PathFollower] = {}
        self._last_t = 0.0
        self._last_reference = ControlReference(depth=self.profile.cruise_depth, yaw=0.0)
        self._abort_reason: str | None = None
        self._build_paths()

    @property
    def object_position(self) -> np.ndarray:
        """Objenin **gerçek** NED konumu (m). Yalnız kamera ve puanlayıcı okur."""
        square = self.field_geometry.square(str(self.object_square))
        c, s = math.cos(square.heading), math.sin(square.heading)
        dx, dy = self.object_offset
        x, y = square.center + np.array([c * dx - s * dy, s * dx + c * dy])
        return np.array([x, y, self.field_geometry.bottom_depth])

    def camera(self) -> ObjectCamera | None:
        """Bu görevin kamera sensörü; `run_closed_loop`un sensör listesine eklenir."""
        return (
            None if self.detection is None else ObjectCamera(self.detection, self.object_position)
        )

    def observe(self, bus) -> None:
        """Araç durumu olmayan ölçümleri okur: tespit sonucu ve GPS fix'i."""
        if self.object_found_t is None and bus.value("camera.object", [0.0])[0] > 0.5:
            self.object_found_t = float(bus["camera.object"].t_sample)
        if "camera.glimpse" in bus and bus["camera.glimpse"].t_sample > self._seen_t:
            seen = bus["camera.glimpse"]
            self._glimpse = (float(seen.t_sample), np.asarray(seen.value, dtype=float))
        self._gnss_fix = bool(bus.value("gnss.rtk", [0.0], max_age=1.5)[0] > 0.5)

    def _build_paths(self) -> None:
        geometry = self.field_geometry
        profile = self.profile
        kare1 = geometry.square("kare1")
        kare2 = geometry.square("kare2")
        los, search = LosConfig(), LosConfig(lookahead=SEARCH_LOOKAHEAD)
        self._followers = {
            Phase.TRANSIT_1: PathFollower(
                [
                    Waypoint(
                        x=float(kare1.center[0]),
                        y=float(kare1.center[1]),
                        **profile.cruise_vertical(),
                        speed=profile.cruise_speed,
                        capture_radius=kare1.size / 2.0,
                        name="kare1_giris",
                    )
                ],
                config=los,
                start=geometry.start,
            ),
            # Arama deseni **döngüsel**: desen fazın zaman aşımından
            # kısa sürüyor ve döngüsüz takipçi aracı kareden çıkarıyor
            # (karar 233).
            Phase.SQUARE_1: PathFollower(square_search(kare1, profile), config=search, loop=True),
            Phase.TRANSIT_2: PathFollower(
                [
                    Waypoint(
                        x=float(kare2.center[0]),
                        y=float(kare2.center[1]),
                        **profile.cruise_vertical(),
                        speed=profile.cruise_speed,
                        capture_radius=kare2.size / 2.0,
                        name="kare2_giris",
                    )
                ],
                config=los,
            ),
            Phase.SQUARE_2: PathFollower(square_search(kare2, profile), config=search, loop=True),
            Phase.RETURN: PathFollower(
                [
                    Waypoint(
                        x=float(geometry.arrival[0]),
                        y=float(geometry.arrival[1]),
                        **profile.cruise_vertical(),
                        speed=profile.cruise_speed,
                        capture_radius=ARRIVAL_CAPTURE,
                        name="varis",
                    )
                ],
                config=los,
            ),
        }
        # GPS durakları: ayak hedeften önce biter, asıl ayak yaklaşma olur.
        for leg, approach, start in (
            (Phase.TRANSIT_1, Phase.APPROACH_1, geometry.start),
            (Phase.RETURN, Phase.APPROACH_3, kare2.center),
        ):
            if approach not in self.plan:
                continue
            target = self._followers[leg].waypoints[0]
            self._followers[approach] = self._followers[leg]
            back = np.asarray(start, dtype=float) - target.xy
            back *= min(GNSS_STOP_DISTANCE / max(float(np.linalg.norm(back)), 1e-9), 1.0)
            x, y = target.xy + back
            stop = replace(target, x=float(x), y=float(y), name=f"{target.name}_konum")
            self._followers[leg] = PathFollower([stop], config=los)

    def reset(self) -> None:
        self.fsm.reset()
        self.object_found_t = None
        self._glimpse = None
        self._seen_t = -math.inf
        self._gnss_fix = False
        self._surfaced_since = None
        self._homing = False
        self._final_surface_t = None
        for follower in self._followers.values():
            follower.reset()
        self._last_t = 0.0
        self._abort_reason = None

    def abort(self, reason: str) -> None:
        """Dışarıdan iptal (sağlık denetimi, operatör)."""
        self._abort_reason = str(reason)

    @property
    def finished(self) -> bool:
        """Araç nihai fazda yüzeye çıktı mı.

        Görev burada **biter**. Koşu sürseydi araç GPS ile düzelip
        varışa yüzeyden sürünüyor ve kazanmadığı puanı alıyordu; oysa
        çıkıştan sonra yüzeyden ilerlemek yasak (Madde 7.3.1).
        """
        since = self._final_surface_t
        return since is not None and self._last_t - since >= SETTLE_SECONDS

    # --- bağlam ----------------------------------------------------------

    def _context(self, t: float, estimate: StateEstimate, dt: float) -> MissionContext:
        depth = estimate.z
        surfaced = depth is not None and depth <= SURFACE_DEPTH
        if not surfaced:
            self._surfaced_since = None
        elif self._surfaced_since is None:
            self._surfaced_since = float(t)
        position = (
            None
            if estimate.p_xy is None
            else (
                float(estimate.p_xy[0]),
                float(estimate.p_xy[1]),
            )
        )
        phase = self.fsm.phase
        if self.fsm.done and surfaced and self._final_surface_t is None:
            self._final_surface_t = float(t)
        follower = self._followers.get(phase)
        inside = False
        square_done = False
        at_arrival = False
        if position is not None:
            offset = float(np.linalg.norm(np.array(position) - self._target(phase)))
            if phase in (Phase.SQUARE_1, Phase.SQUARE_2):
                inside = self._square(phase).inside(position, previously_inside=True)
                # Obje bulunduysa ikinci karede arama yapılmaz: tek obje var.
                self._homing = self.object_found_t is not None or follower.finished
                square_done = self._homing and offset <= HOLD_RADIUS
            elif phase in _SQUARE_LEGS:
                inside = self._square(phase).inside(position)
            elif phase in (Phase.RETURN, Phase.APPROACH_3):
                at_arrival = offset <= ARRIVAL_CAPTURE

        reason = self._abort_reason
        if (
            reason is None
            and position is not None
            and not self.field_geometry.within_bounds(position)
        ):
            reason = f"saha sınırı dışında: ({position[0]:.1f}, {position[1]:.1f})"

        return MissionContext(
            t=float(t),
            depth=depth,
            altitude=estimate.altitude,
            position=position,
            surfaced=surfaced,
            gnss_fix=self._gnss_fix,
            surface_time=0.0 if self._surfaced_since is None else float(t) - self._surfaced_since,
            inside_square=bool(inside),
            square_done=bool(square_done),
            leg_finished=bool(follower.finished) if follower is not None else False,
            at_arrival=at_arrival,
            abort_reason=reason,
            mission_timeout=self.mission_timeout,
        )

    def _square(self, phase: Phase):
        """Fazın ait olduğu kare; kareye ait olmayan fazda `None`."""
        name = _PHASE_SQUARE.get(phase)
        return None if name is None else self.field_geometry.square(name)

    def _target(self, phase: Phase) -> np.ndarray:
        """Fazın yatay hedefi: karenin merkezi ya da varış noktası."""
        square = self._square(phase)
        return np.asarray(self.field_geometry.arrival if square is None else square.center)[:2]

    # --- güdüm -----------------------------------------------------------

    def step(self, t: float, estimate: StateEstimate) -> ControlReference:
        dt = max(float(t) - self._last_t, 0.0)
        self._last_t = float(t)
        self._place_glimpse(estimate)

        context = self._context(t, estimate, dt)
        phase = self.fsm.step(context)

        reference = self._reference_for(phase, estimate, dt)
        self._last_reference = reference
        return reference

    def _reference_for(self, phase: Phase, estimate: StateEstimate, dt: float) -> ControlReference:
        profile = self.profile
        hold_yaw = self._last_reference.yaw or 0.0

        if phase in (Phase.SURFACE_1, Phase.SURFACE_2, Phase.ARRIVAL):
            # Çıkış onlarca saniye sürer ve puan yüzeydeki konuma verilir:
            # araç çıkarken hedefin üstünde tutulur, akıntıya bırakılmaz.
            # Konum beklenen çıkışta anten sudan tam çıkmalı: hedef sıfır.
            waits = self.gnss and phase is Phase.SURFACE_1
            depth = 0.0 if waits else profile.surface_depth
            return self._go_to(self._target(phase), estimate, depth=depth)

        if phase in (Phase.PREP, Phase.ABORT):
            # İptalde de yüzeye çıkmak doğru davranıştır (araç bulunabilir
            # olmalı); konum güvenilir olmayabileceği için ilerleme yok.
            return ControlReference(depth=profile.surface_depth, yaw=hold_yaw, surge=0.0)

        if phase in (Phase.FIX_1, Phase.FIX_3):
            # Anten sudan tam çıksın diye araç yüzeyin kendisine sürülür.
            return ControlReference(depth=0.0, yaw=hold_yaw, surge=0.0)

        searching = phase in (Phase.SQUARE_1, Phase.SQUARE_2)
        glimpsed = self.object_found_t is None and self._last_t - self._seen_t <= GLIMPSE_SECONDS
        if searching and glimpsed:
            # Desen sürerse obje kadrajdan ~1 s'de çıkar ve onay düşer. Süre
            # sınırı, yanlış bir görmenin aramayı kilitlemesini önler.
            return self._go_to(self._seen_xy, estimate, **profile.search_vertical())

        if searching and self._homing:
            return self._go_to(self._target(phase), estimate, **profile.search_vertical())

        follower = self._followers.get(phase)
        if follower is None:
            return ControlReference(**profile.cruise_vertical(), yaw=hold_yaw, surge=0.0)
        reference = follower.step(estimate, dt)
        if searching and estimate.yaw is not None:
            # Dönüş şerit aralığına sığsın: hedefe dönülmeden ilerlenmez.
            turned = max(0.0, math.cos(reference.yaw - float(estimate.yaw)))
            reference = replace(reference, surge=reference.surge * turned)
        return reference

    def _place_glimpse(self, estimate: StateEstimate) -> None:
        """Kameranın gövdeye göre verdiği yeri, görüldüğü anda haritaya koyar."""
        if self._glimpse is None or estimate.p_xy is None or estimate.yaw is None:
            return
        self._seen_t, (ahead, right) = self._glimpse
        c, s = math.cos(estimate.yaw), math.sin(estimate.yaw)
        self._seen_xy = np.asarray(estimate.p_xy, dtype=float)[:2] + np.array(
            [c * ahead - s * right, s * ahead + c * right]
        )
        self._glimpse = None

    def _go_to(self, point, estimate: StateEstimate, **vertical) -> ControlReference:
        """Noktaya git ve üstünde kal.

        Hız uzaklıkla azalır ve hedefe dönülmeden ilerlenmez, yani araç
        noktayı geçip geri dönmez. Durma çemberinin içinde burun sabit
        kalır: yakın mesafede kerteriz kestirim gürültüsüyle savrulur.
        """
        yaw, surge = self._last_reference.yaw or 0.0, 0.0
        if estimate.p_xy is not None and estimate.yaw is not None:
            distance, bearing = relative_geometry(estimate.p_xy, estimate.yaw, point)
            if distance > 0.5 * HOLD_RADIUS:
                yaw = wrap_pi(float(estimate.yaw) + bearing)
                surge = min(self.profile.search_speed, 0.5 * distance) * max(0.0, math.cos(bearing))
        return ControlReference(**vertical, yaw=yaw, surge=surge)

    # --- kayıt -----------------------------------------------------------

    def channels(self) -> dict[str, np.ndarray]:
        """Görev durumunu kayda geçirir.

        Faz bir sayı olarak yazılır (`Phase` sırası); CSV'de okunabilir
        olması için `mission.phase_name` olayları `history`'den ayrıca
        dökülür.
        """
        phases = list(self.plan)
        follower = self._followers.get(self.fsm.phase)
        cross = np.nan if follower is None or follower.last is None else follower.last.e
        return {
            "mission.phase": np.array([float(phases.index(self.fsm.phase))]),
            "mission.t_in_phase": np.array([self.fsm.time_in_phase(self._last_t)]),
            "mission.cross_track": np.array([cross]),
            "mission.wp_index": np.array([np.nan if follower is None else float(follower.index)]),
            "mission.sideslip": np.array([np.nan if follower is None else follower.last_sideslip]),
            "mission.detect_confirmed": np.array([float(self.object_found_t is not None)]),
        }

    def phase_index(self, phase: Phase) -> int:
        return list(self.plan).index(phase)

    def summary(self) -> str:
        """İnsan okunur görev özeti; raporda kullanılır."""
        lines = [
            f"görev: {self.field_geometry.name}  son faz: {self.fsm.phase}"
            f"  obje: {self.object_square} (kura)"
        ]
        lines += [f"  {record}" for record in self.fsm.history]
        found = self.object_found_t
        lines.append("  obje bulunamadı" if found is None else f"  obje bulundu: t={found:.1f} s")
        return "\n".join(lines)
