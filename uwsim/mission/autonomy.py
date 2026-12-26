"""Görev güdümü: durum makinesini yol takibine ve tespite bağlar.

Mimari seçim: bu bir **güdüm** nesnesidir, yeni bir otonomi değil.
`ControlAutonomy`'nin beklediği `step(t, estimate) -> ControlReference`
arayüzünü sunar, böylece kontrol ve dağıtım katmanı görevin varlığını
bilmeden çalışmaya devam eder. `FixedReference` ile `MissionGuidance`
arasındaki fark çağıran için görünmez.

Tespit vekili burada çalışır çünkü **görev kararı** ona bakar. Tespitin
kendisi bir sensör değil (kamera yok), o yüzden sensör katmanında yeri
yok.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from uwsim.autonomy.control import ControlReference, StateEstimate
from uwsim.autonomy.guidance import LosConfig, PathFollower, Waypoint
from uwsim.mission.detection import DetectionModel, DetectionTracker, relative_geometry
from uwsim.mission.field import FieldGeometry
from uwsim.mission.fsm import MissionContext, MissionFsm, Phase, default_plan

# Eşikler puanlayıcıyla **aynı** olmak zorunda: iki yerde tutulurken
# şartnamenin 4 m varış yarıçapı (Madde 7.2.1) yalnızca birinde
# güncellenirse güdüm puanlamadan başka bir yere nişan alır.
from uwsim.mission.scoring import ARRIVAL_RADIUS, SURFACE_DEPTH
from uwsim.sensors.base import sensor_rng

__all__ = ["ARRIVAL_RADIUS", "SURFACE_DEPTH", "MissionGuidance", "MissionProfile", "square_search"]


@dataclass
class MissionProfile:
    """Görevin fiziksel ayarları."""

    cruise_depth: float = 5.0
    search_depth: float = 4.0
    cruise_speed: float = 0.6
    search_speed: float = 0.25
    surface_depth: float = 0.15
    #: Biçme deseninin şerit aralığı (m). Görüş geometrisinden:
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
    """Kare içinde **biçme (lawnmower)** kapsama deseni.

    İlk tasarım merkez çevresinde dönen bir çokgendi ve işe yaramadı:
    yörüngede kerteriz teğetseldir, yani araç merkeze **hiç bakmaz** ve
    hedef 30°'lik görüş açısının dışında kalır. Ölçüm: iki kare fazının
    ikisi de 120 s zaman aşımına düştü, tespit onaylanmadı.

    Biçme deseni iki nedenle doğru olan: (1) şeritler boyunca hedef
    pruvada kalır, (2) nesnenin gerçek konumu şartnamede yok (`TBD`),
    o yüzden **kapsama** aranır, belirli bir noktaya bakmak değil.

    Şerit aralığı görüş geometrisinden gelir: `2·r·tan(yarım görüş)`,
    tipik tespit menzili `r` ile. Fazla geniş aralık kareyi kapsamaz,
    fazla sık aralık süreyi harcar.
    """
    center = square.center
    half = square.size / 2.0 - 0.5
    spacing = max(1.5, profile.lane_spacing)
    # ceil: istenen aralıktan **geniş** şerit aralığı kapsama boşluğu
    # bırakır. round ile 9 m'ye 3 şerit düşüyordu (aralık 4.5 m > 4.0 m).
    n_lanes = max(2, int(math.ceil(2.0 * half / spacing)) + 1)
    # Şerit sayısı **tek** olmak zorunda: ortadaki şerit karenin
    # merkezinden geçer ve o şerit boyunca merkezin kerterizi sıfırdır.
    # Kare 4 m'ye inince (Madde 7.2.1) bu bir incelik olmaktan çıktı:
    # 1.5 m'lik iki şeritte merkez görüş açısının (±30°) **hiç** içine
    # girmiyor -- şerit boyunca kerteriz 45° ile 90° arasında kalıyor --
    # ve Kare 2 fazı 120 s zaman aşımına düşüyordu (ölçüldü). Tespit
    # vekili hedefi kare merkezinde varsaydığı için (obje konumu `TBD`,
    # Madde 7.2.1) desenin merkezden geçmesi gerekiyor.
    if n_lanes % 2 == 0:
        n_lanes += 1
    out: list[Waypoint] = []
    index = 0
    for lane in range(n_lanes):
        y = -half + 2.0 * half * lane / (n_lanes - 1)
        ends = [-half, +half] if lane % 2 == 0 else [+half, -half]
        for x in ends:
            local = np.array([x, y])
            c, s = math.cos(square.heading), math.sin(square.heading)
            point = center + np.array([c * local[0] - s * local[1], s * local[0] + c * local[1]])
            out.append(
                Waypoint(
                    x=float(point[0]),
                    y=float(point[1]),
                    **profile.search_vertical(),
                    speed=profile.search_speed,
                    capture_radius=1.0,
                    name=f"{square.name}_serit{lane}_{index}",
                )
            )
            index += 1
    return out


@dataclass
class MissionGuidance:
    """Görev durum makinesi + yol takibi + tespit vekili.

    Args:
        field_geometry: Saha.
        profile: Derinlik/hız ayarları.
        detection: Tespit vekili modeli; `None` ise tespit hiç olmaz ve
            kare fazları zaman aşımıyla biter (bu da geçerli bir koşudur,
            puan kaybıyla).
        seed: Tespit rastgeleliği bu tohumdan türetilir (SIM_SPEC 2.3).
        mission_timeout: Toplam görev süresi (s).
        object_square: Tespit objesinin bulunduğu karenin adı. `None`
            ise tohumdan **kurayla** çekilir (Madde 7.2.1: maçta tek
            obje var, karelerden birinde, kura ile). Bu alan
            simülasyonun **gerçeğidir**, güdümün girdisi değil: araç
            hangi karede olduğunu bilmediği için iki kareyi de aramak
            zorunda ve `step` bu alanı hiç okumaz (karar 229).
    """

    field_geometry: FieldGeometry
    profile: MissionProfile = field(default_factory=MissionProfile)
    detection: DetectionModel | None = None
    seed: int = 0
    mission_timeout: float = 600.0
    plan: dict = field(default_factory=default_plan)
    object_square: str | None = None

    def __post_init__(self) -> None:
        self.fsm = MissionFsm(plan=dict(self.plan))
        self._rng = sensor_rng(self.seed, "detection")
        if self.object_square is None and self.field_geometry.squares:
            names = [sq.name for sq in self.field_geometry.squares]
            # Kura tespit rastgeleliğinden **ayrı** akıştan çekilir:
            # aynı kurayla farklı tespit gürültüsü koşmak mümkün olmalı.
            self.object_square = str(sensor_rng(self.seed, "kura").choice(names))
        elif self.object_square is not None:
            self.field_geometry.square(self.object_square)  # adı doğrula
        # **Kare başına ayrı takipçi.** Tek takipçi paylaşıldığında
        # `confirmed` kalıcı olduğu için Kare 2 fazı girildiği anda
        # (ölçüm: 0.02 s sonra) tamamlanmış sayılıyordu -- Kare 1'in
        # tespiti Kare 2'nin puanını veriyordu. İki kare bağımsız
        # hedeflerdir ve bağımsız izlenmek zorundadır.
        self._trackers = (
            {name: DetectionTracker(self.detection) for name in ("kare1", "kare2")}
            if self.detection is not None
            else {}
        )
        self._followers: dict[Phase, PathFollower] = {}
        self._last_t = 0.0
        self._last_reference = ControlReference(depth=self.profile.cruise_depth, yaw=0.0)
        self._abort_reason: str | None = None
        self._build_paths()

    def _build_paths(self) -> None:
        geometry = self.field_geometry
        profile = self.profile
        kare1 = geometry.square("kare1")
        kare2 = geometry.square("kare2")
        los = LosConfig()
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
            Phase.SQUARE_1: PathFollower(square_search(kare1, profile), config=los, loop=True),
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
            Phase.SQUARE_2: PathFollower(square_search(kare2, profile), config=los, loop=True),
            Phase.RETURN: PathFollower(
                [
                    Waypoint(
                        x=float(geometry.arrival[0]),
                        y=float(geometry.arrival[1]),
                        **profile.cruise_vertical(),
                        speed=profile.cruise_speed,
                        capture_radius=ARRIVAL_RADIUS,
                        name="varis",
                    )
                ],
                config=los,
            ),
        }

    def reset(self) -> None:
        self.fsm.reset()
        self._rng = sensor_rng(self.seed, "detection")
        for tracker in self._trackers.values():
            tracker.reset()
        for follower in self._followers.values():
            follower.reset()
        self._last_t = 0.0
        self._abort_reason = None

    def abort(self, reason: str) -> None:
        """Dışarıdan iptal (sağlık denetimi, operatör)."""
        self._abort_reason = str(reason)

    # --- bağlam ----------------------------------------------------------

    def _context(self, t: float, estimate: StateEstimate, dt: float) -> MissionContext:
        depth = estimate.z
        surfaced = depth is not None and depth <= SURFACE_DEPTH
        position = (
            None
            if estimate.p_xy is None
            else (
                float(estimate.p_xy[0]),
                float(estimate.p_xy[1]),
            )
        )
        inside = False
        confirmed = False
        square_name = {Phase.SQUARE_1: "kare1", Phase.SQUARE_2: "kare2"}.get(self.fsm.phase)
        if square_name is not None and position is not None:
            square = self.field_geometry.square(square_name)
            inside = square.inside(position, previously_inside=True)
            confirmed = self._run_detection(t, dt, estimate, square)
        elif self.fsm.phase in (Phase.TRANSIT_1, Phase.TRANSIT_2) and position is not None:
            target = "kare1" if self.fsm.phase is Phase.TRANSIT_1 else "kare2"
            inside = self.field_geometry.square(target).inside(position)

        follower = self._followers.get(self.fsm.phase)
        at_arrival = False
        if self.fsm.phase is Phase.RETURN and position is not None:
            at_arrival = (
                float(np.linalg.norm(np.array(position) - self.field_geometry.arrival))
                <= ARRIVAL_RADIUS
            )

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
            # Yüzeydeyken GPS fix varsayılır: GNSS kanalı kestirimciye
            # bağlıysa gerçek fix oradan gelir; bağlı değilse yüzeyde
            # olmak yeterli sayılır ve bu sınır belgelenir.
            gnss_fix=bool(surfaced),
            inside_square=bool(inside),
            detection_confirmed=bool(confirmed),
            leg_finished=bool(follower.finished) if follower is not None else False,
            at_arrival=at_arrival,
            abort_reason=reason,
            mission_timeout=self.mission_timeout,
        )

    def _run_detection(self, t, dt, estimate: StateEstimate, square) -> bool:
        """Tespit vekilini bir adım ilerletir.

        Hedef karenin merkezinde varsayılır: gerçek nesne konumu
        şartnamede yok (`TBD`) ve merkez en az bilgi içeren seçimdir.
        Biçme deseni merkezi pruvada geçtiği için bu konum tespit
        edilebilir; desenin kapsaması merkeze özel değil.
        """
        tracker = self._trackers.get(square.name)
        if tracker is None or estimate.p_xy is None or estimate.yaw is None:
            return False
        distance, bearing = relative_geometry(estimate.p_xy, estimate.yaw, square.center)
        return tracker.step(t, dt, distance, bearing, self._rng)

    # --- güdüm -----------------------------------------------------------

    def step(self, t: float, estimate: StateEstimate) -> ControlReference:
        dt = max(float(t) - self._last_t, 0.0)
        self._last_t = float(t)

        context = self._context(t, estimate, dt)
        phase = self.fsm.step(context)

        reference = self._reference_for(phase, estimate, dt)
        self._last_reference = reference
        return reference

    def _reference_for(self, phase: Phase, estimate: StateEstimate, dt: float) -> ControlReference:
        profile = self.profile
        hold_yaw = self._last_reference.yaw or 0.0

        if phase in (Phase.PREP, Phase.SURFACE_1, Phase.SURFACE_2, Phase.ARRIVAL, Phase.ABORT):
            # Yüzeye çık / yüzeyde kal: ilerleme yok, kerteriz korunur.
            # İptalde de yüzeye çıkmak doğru davranıştır (araç bulunabilir
            # olmalı), o yüzden aynı referans.
            return ControlReference(depth=profile.surface_depth, yaw=hold_yaw, surge=0.0)

        if phase in (Phase.DIVE_1, Phase.DIVE_2):
            return ControlReference(depth=profile.cruise_depth, yaw=hold_yaw, surge=0.0)

        follower = self._followers.get(phase)
        if follower is None:
            return ControlReference(depth=profile.cruise_depth, yaw=hold_yaw, surge=0.0)
        return follower.step(estimate, dt)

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
        tracker = self._trackers.get(
            {Phase.SQUARE_1: "kare1", Phase.SQUARE_2: "kare2"}.get(self.fsm.phase, "")
        )
        return {
            "mission.phase": np.array([float(phases.index(self.fsm.phase))]),
            "mission.t_in_phase": np.array([self.fsm.time_in_phase(self._last_t)]),
            "mission.cross_track": np.array([cross]),
            "mission.wp_index": np.array([np.nan if follower is None else float(follower.index)]),
            "mission.sideslip": np.array([np.nan if follower is None else follower.last_sideslip]),
            "mission.detect_rate": np.array([0.0 if tracker is None else tracker.last_rate]),
            "mission.detect_confirmed": np.array(
                [0.0 if tracker is None else float(tracker.confirmed)]
            ),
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
        for name, tracker in self._trackers.items():
            lines.append(
                f"  {name}: onaylandı={tracker.confirmed} "
                f"ilk={tracker.first_detection_t} onay={tracker.confirm_t}"
            )
        return "\n".join(lines)
