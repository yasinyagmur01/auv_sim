"""Güdüm: yol takibi, çapraz yol hatası, Dubins yolu, dalış profilleri.

Güdüm katmanının işi **nereye gitmek gerektiğine** karar vermek; nasıl
gidileceği kontrolün (`control.py`), nerede olunduğu kestirimin
(`nav.py`) işi. Bu ayrım korunur: güdüm yalnızca `StateEstimate` okur ve
`ControlReference` üretir, iticiyi ya da sensörü hiç bilmez.

Yöntem Fossen'in bakış-mesafeli (lookahead) LOS yasasıdır. Alternatif
"çevreleme" (enclosure) yasası bakış mesafesinden küçük çapraz yol
hatası gerektirir ve hata büyüdüğünde tanımsız kalır; bakış-mesafeli
biçim her hatada tanımlıdır.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from uwsim.autonomy.control import ControlReference, StateEstimate

#: Bir ayağın bitmiş sayılması için varsayılan yarıçap (m).
DEFAULT_CAPTURE_RADIUS = 2.0
#: Varsayılan bakış mesafesi (m). Büyük değer yumuşak ama yavaş yakınsar.
DEFAULT_LOOKAHEAD = 6.0


def wrap_pi(angle: float) -> float:
    """Açıyı `(−π, π]` aralığına indirger."""
    wrapped = math.remainder(float(angle), 2.0 * math.pi)
    return math.pi if wrapped == -math.pi else wrapped


@dataclass(frozen=True)
class Waypoint:
    """Hedef nokta. Dikey eksen derinlik **ya da** irtifa ile verilir.

    İkisini birlikte vermek çelişki üretir (zemin eğimliyse aynı anda
    sağlanamaz), o yüzden kurucu reddeder.
    """

    x: float
    y: float
    depth: float | None = None
    altitude: float | None = None
    speed: float = 0.6
    capture_radius: float = DEFAULT_CAPTURE_RADIUS
    name: str = ""

    def __post_init__(self) -> None:
        if (self.depth is None) == (self.altitude is None):
            raise ValueError(
                f"waypoint {self.name or '(isimsiz)'}: derinlik ya da irtifa, "
                f"tam olarak biri verilmeli (verilen: depth={self.depth}, "
                f"altitude={self.altitude})"
            )
        if self.capture_radius <= 0.0:
            raise ValueError("capture_radius pozitif olmalı")

    @property
    def xy(self) -> np.ndarray:
        return np.array([self.x, self.y], dtype=float)


@dataclass
class CrossTrack:
    """Bir doğru parçasına göre geometri: `(s, e, açı)`.

    `s` yol boyunca ilerleme (m), `e` çapraz yol hatası (m, sağa pozitif),
    `course` yolun NED'deki açısı (rad).
    """

    s: float
    e: float
    course: float
    length: float

    @property
    def remaining(self) -> float:
        return self.length - self.s

    @property
    def progress(self) -> float:
        return 0.0 if self.length <= 0.0 else min(1.0, max(0.0, self.s / self.length))


def cross_track(start: np.ndarray, end: np.ndarray, position: np.ndarray) -> CrossTrack:
    """`start`-`end` doğru parçasına göre ilerleme ve çapraz yol hatası.

    Sıfır uzunluklu ayak için açı tanımsızdır; `course=0` döner ve
    `length=0` ile bunu bildirir (sessizce bölmek yerine).
    """
    a = np.asarray(start, dtype=float)[:2]
    b = np.asarray(end, dtype=float)[:2]
    p = np.asarray(position, dtype=float)[:2]
    delta = b - a
    length = float(np.linalg.norm(delta))
    if length <= 1e-12:
        return CrossTrack(s=0.0, e=float(np.linalg.norm(p - a)), course=0.0, length=0.0)
    course = math.atan2(delta[1], delta[0])
    rel = p - a
    # Yol çerçevesine döndür: ileri = s, sağ = e.
    cos_c, sin_c = math.cos(course), math.sin(course)
    s = cos_c * rel[0] + sin_c * rel[1]
    e = -sin_c * rel[0] + cos_c * rel[1]
    return CrossTrack(s=float(s), e=float(e), course=course, length=length)


@dataclass
class LosConfig:
    """Bakış-mesafeli LOS ayarları."""

    lookahead: float = DEFAULT_LOOKAHEAD
    #: Çapraz yol integrali: sabit akıntıda kalıcı hatayı siler. 0 =
    #: kapalı. Açıkken anti-windup gerekir (aşağıda `integral_limit`).
    ki: float = 0.0
    integral_limit: float = 5.0
    #: Sürüklenme açısı telafisi. Kestirimden `β = atan2(v, u)` okunur ve
    #: kerteriz komutundan çıkarılır, böylece **yer üstü yolu** yola
    #: oturur. Kapalıyken akıntıda kalıcı çapraz yol hatası kalır
    #: (integral açıksa yavaşça silinir).
    compensate_sideslip: bool = True
    #: Sürüklenme telafisinin uygulanması için en küçük ileri hız (m/s).
    #: Çok küçük hızda `atan2(v, u)` gürültüye çok duyarlıdır.
    min_speed_for_sideslip: float = 0.15


def los_course(geometry: CrossTrack, config: LosConfig, integral: float = 0.0) -> float:
    """Bakış-mesafeli LOS yer üstü yol açısı komutu.

    `χ_d = π_p + atan(−(e + k_i·∫e) / Δ)`

    `Δ` bakış mesafesi. Küçük `e` için eğim `−1/Δ` olduğu için bu bir
    oransal kontrolcüdür; büyük `e` için `atan` doyar ve komut en çok
    90° sapar -- yani araç yola **dik** gider, geriye dönmez. Oransal
    bir yasa büyük hatada 90°'yi aşıp yoldan uzaklaşabilirdi.
    """
    offset = geometry.e + config.ki * integral
    return wrap_pi(geometry.course + math.atan2(-offset, config.lookahead))


@dataclass
class PathFollower:
    """Waypoint listesini takip eder; `ControlReference` üretir.

    Ayak bitince (yakalama yarıçapı **ya da** ayağı geçmiş olma) sıradaki
    waypoint'e geçer. İkinci ölçüt önemli: akıntıda ya da dar dönüşte
    yarıçapa hiç girilmeden nokta geçilebilir ve araç sonsuza kadar geri
    dönmeye çalışır.
    """

    waypoints: list[Waypoint]
    config: LosConfig = field(default_factory=LosConfig)
    start: np.ndarray | None = None
    #: Son waypoint geçilince başa dönülsün mü. **Arama desenleri için
    #: zorunlu:** döngüsüz bir takipçi bitince `active` son waypoint'te
    #: kalıyor, `_leg_done` her adımda "geçildi" diyor ve araç o ayağın
    #: yönünde **sonsuza kadar** seyretmeye devam ediyor. 4 m'lik karede
    #: ölçüldü: Kare 2 deseni ~60 s'de bitiyor, kalan 60 s'de araç
    #: kareden 21 m uzağa gidiyor, kare içinde yüzeye çıkamıyor ve
    #: tespit için kareye bakamıyor (karar 233).
    #:
    #: shortcut: taşma yalnız döngü açıkken engelleniyor, yani arama
    #: fazlarında; öteki fazlarda taşma hâlâ var ve orada **fazın
    #: muhafızı** maskeliyor. Tek waypoint'li bir yolda döngü zaten
    #: bir şey değiştirmez (aynı noktaya yeniden nişan alınır), o
    #: yüzden varış ve seyir fazları için çözüm bu değil: takipçinin
    #: `finished` durumunda ilerlemeyi kesmesi (surge 0) gerekir.
    #: Muhafız bir fazda kapanmayı garanti etmediği anda yükseltilmeli.
    loop: bool = False
    index: int = 0
    integral: float = 0.0
    finished: bool = False
    #: Son hesaplanan geometri; kayda ve teşhise gider.
    last: CrossTrack | None = None
    last_course: float = 0.0
    last_sideslip: float = 0.0

    def __post_init__(self) -> None:
        if not self.waypoints:
            raise ValueError("en az bir waypoint gerekli")
        self._origin = None if self.start is None else np.asarray(self.start, float)[:2]

    def reset(self) -> None:
        self.index = 0
        self.integral = 0.0
        self.finished = False
        self.last = None

    @property
    def active(self) -> Waypoint:
        return self.waypoints[min(self.index, len(self.waypoints) - 1)]

    def _leg_start(self, position: np.ndarray) -> np.ndarray:
        """Aktif ayağın başlangıcı: önceki waypoint ya da başlangıç noktası."""
        if self.index == 0:
            if self._origin is None:
                self._origin = np.asarray(position, float)[:2].copy()
            return self._origin
        return self.waypoints[self.index - 1].xy

    def step(self, estimate: StateEstimate, dt: float) -> ControlReference:
        """Kestirimden referans üretir.

        Yatay konum bilinmiyorsa (`p_xy is None`, DVL kilidi yok) yol
        takibi **yapılamaz**; o durumda son kerteriz komutu korunur ve
        bu `last` ile raporlanır. Sessizce (0, 0) varsaymak aracı saha
        dışına götürür.
        """
        target = self.active
        if estimate.p_xy is None:
            return self._reference(target, self.last_course)

        position = np.asarray(estimate.p_xy, dtype=float)
        geometry = cross_track(self._leg_start(position), target.xy, position)
        self.last = geometry

        if self.config.ki != 0.0 and dt > 0.0:
            limit = self.config.integral_limit
            self.integral = float(np.clip(self.integral + geometry.e * dt, -limit, limit))

        course = los_course(geometry, self.config, self.integral)
        self.last_course = course

        sideslip = 0.0
        if self.config.compensate_sideslip and estimate.v_b is not None:
            u, v = float(estimate.v_b[0]), float(estimate.v_b[1])
            if abs(u) >= self.config.min_speed_for_sideslip:
                sideslip = math.atan2(v, u)
        self.last_sideslip = sideslip

        if self._leg_done(geometry, target):
            self._advance()

        return self._reference(target, wrap_pi(course - sideslip))

    def _leg_done(self, geometry: CrossTrack, target: Waypoint) -> bool:
        if geometry.length <= 0.0:
            return geometry.e <= target.capture_radius
        within = geometry.remaining <= target.capture_radius
        passed = geometry.s >= geometry.length
        return bool(within or passed)

    def _advance(self) -> None:
        if self.index + 1 >= len(self.waypoints):
            self.finished = True
            if self.loop:
                # Desen baştan koşar. `finished` yine de işaretleniyor:
                # "bir tur tamamlandı" bilgisi raporda duruyor, ama
                # görev durum makinesinin arama fazları zaten `finished`
                # okumuyor (guard tespit onayı).
                self.index = 0
                self.integral = 0.0
            return
        self.index += 1
        self.integral = 0.0

    def _reference(self, target: Waypoint, yaw: float) -> ControlReference:
        return ControlReference(
            depth=target.depth,
            altitude=target.altitude,
            yaw=yaw,
            surge=target.speed,
        )


@dataclass
class VerticalProfile:
    """Dalış/tırmanış profili: yol boyunca ilerlemeye bağlı derinlik.

    Kontrolcünün kendi `depth_rate_limit`'i zaten dikey hızı sınırlıyor;
    bu sınıf **nereye** değil **ne zamana kadar** inileceğini belirler ve
    uzun bir ayakta derinliği kademeli değiştirmek için kullanılır.
    """

    start_depth: float
    end_depth: float
    #: Geçişin tamamlanacağı ilerleme oranı (0–1].
    complete_at: float = 1.0

    def __post_init__(self) -> None:
        if not 0.0 < self.complete_at <= 1.0:
            raise ValueError("complete_at (0, 1] aralığında olmalı")

    def depth(self, progress: float) -> float:
        ratio = min(1.0, max(0.0, float(progress) / self.complete_at))
        return self.start_depth + ratio * (self.end_depth - self.start_depth)


# --- Dubins yolu ---------------------------------------------------------
#
# En kısa, eğrilik sınırlı yol. Bu araç için kısıt neredeyse etkisiz:
# 0.8 m/s'te dönüş hızı sınırı 0.8 rad/s olduğundan en küçük dönüş
# yarıçapı R = u/r = 1.0 m. Yani waypoint'ler 2 m'den uzaktaysa düz
# parçalar Dubins çözümüne zaten yakındır. Yine de uygulandı, çünkü
# daha hızlı bir konfigürasyonda (ya da dönüş sınırı düşürülürse)
# kısıt etkinleşir ve o zaman yolun kendisi değişmek zorundadır.

#: Dubins sözcük türleri; her biri üç parçadır.
DUBINS_WORDS = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")


@dataclass(frozen=True)
class DubinsPath:
    """Üç parçalı Dubins yolu."""

    word: str
    lengths: tuple[float, float, float]
    radius: float
    start: tuple[float, float, float]

    @property
    def length(self) -> float:
        return float(sum(self.lengths)) * self.radius

    def sample(self, n: int = 50) -> np.ndarray:
        """Yolu `n` noktada örnekler; `(n, 3)` dizi `(x, y, heading)`."""
        total = float(sum(self.lengths))
        if total <= 0.0:
            return np.array([self.start], dtype=float)
        out = []
        for t in np.linspace(0.0, total, int(n)):
            out.append(self._at(t))
        return np.array(out, dtype=float)

    def _at(self, t: float) -> tuple[float, float, float]:
        x, y, heading = self.start
        state = np.array([x / self.radius, y / self.radius, heading], dtype=float)
        remaining = float(t)
        for mode, seg in zip(self.word, self.lengths, strict=True):
            step = min(remaining, seg)
            state = _dubins_segment(state, step, mode)
            remaining -= step
            if remaining <= 0.0:
                break
        return (float(state[0] * self.radius), float(state[1] * self.radius), wrap_pi(state[2]))


def _dubins_segment(state: np.ndarray, length: float, mode: str) -> np.ndarray:
    """Birim yarıçapta tek parça ilerletir."""
    x, y, heading = state
    if mode == "S":
        return np.array([x + length * math.cos(heading), y + length * math.sin(heading), heading])
    sign = 1.0 if mode == "L" else -1.0
    new_heading = heading + sign * length
    return np.array(
        [
            x + sign * (math.sin(new_heading) - math.sin(heading)),
            y - sign * (math.cos(new_heading) - math.cos(heading)),
            new_heading,
        ]
    )


def _mod2pi(value: float) -> float:
    """`[0, 2π)` aralığına indirger."""
    return float(value % (2.0 * math.pi))


def _dubins_candidates(d: float, alpha: float, beta: float):
    """Altı sözcüğün her biri için `(t, p, q)` ya da `None`.

    Shkel & Lumelsky'nin kapalı formları, birim yarıçapta. İşaretler
    referansa birebir uyar: ilk yazımda LSL ve RSR'de `t` ve `q`
    işaretleri terstı ve örneklenen yol hedef noktaya varmıyordu
    (ölçüm: hedef x = −22.27 iken yol x = +6.12'de bitiyordu). Hata
    yalnızca uç nokta denetimiyle görünür oldu; "yol düz çizgiden uzun"
    denetimi yanlış formüllerde de geçiyordu.
    """
    sa, ca = math.sin(alpha), math.cos(alpha)
    sb, cb = math.sin(beta), math.cos(beta)
    c_ab = math.cos(alpha - beta)
    out: dict[str, tuple[float, float, float] | None] = {}

    # LSL
    p_sq = 2.0 + d * d - 2.0 * c_ab + 2.0 * d * (sa - sb)
    if p_sq < 0.0:
        out["LSL"] = None
    else:
        tmp = math.atan2(cb - ca, d + sa - sb)
        out["LSL"] = (_mod2pi(tmp - alpha), math.sqrt(p_sq), _mod2pi(beta - tmp))

    # RSR
    p_sq = 2.0 + d * d - 2.0 * c_ab + 2.0 * d * (sb - sa)
    if p_sq < 0.0:
        out["RSR"] = None
    else:
        tmp = math.atan2(ca - cb, d - sa + sb)
        out["RSR"] = (_mod2pi(alpha - tmp), math.sqrt(p_sq), _mod2pi(tmp - beta))

    # LSR
    p_sq = -2.0 + d * d + 2.0 * c_ab + 2.0 * d * (sa + sb)
    if p_sq < 0.0:
        out["LSR"] = None
    else:
        p_len = math.sqrt(p_sq)
        tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p_len)
        out["LSR"] = (_mod2pi(tmp - alpha), p_len, _mod2pi(tmp - _mod2pi(beta)))

    # RSL
    p_sq = d * d - 2.0 + 2.0 * c_ab - 2.0 * d * (sa + sb)
    if p_sq < 0.0:
        out["RSL"] = None
    else:
        p_len = math.sqrt(p_sq)
        tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p_len)
        out["RSL"] = (_mod2pi(alpha - tmp), p_len, _mod2pi(_mod2pi(beta) - tmp))

    # RLR
    tmp = (6.0 - d * d + 2.0 * c_ab + 2.0 * d * (sa - sb)) / 8.0
    if abs(tmp) > 1.0:
        out["RLR"] = None
    else:
        p_len = _mod2pi(2.0 * math.pi - math.acos(tmp))
        t_len = _mod2pi(alpha - math.atan2(ca - cb, d - sa + sb) + _mod2pi(p_len / 2.0))
        out["RLR"] = (t_len, p_len, _mod2pi(alpha - beta - t_len + _mod2pi(p_len)))

    # LRL
    tmp = (6.0 - d * d + 2.0 * c_ab + 2.0 * d * (sb - sa)) / 8.0
    if abs(tmp) > 1.0:
        out["LRL"] = None
    else:
        p_len = _mod2pi(2.0 * math.pi - math.acos(tmp))
        t_len = _mod2pi(-alpha + math.atan2(-ca + cb, d + sa - sb) + p_len / 2.0)
        out["LRL"] = (t_len, p_len, _mod2pi(_mod2pi(beta) - alpha + 2.0 * p_len))

    return out


def dubins_path(
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
    radius: float,
) -> DubinsPath:
    """İki konfigürasyon arasında en kısa Dubins yolu.

    `start` ve `goal` `(x, y, kerteriz)`. `radius` en küçük dönüş
    yarıçapı (m) ve pozitif olmalı.
    """
    if radius <= 0.0:
        raise ValueError("dönüş yarıçapı pozitif olmalı")
    dx = goal[0] - start[0]
    dy = goal[1] - start[1]
    distance = math.hypot(dx, dy) / radius
    theta = math.atan2(dy, dx) % (2 * math.pi)
    alpha = (start[2] - theta) % (2 * math.pi)
    beta = (goal[2] - theta) % (2 * math.pi)

    best_word, best_lengths, best_cost = None, None, math.inf
    for word, lengths in _dubins_candidates(distance, alpha, beta).items():
        if lengths is None:
            continue
        cost = sum(lengths)
        if cost < best_cost:
            best_word, best_lengths, best_cost = word, lengths, cost
    if best_word is None or best_lengths is None:
        raise RuntimeError(
            f"Dubins çözümü bulunamadı: d={distance:.3f}, α={alpha:.3f}, β={beta:.3f}"
        )
    return DubinsPath(word=best_word, lengths=best_lengths, radius=float(radius), start=start)


def minimum_turn_radius(speed: float, yaw_rate_limit: float) -> float:
    """`R = u / r_max`. Dönüş hızı sınırından en küçük yarıçap."""
    if yaw_rate_limit <= 0.0:
        return math.inf
    return float(speed) / float(yaw_rate_limit)


def waypoints_from_dubins(
    path: DubinsPath, spacing: float = 2.0, *, depth: float, speed: float
) -> list[Waypoint]:
    """Dubins yolunu waypoint listesine çevirir.

    Böylece eğrilik sınırlı yol, mevcut `PathFollower` ile takip
    edilebilir; ayrı bir eğri takipçisi gerekmiyor.
    """
    n = max(2, int(math.ceil(path.length / max(spacing, 1e-6))) + 1)
    samples = path.sample(n)
    return [
        Waypoint(x=float(x), y=float(y), depth=depth, speed=speed, name=f"dubins_{i}")
        for i, (x, y, _) in enumerate(samples[1:], start=1)
    ]


def with_vertical(reference: ControlReference, depth: float) -> ControlReference:
    """Referansın dikey eksenini değiştirir, diğer eksenleri korur."""
    return replace(reference, depth=float(depth), altitude=None)
