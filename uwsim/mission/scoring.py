"""Puanlama: görev puanı (GP), maç puanı (SP), bonuslar.

Puan **koşudan ölçülür**, görev durum makinesinin iddiasından değil.
Bu ayrım önemli: durum makinesi "Kare 1 tamamlandı" diyebilir ama
yüzeye kare **dışında** çıkmış olabilir. Puanlayıcı yörüngeye bakar.

**Puan dağılımı bir çıkarımdır, alıntı değil.** Şartname toplamı
20+20+15+15+30 = 100 olarak veriyor; hangi kalemin hangi puanı aldığı
HANDOVER §1'deki görev tarifinden çıkarılmıştır ve `source` alanında
`TBD — şartname` ile işaretlidir. Şartname kalemleri açıkladığında
yalnızca bu dosyadaki tablo değişir.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

#: Görev süresi (s) -- şartname: 10 dakika.
MISSION_SECONDS = 600.0
#: Yüzeyde sayılmak için en çok bu derinlik (m).
SURFACE_DEPTH = 0.35
#: Varışta sayılmak için yatay yarıçap (m).
ARRIVAL_RADIUS = 3.0


@dataclass(frozen=True)
class ScoreItem:
    """Tek puan kalemi."""

    key: str
    points: float
    description: str
    source: str = "TBD — şartname"


#: Puan kalemleri. Toplam 100 görev puanı (GP).
SCORE_ITEMS: tuple[ScoreItem, ...] = (
    ScoreItem("kare1_yuzey", 20.0, "Kare 1 içinde yüzeye çıkış"),
    ScoreItem("kare2_yuzey", 20.0, "Kare 2 içinde yüzeye çıkış"),
    ScoreItem("kare1_tespit", 15.0, "Kare 1'de nesne tespiti"),
    ScoreItem("kare2_tespit", 15.0, "Kare 2'de nesne tespiti"),
    ScoreItem("varis", 30.0, "varış noktasına dönüş ve yüzeye çıkış"),
)

#: Bonuslar. Şartname maç başına en çok 220 puan diyor; 100 GP'nin
#: üstündeki 120 puanın dağılımı açıklanmadı.
BONUS_ITEMS: tuple[ScoreItem, ...] = (
    ScoreItem("otonom", 60.0, "tam otonom koşu (operatör girdisi yok)"),
    ScoreItem("sure", 60.0, "süre bonusu (dağılımı açıklanmadı)"),
)

TOTAL_GP = sum(item.points for item in SCORE_ITEMS)
TOTAL_BONUS = sum(item.points for item in BONUS_ITEMS)


def match_points(gp: float, remaining_seconds: float, bonus: float = 0.0) -> float:
    """`SP = GP × (kalan saniye / 600) + bonus`.

    Kalan süre negatifse sıfıra kırpılır: süreyi aşan bir koşu süre
    çarpanından puan kazanamaz. Kırpmamak negatif puan üretirdi ve bu
    şartnamede yok.
    """
    fraction = max(0.0, float(remaining_seconds)) / MISSION_SECONDS
    return float(gp) * fraction + float(bonus)


@dataclass
class ScoreCard:
    """Bir koşunun puan dökümü.

    Dökümün kendisi sonucun yarısı: "42 puan" bilgisi hangi kalemin
    kaçırıldığını söylemez, kampanya da hangi parametrenin hangi kalemi
    düşürdüğünü gösteremez.
    """

    earned: dict[str, bool] = field(default_factory=dict)
    t_finish: float | None = None
    duration: float = MISSION_SECONDS
    aborted: bool = False
    abort_reason: str | None = None
    detail: dict[str, float] = field(default_factory=dict)

    @property
    def gp(self) -> float:
        return float(sum(item.points for item in SCORE_ITEMS if self.earned.get(item.key, False)))

    @property
    def remaining(self) -> float:
        """Kalan süre (s). Görev bitmediyse sıfır."""
        if self.t_finish is None:
            return 0.0
        return max(0.0, self.duration - float(self.t_finish))

    @property
    def sp(self) -> float:
        return match_points(self.gp, self.remaining)

    @property
    def completed(self) -> bool:
        return bool(self.earned.get("varis", False)) and not self.aborted

    def missing(self) -> tuple[str, ...]:
        return tuple(item.key for item in SCORE_ITEMS if not self.earned.get(item.key, False))

    def summary(self) -> str:
        lines = [
            f"GP {self.gp:.0f}/{TOTAL_GP:.0f}   SP {self.sp:.2f}   kalan {self.remaining:.1f} s"
        ]
        for item in SCORE_ITEMS:
            mark = "+" if self.earned.get(item.key, False) else "-"
            lines.append(f"  [{mark}] {item.points:5.1f}  {item.description}")
        if self.aborted:
            lines.append(f"  iptal: {self.abort_reason}")
        return "\n".join(lines)


def score_run(result, guidance, *, duration: float = MISSION_SECONDS) -> ScoreCard:
    """Kapalı döngü sonucundan puan dökümü çıkarır.

    Ölçütler yörüngeden okunur:

    * `kareN_yuzey`: araç o karenin **içindeyken** yüzeye çıktı mı.
      Durum makinesinin "kare tamamlandı" demesi yetmez.
    * `kareN_tespit`: o karenin tespit takipçisi onayladı mı **ve** bu
      kare içindeyken mi oldu.
    * `varis`: varış yarıçapı içinde yüzeye çıkıldı mı.

    Args:
        result: `run_closed_loop` sonucu.
        guidance: `MissionGuidance` (saha ve tespit durumu için).
        duration: Görev süresi (s).
    """
    from uwsim.mission.fsm import Phase

    channel = result.channels["truth.p_n"]
    t = np.asarray(channel.t, dtype=float)
    x = channel.column("x")
    y = channel.column("y")
    z = channel.column("z")
    surfaced = z <= SURFACE_DEPTH

    field_geometry = guidance.field_geometry
    card = ScoreCard(duration=duration)
    card.aborted = guidance.fsm.aborted
    if card.aborted:
        reasons = [r.reason for r in guidance.fsm.history if r.to is Phase.ABORT]
        card.abort_reason = reasons[-1] if reasons else "bilinmiyor"

    for name, key in (("kare1", "kare1_yuzey"), ("kare2", "kare2_yuzey")):
        square = field_geometry.square(name)
        inside = np.array(
            [square.signed_distance((xi, yi)) < 0.0 for xi, yi in zip(x, y, strict=True)]
        )
        hit = bool(np.any(inside & surfaced))
        card.earned[key] = hit
        if hit:
            card.detail[f"{name}_yuzey_t"] = float(t[np.argmax(inside & surfaced)])

    trackers = getattr(guidance, "_trackers", {})
    for name, key in (("kare1", "kare1_tespit"), ("kare2", "kare2_tespit")):
        tracker = trackers.get(name)
        confirmed = bool(tracker is not None and tracker.confirmed)
        card.earned[key] = confirmed
        if confirmed and tracker.confirm_t is not None:
            card.detail[f"{name}_tespit_t"] = float(tracker.confirm_t)

    # Varış puanı **dönüşe** verilir, başlangıçta bulunmaya değil.
    # Sahanın varış noktası ile kalkış noktası aynı (0, 0) olduğu için
    # araç t = 0'da zaten varış yarıçapında ve yüzeyde: ilk yazımda
    # 150 saniyelik bir koşu Kare 2'ye hiç gitmeden varış puanını
    # alıyordu. Ölçüt tamamen yörüngeden okunur: araç varış
    # yarıçapından **çıkmış** olmak zorunda, sonra geri dönmeli.
    # Durum makinesinin fazına bakmıyoruz; "tamamlandı" iddiası
    # puanlamanın girdisi olmamalı.
    arrival = np.asarray(field_geometry.arrival, dtype=float)
    distance = np.hypot(x - arrival[0], y - arrival[1])
    inside_arrival = distance <= ARRIVAL_RADIUS
    left = np.flatnonzero(~inside_arrival)
    card.earned["varis"] = False
    if left.size:
        first_departure = int(left[0])
        returned = inside_arrival & surfaced
        returned[: first_departure + 1] = False
        card.earned["varis"] = bool(np.any(returned))
        card.detail["ayrilis_t"] = float(t[first_departure])
        if card.earned["varis"]:
            index = int(np.argmax(returned))
            card.t_finish = float(t[index])
            card.detail["varis_t"] = card.t_finish

    # Görev bitmediyse kalan süre sıfır; `t_finish` None kalır.
    return card


def score_table() -> list[dict[str, object]]:
    """Puan tablosu, kaynaklarıyla. Rapor bunu basar."""
    rows: list[dict[str, object]] = [
        {
            "key": item.key,
            "points": item.points,
            "description": item.description,
            "source": item.source,
            "kind": "gp",
        }
        for item in SCORE_ITEMS
    ]
    rows += [
        {
            "key": item.key,
            "points": item.points,
            "description": item.description,
            "source": item.source,
            "kind": "bonus",
        }
        for item in BONUS_ITEMS
    ]
    return rows


def unknown_scoring_values() -> tuple[str, ...]:
    """`TBD` ile işaretli puan kalemleri.

    Puan dağılımı HANDOVER §1'deki görev tarifinden **çıkarılmıştır**.
    Toplam (100 GP, 220 maç) şartnameden; kalem dağılımı değil.
    """
    return tuple(item.key for item in (*SCORE_ITEMS, *BONUS_ITEMS) if "TBD" in item.source)
