"""Görev durum makinesi: fazlar, geçişler, zaman aşımı, iptal.

Tasarımın tek ödün verilmez kuralı: **kilitlenme imkânsız olmalı ve bu
yapısal olarak kanıtlanabilmeli**. Bunu üç şey sağlıyor:

1. Her fazın **zaman aşımı** var (sonsuz olanlar hariç: yalnızca
   nihai fazlar süresiz olabilir).
2. Zaman aşımının hedefi tanımlı ve her zaman nihai bir faza daha
   yakındır.
3. `verify_no_deadlock()` geçiş grafiğini gezer ve her fazdan nihai bir
   faza ulaşılabildiğini **kanıtlar**. Test bu kanıtı çağırır (T34),
   ayrıca her fazda zaman aşımını gerçekten zorlar.

Testin yapısal kanıtla yetinmemesi önemli: grafik doğru olabilir ama
kodun geçişi yapmaması mümkündür.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field, replace
from enum import Enum


class Phase(str, Enum):
    """Görev fazları (şartnamenin görev akışı)."""

    PREP = "hazirlik"
    DIVE_1 = "dalis_1"
    TRANSIT_1 = "seyir_1"
    FIX_1 = "konum_1"
    APPROACH_1 = "yaklasma_1"
    SQUARE_1 = "kare_1"
    SURFACE_1 = "yuzey_1"
    DIVE_2 = "dalis_2"
    TRANSIT_2 = "seyir_2"
    SQUARE_2 = "kare_2"
    SURFACE_2 = "yuzey_2"
    RETURN = "donus"
    FIX_3 = "konum_3"
    APPROACH_3 = "yaklasma_3"
    ARRIVAL = "varis_yuzeyi"
    ABORT = "iptal"

    def __str__(self) -> str:  # pragma: no cover - sadece kayıt/rapor için
        return self.value


#: Nihai fazlar: buradan çıkış yok ve olmaması gerekiyor.
TERMINAL = frozenset({Phase.ARRIVAL, Phase.ABORT})


@dataclass(frozen=True)
class PhaseSpec:
    """Bir fazın sözleşmesi.

    Args:
        timeout: Faz süresi sınırı (s). `None` yalnızca nihai fazlarda.
        on_timeout: Zaman aşımında gidilecek faz.
        nominal: Başarıyla tamamlanınca gidilecek faz.
        guard: `(context) -> bool`; faz tamamlandı mı. `None` ise faz
            yalnızca zaman aşımıyla biter (ör. sabit süreli bekleme).
        min_duration: En az bu kadar kalınır; `guard` daha erken doğru
            olsa bile. Yüzeyde GPS fix beklemek gibi fiziksel asgariler
            için.
    """

    timeout: float | None
    on_timeout: Phase
    nominal: Phase
    guard: Callable[[object], bool] | None = None
    min_duration: float = 0.0
    description: str = ""


@dataclass
class MissionContext:
    """Durum makinesinin karar verirken okuduğu her şey.

    Durum makinesi **gerçek durumu görmez** (T16): buraya yazılanlar
    kestirimden ve veri yolundan gelir.
    """

    t: float = 0.0
    depth: float | None = None
    altitude: float | None = None
    position: tuple[float, float] | None = None
    surfaced: bool = False
    #: Yakınsamış (RTK) GPS konumu. Yalnızca konum duraklarında beklenir.
    gnss_fix: bool = False
    #: Kesintisiz yüzeyde geçen süre (s).
    surface_time: float = 0.0
    inside_square: bool = False
    #: Karedeki iş bitti: obje bulundu ya da desen tamamlandı **ve** araç
    #: karenin ortasında (yüzeye kenardan çıkmak kareyi kaçırır).
    square_done: bool = False
    leg_finished: bool = False
    at_arrival: bool = False
    #: İptal nedenleri; biri doluysa durum makinesi iptale gider.
    abort_reason: str | None = None
    #: Toplam görev süresi sınırı (s). Şartname: 10 dakika.
    mission_timeout: float = 600.0


@dataclass
class TransitionRecord:
    """Tek bir geçişin kaydı."""

    t: float
    frm: Phase
    to: Phase
    reason: str

    def __str__(self) -> str:
        return f"t={self.t:7.2f}  {self.frm} -> {self.to}  ({self.reason})"


def default_plan(
    *,
    dive_timeout: float = 60.0,
    transit_timeout: float = 180.0,
    square_timeout: float = 120.0,
    surface_timeout: float = 60.0,
    return_timeout: float = 240.0,
    prep_timeout: float = 20.0,
    fix_wait: float = 17.0,
    gnss_stops: bool = False,
) -> dict[Phase, PhaseSpec]:
    """Şartnamenin görev akışı.

    Zaman aşımı hedefleri **ileriye** gider: bir fazın zaman aşımı o fazı
    atlar, geri dönmez. Geriye dönen bir zaman aşımı kilitlenmenin en
    kolay yoludur (dalış -> seyir -> dalış -> ...).

    Kare fazlarının zaman aşımı puan kaybıdır ama görevi bitirmez: araç
    yüzeye çıkıp sıradaki hedefe gider. Görevi erken bitirmek, kalan
    süreyle çarpılan `SP` puanını da sıfırlar.

    `gnss_stops` **yalnızca araca takılı GPS** içindir (Madde 7.3.1: en
    çok 5 çıkış, toplam 60 s). Kare 1'den ve varıştan önce birer konum
    durağı ekler ve Kare 1'deki zorunlu çıkışta da konum bekler: toplam
    beş çıkış, üç bekleme. `fix_wait` **yüzeye varınca** sayılır; faz başından sayılsa
    çıkış süresi beklemeyi yer ve konum hiç alınamaz (karar 417).
    Şamandıralı seçenekte bu duraklar yasaktır.
    """
    plan = {
        Phase.PREP: PhaseSpec(
            timeout=prep_timeout,
            on_timeout=Phase.DIVE_1,
            nominal=Phase.DIVE_1,
            guard=lambda c: bool(c.surfaced),
            description="kalkış noktası bilinir, yüzeyden başlanır",
        ),
        Phase.DIVE_1: PhaseSpec(
            timeout=dive_timeout,
            on_timeout=Phase.TRANSIT_1,
            nominal=Phase.TRANSIT_1,
            guard=lambda c: c.depth is not None and c.depth > 1.0,
            description="seyir derinliğine in",
        ),
        Phase.TRANSIT_1: PhaseSpec(
            timeout=transit_timeout,
            on_timeout=Phase.SQUARE_1,
            nominal=Phase.SQUARE_1,
            guard=lambda c: bool(c.inside_square or c.leg_finished),
            description="Kare 1'e seyret",
        ),
        Phase.SQUARE_1: PhaseSpec(
            timeout=square_timeout,
            on_timeout=Phase.SURFACE_1,
            nominal=Phase.SURFACE_1,
            guard=lambda c: bool(c.square_done),
            description="Kare 1 içinde arama",
        ),
        Phase.SURFACE_1: PhaseSpec(
            timeout=surface_timeout,
            on_timeout=Phase.DIVE_2,
            nominal=Phase.DIVE_2,
            guard=lambda c: bool(c.surfaced),
            description="Kare 1 içinde yüzeye çık",
        ),
        Phase.DIVE_2: PhaseSpec(
            timeout=dive_timeout,
            on_timeout=Phase.TRANSIT_2,
            nominal=Phase.TRANSIT_2,
            guard=lambda c: c.depth is not None and c.depth > 1.0,
            description="yeniden dal",
        ),
        Phase.TRANSIT_2: PhaseSpec(
            timeout=transit_timeout,
            on_timeout=Phase.SQUARE_2,
            nominal=Phase.SQUARE_2,
            guard=lambda c: bool(c.inside_square or c.leg_finished),
            description="Kare 2'ye seyret",
        ),
        Phase.SQUARE_2: PhaseSpec(
            timeout=square_timeout,
            on_timeout=Phase.SURFACE_2,
            nominal=Phase.SURFACE_2,
            guard=lambda c: bool(c.square_done),
            description="Kare 2 içinde arama",
        ),
        Phase.SURFACE_2: PhaseSpec(
            timeout=surface_timeout,
            on_timeout=Phase.RETURN,
            nominal=Phase.RETURN,
            guard=lambda c: bool(c.surfaced),
            description="Kare 2 içinde yüzeye çık",
        ),
        Phase.RETURN: PhaseSpec(
            timeout=return_timeout,
            on_timeout=Phase.ARRIVAL,
            nominal=Phase.ARRIVAL,
            guard=lambda c: bool(c.at_arrival or c.leg_finished),
            description="varış noktasına dön",
        ),
        Phase.ARRIVAL: PhaseSpec(
            timeout=None,
            on_timeout=Phase.ARRIVAL,
            nominal=Phase.ARRIVAL,
            description="varış yüzeyi -- nihai",
        ),
        Phase.ABORT: PhaseSpec(
            timeout=None,
            on_timeout=Phase.ABORT,
            nominal=Phase.ABORT,
            description="iptal -- nihai",
        ),
    }
    if gnss_stops:
        wait = PhaseSpec(
            timeout=surface_timeout,
            on_timeout=Phase.RETURN,
            nominal=Phase.RETURN,
            guard=lambda c: bool(c.gnss_fix) or c.surface_time >= fix_wait,
            description="yüzeyde GPS konumu al",
        )
        plan[Phase.SURFACE_1] = replace(wait, on_timeout=Phase.DIVE_2, nominal=Phase.DIVE_2)
        plan = _with_gnss_stop(plan, Phase.TRANSIT_1, Phase.FIX_1, Phase.APPROACH_1, wait)
        plan = _with_gnss_stop(plan, Phase.RETURN, Phase.FIX_3, Phase.APPROACH_3, wait)
    return plan


def _with_gnss_stop(
    plan: dict[Phase, PhaseSpec], leg: Phase, stop: Phase, approach: Phase, wait: PhaseSpec
) -> dict[Phase, PhaseSpec]:
    """`leg` fazını böler: hedeften önce yüzeyde konum al, sonra yaklaş.

    Yaklaşma ayrı bir fazdır: durak `leg`e geri dönseydi zaman aşımı
    geriye giderdi ve kilitlenmezlik kanıtı düşerdi.
    """
    out: dict[Phase, PhaseSpec] = {}
    for phase, spec in plan.items():
        if phase is not leg:
            out[phase] = spec
            continue
        out[leg] = replace(
            spec, on_timeout=stop, nominal=stop, guard=lambda c: bool(c.leg_finished)
        )
        out[stop] = replace(wait, on_timeout=approach, nominal=approach)
        out[approach] = spec
    return out


class DeadlockError(AssertionError):
    """Geçiş grafiğinde kilitlenme bulundu."""


def verify_no_deadlock(plan: dict[Phase, PhaseSpec]) -> dict[Phase, int]:
    """Her fazdan nihai bir faza ulaşılabildiğini **kanıtlar**.

    Geriye doğru genişlik-öncelikli arama: nihai fazlardan başlanır,
    her adımda "bir adımda nihai kümesine ulaşan" fazlar eklenir.
    Döndürülen sözlük her fazın nihai faza en çok kaç geçişte
    ulaşabileceğini verir; bir faz sözlükte yoksa kilitlenmedir.

    Ayrıca sözleşme denetimleri: nihai olmayan her fazın zaman aşımı
    olmalı, nihai fazların olmamalı.
    """
    for phase, spec in plan.items():
        if phase in TERMINAL:
            if spec.timeout is not None:
                raise DeadlockError(f"{phase} nihai ama zaman aşımı tanımlı")
            continue
        if spec.timeout is None:
            raise DeadlockError(
                f"{phase} nihai değil ama zaman aşımı yok: guard hiç doğru olmazsa "
                f"faz sonsuza kadar sürer"
            )
        if spec.timeout <= 0.0:
            raise DeadlockError(f"{phase} zaman aşımı pozitif olmalı")
        for target in (spec.on_timeout, spec.nominal):
            if target not in plan:
                raise DeadlockError(f"{phase} tanımsız faza gidiyor: {target}")

    distance = {phase: 0 for phase in plan if phase in TERMINAL}
    if not distance:
        raise DeadlockError("nihai faz yok: görev hiç bitmez")
    frontier = list(distance)
    while frontier:
        nxt = []
        for phase, spec in plan.items():
            if phase in distance or phase in TERMINAL:
                continue
            # Zaman aşımı **her zaman** gerçekleşir, o yüzden kilitlenme
            # analizinde yalnızca o kenar güvenilir. guard'a bakmak
            # "guard bir gün doğru olur" varsayımı demekti.
            if spec.on_timeout in distance:
                distance[phase] = distance[spec.on_timeout] + 1
                nxt.append(phase)
        if not nxt:
            break
        frontier = nxt

    missing = set(plan) - set(distance)
    if missing:
        raise DeadlockError(
            f"bu fazlardan nihai faza ulaşılamıyor: {sorted(str(p) for p in missing)}"
        )
    return distance


@dataclass
class MissionFsm:
    """Görev durum makinesi.

    `step` her kontrol periyodunda bir kez çağrılır ve o anki fazı
    döndürür. Faz değişimleri `history` listesine, nedenleriyle
    yazılır -- hangi fazın neden bittiği sonradan tartışılmaz.
    """

    plan: dict[Phase, PhaseSpec] = field(default_factory=default_plan)
    phase: Phase = Phase.PREP
    entered_at: float = 0.0
    history: list[TransitionRecord] = field(default_factory=list)
    #: Fazlarda geçirilen süre; rapora ve puanlamaya gider.
    elapsed: dict[Phase, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        verify_no_deadlock(self.plan)

    def reset(self, t: float = 0.0) -> None:
        self.phase = Phase.PREP
        self.entered_at = float(t)
        self.history.clear()
        self.elapsed.clear()

    @property
    def done(self) -> bool:
        return self.phase in TERMINAL

    @property
    def aborted(self) -> bool:
        return self.phase is Phase.ABORT

    def time_in_phase(self, t: float) -> float:
        return float(t) - self.entered_at

    def step(self, context: MissionContext) -> Phase:
        """Bir karar adımı; yeni (ya da aynı) fazı döner."""
        t = float(context.t)
        spec = self.plan[self.phase]
        in_phase = t - self.entered_at
        self.elapsed[self.phase] = in_phase

        if self.done:
            return self.phase

        # İptal her fazdan erişilebilir ve her şeyin önünde gelir.
        if context.abort_reason:
            return self._go(t, Phase.ABORT, f"iptal: {context.abort_reason}")

        # Toplam görev süresi: kalan süre bittiyse varışa yönelmek
        # anlamsız, puan sıfır. İptal yolu doğrudur.
        if t >= context.mission_timeout:
            return self._go(
                t, Phase.ABORT, f"görev süresi aşıldı ({context.mission_timeout:.0f} s)"
            )

        if in_phase >= spec.min_duration and spec.guard is not None and spec.guard(context):
            return self._go(t, spec.nominal, "tamamlandı")

        if spec.timeout is not None and in_phase >= spec.timeout:
            return self._go(t, spec.on_timeout, f"zaman aşımı ({spec.timeout:.0f} s)")

        return self.phase

    def _go(self, t: float, target: Phase, reason: str) -> Phase:
        if target is self.phase:
            return self.phase
        self.history.append(TransitionRecord(t=t, frm=self.phase, to=target, reason=reason))
        self.phase = target
        self.entered_at = t
        return target

    def visited(self) -> tuple[Phase, ...]:
        """Girilen fazlar, sırayla."""
        out = [Phase.PREP]
        out += [record.to for record in self.history]
        return tuple(out)
