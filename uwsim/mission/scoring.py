"""Puanlama: görev puanı (GP), maç puanı (SP), bonuslar.

Puan **koşudan ölçülür**, görev durum makinesinin iddiasından değil.
Bu ayrım önemli: durum makinesi "Kare 1 tamamlandı" diyebilir ama
yüzeye kare **dışında** çıkmış olabilir. Puanlayıcı yörüngeye bakar.

**Kalemler artık şartnameden birebir alınmıştır** (Tablo 3, Tablo 4,
Madde 7.3.2; `docs/SARTNAME_BULGULAR.md`). Önceki sürüm dağılımı
HANDOVER §1'den **çıkarıyordu** ve iki kareye ayrı tespit puanı
veriyordu; maçta **tek** obje var, karelerden **birinin** içinde ve
hangisinde olduğu kurayla belirlenip takıma önceden söylenmiyor.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

#: Görev süresi (s) -- şartname: 10 dakika.
MISSION_SECONDS = 600.0
#: Yüzeyde sayılmak için en çok bu derinlik (m).
SURFACE_DEPTH = 0.35
#: Varışta sayılmak için yatay yarıçap (m). Madde 7.2.1 son satır.
ARRIVAL_RADIUS = 4.0
#: Araca takılı GPS seçeneğinde konum düzeltmesi için azami yüzeye çıkış
#: sayısı ve toplam yüzeyde kalma süresi (s). Madde 7.3.1. Aşımın cezası
#: "parkura baştan başlama"dır ve bu **görev mantığı** değişikliğidir;
#: burada yalnızca ölçülüp işaretlenir (karar 230).
MAX_SURFACINGS = 5
MAX_SURFACE_SECONDS = 60.0

#: Puan kalemlerinin kaynağı. Artık tahmin değil.
SPEC_SOURCE = "Şartname Tablo 3/Tablo 4, Madde 7.3.2"


@dataclass(frozen=True)
class ScoreItem:
    """Tek puan kalemi."""

    key: str
    points: float
    description: str
    source: str = SPEC_SOURCE


#: Puan kalemleri (Tablo 3). Toplam 100 görev puanı (GP).
SCORE_ITEMS: tuple[ScoreItem, ...] = (
    ScoreItem("kare1_yuzey", 20.0, "Kare 1 içinde yüzeye çıkış"),
    ScoreItem("kare2_yuzey", 20.0, "Kare 2 içinde yüzeye çıkış"),
    ScoreItem(
        "tespit_gosterim",
        15.0,
        "objenin kamera ile tespiti ve komuta kontrol yazılımında gösterimi",
    ),
    ScoreItem(
        "tespit_dogru_kare",
        15.0,
        "obje konumunun haritada doğru karede işaretlenmesi",
    ),
    ScoreItem("varis", 30.0, "varış noktasına dönüş ve yüzeye çıkış"),
)

#: Bonuslar (Tablo 4), azami 20 puan. **SP hesabına katılmaz**: maç
#: başına 220 = 100 GP + 100 azami SP + 20 BP.
#:
#: Üçü de komuta kontrol **yazılımının** gösterim yeteneğine bağlı,
#: simülasyonun yörüngesinden okunmaz; bu yüzden `score_run` bunları
#: işaretlemez (karar 229). `kusursuz_seyir` yörüngeden ölçülebilir
#: olanıdır ve kapsam dışı bırakıldı: ölçümü yüzeye çıkış bütçesiyle
#: birlikte görev mantığına girmek zorunda.
BONUS_ITEMS: tuple[ScoreItem, ...] = (
    ScoreItem(
        "kusursuz_seyir",
        10.0,
        "Kusursuz Seyir Bonusu: Kare 1, Kare 2 ve varış dışında hiç yüzeye çıkmadan "
        "Tablo 3'ün tamamı (yalnızca araca takılı GPS ile)",
    ),
    ScoreItem(
        "tespit_kaydi",
        5.0,
        "Tespit Kaydı Bonusu: tespit zamanı ve objenin tahmini koordinatı ekranda yazılı",
    ),
    ScoreItem(
        "kare_giris_bildirimi",
        5.0,
        "Kare Giriş Bildirimi Bonusu: her iki kareye girişte ekranda kare adı ve giriş zamanı",
    ),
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
    #: Kalkıştan **sonraki** yüzeye çıkış sayısı (Madde 7.3.1 bütçesi).
    surfacings: int = 0
    #: Kalkıştan sonra yüzeyde geçirilen toplam süre (s).
    surface_seconds: float = 0.0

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
    def all_items_earned(self) -> bool:
        """Tablo 3'ün **tamamı** alındı mı."""
        return not self.missing() and not self.aborted

    @property
    def sp(self) -> float:
        """`SP = GP × (kalan/600)`, **yalnızca tam tamamlamada**.

        Şartname sayfa 34 birebir: "Süre puanını yalnızca Tablo 3'teki
        bütün görevleri bitiren takımlar alır." Önceki sürüm kısmi
        başarıya da SP veriyordu ve bu **bütün** ölçülmüş SP sayılarını
        şişirdi (karar 228).
        """
        if not self.all_items_earned:
            return 0.0
        return match_points(self.gp, self.remaining)

    @property
    def completed(self) -> bool:
        return bool(self.earned.get("varis", False)) and not self.aborted

    @property
    def surface_budget_exceeded(self) -> bool:
        """Madde 7.3.1 bütçesi aşıldı mı (araca takılı GPS seçeneği).

        Aşımın şartnamedeki karşılığı "takım parkura baştan başlar, süre
        işlemeye devam eder"dir. Bu bir **görev mantığı** sonucudur ve
        burada uygulanmaz, yalnızca işaretlenir (karar 230).
        """
        return self.surfacings > MAX_SURFACINGS or self.surface_seconds > MAX_SURFACE_SECONDS

    def missing(self) -> tuple[str, ...]:
        return tuple(item.key for item in SCORE_ITEMS if not self.earned.get(item.key, False))

    def summary(self) -> str:
        lines = [
            f"GP {self.gp:.0f}/{TOTAL_GP:.0f}   SP {self.sp:.2f}   kalan {self.remaining:.1f} s"
        ]
        for item in SCORE_ITEMS:
            mark = "+" if self.earned.get(item.key, False) else "-"
            lines.append(f"  [{mark}] {item.points:5.1f}  {item.description}")
        mark = "!" if self.surface_budget_exceeded else " "
        lines.append(
            f"  [{mark}] yüzeye çıkış {self.surfacings}/{MAX_SURFACINGS}, "
            f"yüzeyde {self.surface_seconds:.1f}/{MAX_SURFACE_SECONDS:.0f} s "
            f"(Madde 7.3.1)"
        )
        if self.aborted:
            lines.append(f"  iptal: {self.abort_reason}")
        return "\n".join(lines)


def surface_budget(t, surfaced) -> tuple[int, float]:
    """Kalkıştan sonraki yüzeye çıkış sayısı ve toplam yüzeyde kalma süresi.

    Kalkıştaki yüzeyde oluş **sayılmaz**: araç yüzeyden dalıyor, bu bir
    "yüzeye çıkış" değil. Sayım ilk dalıştan sonra başlar; çıkış sayısı
    yüzeye geçen kenarların sayısıdır.

    Kare 1, Kare 2 ve varıştaki **zorunlu** çıkışlar da sayılır. Bunların
    Madde 7.3.1'in "en fazla 5 kez / toplam 60 saniye" bütçesine dahil
    olup olmadığı şartnameden çıkmıyor; resmî Soru&Cevap'a soruldu
    (`docs/SARTNAME_BULGULAR.md` §S1). Dahil saymak **karamsar** olandır
    ve ihlali gizlemez.

    Args:
        t: Örnek zamanları (s).
        surfaced: Her örnekte yüzeyde mi (bool dizisi).

    Returns:
        `(çıkış sayısı, yüzeyde geçen toplam süre)`.
    """
    t = np.asarray(t, dtype=float)
    flag = np.asarray(surfaced, dtype=bool)
    dived = np.flatnonzero(~flag)
    if dived.size == 0 or t.size < 2:
        return 0, 0.0
    first = int(dived[0])
    flag = flag[first:]
    t = t[first:]
    if t.size < 2:
        return 0, 0.0
    count = int(np.count_nonzero(flag[1:] & ~flag[:-1]))
    # Trapez: geçiş aralığı yarım sayılır. Kayıt aralığı (`log_interval`)
    # çözünürlüğü belirler; 0.5 s'lik kayıtta süre ±0.25 s/çıkış belirsiz.
    weight = 0.5 * (flag[1:].astype(float) + flag[:-1].astype(float))
    return count, float(np.sum(np.diff(t) * weight))


def _nav_offset(result, t_query: float) -> np.ndarray:
    """`t_query` anında kestirimin yatay konum hatası (m, NED).

    Objenin haritaya işaretlenen koordinatı aracın **kestirilen**
    konumundan türer: kamera objeyi gövdeye göre görür, dünya
    koordinatına çeviren şey filtredir. Filtre sapmışsa işaret de sapar
    ve yanlış karede kalabilir.

    Kestirim kanalı yoksa (`DirectEstimator`) hata **sıfır** kabul
    edilir; bu bir varsayımdır, ölçüm değil.

    shortcut: yalnızca konum hatası; kerteriz hatasının kol kolu
    (≤ yarım kenar × δψ) ihmal ediliyor. Kamera modeli eklendiğinde
    birlikte hesaplanmalı.
    """
    nav = result.channels.get("nav.p_n")
    if nav is None:
        return np.zeros(2)
    truth = result.channels["truth.p_n"]
    nav_t = np.asarray(nav.t, dtype=float)
    nav_v = np.asarray(nav.values, dtype=float)
    truth_t = np.asarray(truth.t, dtype=float)
    truth_v = np.asarray(truth.values, dtype=float)
    return np.array(
        [
            np.interp(t_query, nav_t, nav_v[:, axis])
            - np.interp(t_query, truth_t, truth_v[:, axis])
            for axis in (0, 1)
        ],
        dtype=float,
    )


def score_run(result, guidance, *, duration: float = MISSION_SECONDS) -> ScoreCard:
    """Kapalı döngü sonucundan puan dökümü çıkarır.

    Ölçütler yörüngeden okunur:

    * `kareN_yuzey`: araç o karenin **içinde, su altından** yüzeye
      çıktı mı. Durum makinesinin "kare tamamlandı" demesi yetmez.
    * `tespit_gosterim`: kamera objeyi onayladı mı. Kamera aracın
      **gerçek** duruşundan görür (`ObjectCamera`), yani kestirimi
      sapmış bir araç göremediği objeden puan alamaz.
    * `tespit_dogru_kare`: o anda haritaya işaretlenen koordinat, yani
      objenin gerçek konumu + filtrenin konum hatası, en yakın karenin
      içine çekildikten sonra **gerçek** karede mi.
    * `varis`: varış yarıçapı içinde, su altından yüzeye çıkıldı mı.

    Ayrıca Madde 7.3.1'in yüzeye çıkış bütçesi **ölçülür**
    (`surfacings`, `surface_seconds`) ve aşım `surface_budget_exceeded`
    ile işaretlenir; ceza uygulanmaz (karar 230).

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
    # Puan **çıkışa** verilir, yüzeyde bulunmaya değil: "karelere su
    # yüzeyinden gidilemez" (Madde 7.3.1). Yüzeyden yüzerek gelen araç
    # kareyi ya da varışı kazanamaz.
    rising = surfaced & np.concatenate(([False], ~surfaced[:-1]))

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
        hit = bool(np.any(inside & rising))
        card.earned[key] = hit
        if hit:
            card.detail[f"{name}_yuzey_t"] = float(t[np.argmax(inside & rising)])

    # Tek obje, tek tespit. Hangi karede olduğu kurayla belirlendi ve
    # **güdüm bunu bilmez**: araç iki kareyi de aramak zorunda.
    found_t = guidance.object_found_t
    confirmed = found_t is not None
    card.earned["tespit_gosterim"] = confirmed
    card.earned["tespit_dogru_kare"] = False
    if confirmed:
        square = field_geometry.square(guidance.object_square)
        card.detail["tespit_t"] = float(found_t)
        offset = _nav_offset(result, float(found_t))
        card.detail["tespit_konum_hatasi"] = float(np.linalg.norm(offset))
        # Yanlış karede yapılan işaretleme puan almaz: işaretin **gerçek**
        # karenin içinde kalması gerekir. Şartname sınırı da kabul
        # ediyor ("karenin sınır çizgisi üzerindeki işaretler de kabul
        # edilir", Madde 7.3.1), o yüzden eşitlik dahil.
        seen = guidance.object_position[:2] + offset
        # Obje karelerden birinin içindedir (Madde 7.2.1): dışarı düşen işaret
        # en yakın karenin sınırına çekilir (karar 426).
        mark = min(
            (sq.clamp(seen) for sq in field_geometry.squares),
            key=lambda p: float(np.linalg.norm(p - seen)),
        )
        # 1e-9: sınıra çekilen işaret yuvarlamayla dışarı düşmesin.
        card.earned["tespit_dogru_kare"] = bool(square.signed_distance(mark) <= 1e-9)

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
        returned = inside_arrival & rising
        returned[: first_departure + 1] = False
        card.earned["varis"] = bool(np.any(returned))
        card.detail["ayrilis_t"] = float(t[first_departure])
        if card.earned["varis"]:
            index = int(np.argmax(returned))
            card.t_finish = float(t[index])
            card.detail["varis_t"] = card.t_finish

    # Bütçe varışta kapanır: araç bitişten sonra yüzeyde bekler ve o süre
    # görevin değil, koşunun kuyruğudur.
    until = t.size if card.t_finish is None else int(np.searchsorted(t, card.t_finish)) + 1
    card.surfacings, card.surface_seconds = surface_budget(t[:until], surfaced[:until])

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

    Şartname okunduktan sonra **boş**: kalemler de bonuslar da Tablo 3
    ve Tablo 4'ten birebir alındı (karar 227). İşlev kaldırılmadı çünkü
    rapor bölümü bu listeden üretiliyor ve yeni bir tahmin eklenirse
    kendiliğinden görünmesi gerekiyor.
    """
    return tuple(item.key for item in (*SCORE_ITEMS, *BONUS_ITEMS) if "TBD" in item.source)
