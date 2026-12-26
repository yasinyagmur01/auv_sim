"""T49: 2027 şartnamesinin bağlayıcı sayılarının repoya işlendiği.

Bu testin konusu fizik değil **alıntı**. `docs/SARTNAME_BULGULAR.md`
şartnamenin her bağlayıcı maddesini hangi dosyadaki hangi değere
bağladığını söylüyor; burada o bağların koptuğunda sessiz kalmaması
sağlanıyor.

Neden ayrı dosya: bu sayıların hiçbiri bir ölçümden gelmiyor, hepsi
dışarıdan verilmiş kısıt. Onları fizik testlerinin arasına dağıtmak,
bir sayının **neden** o değerde olduğunu kaybettirirdi.
"""

from __future__ import annotations

import numpy as np
import pytest

from uwsim.mission.autonomy import ARRIVAL_RADIUS as GUIDANCE_ARRIVAL_RADIUS
from uwsim.mission.autonomy import MissionGuidance, MissionProfile
from uwsim.mission.detection import DetectionModel
from uwsim.mission.field import load_field
from uwsim.mission.scoring import (
    ARRIVAL_RADIUS,
    MAX_SURFACE_SECONDS,
    MAX_SURFACINGS,
    MISSION_SECONDS,
    SCORE_ITEMS,
    ScoreCard,
    surface_budget,
)

FIELD = "configs/fields/teknofest_2027.yaml"
ALL_KEYS = tuple(item.key for item in SCORE_ITEMS)


def card(earned_keys=(), **kwargs) -> ScoreCard:
    return ScoreCard(earned={key: (key in earned_keys) for key in ALL_KEYS}, **kwargs)


# --- Madde 7.2.1: saha ölçüleri -----------------------------------------


def test_the_squares_are_four_metres():
    """Madde 7.2.1: "Her kare **en az 4 m x 4 m** büyüklüğündedir."

    Repo 10 m varsayıyordu. 4 m alt sınırdır, yani karamsar olandır:
    kare içinde yüzeye çıkmak için yatay hata yarım kenardan (2 m)
    küçük kalmak zorunda, 5 m'den değil.
    """
    geometry = load_field(FIELD)
    for square in geometry.squares:
        assert square.size == pytest.approx(4.0), square.name
        assert "7.2.1" in square.source, f"{square.name} kaynaksız: {square.source!r}"
        assert "TBD" not in square.source
    # Yarım kenar histerezisten büyük olmalı, yoksa kareye girmek imkânsız.
    assert all(sq.hysteresis < sq.size / 2.0 for sq in geometry.squares)


def test_the_arrival_radius_is_four_metres_everywhere():
    """Madde 7.2.1: "Varış noktası kabul yarıçapı **4 metredir**."

    Değer iki yerde tutuluyordu (puanlayıcı ve güdüm) ve biri 3.0'da
    kalsaydı araç puanlamadan başka bir yere nişan alırdı. Artık tek
    tanım var; test kopyanın geri gelmemesini sınıyor.
    """
    assert ARRIVAL_RADIUS == pytest.approx(4.0)
    assert GUIDANCE_ARRIVAL_RADIUS is ARRIVAL_RADIUS


def test_the_sea_depth_is_still_unknown():
    """Madde 4.3.1: deniz derinliği **duyurulmadı**.

    20 m sayısı Madde 4.1.1'in basınç dayanımı şartıdır, dip derinliği
    değil; `source` bunu yanlış söylüyordu (madde 4.2.1 diyordu).
    """
    geometry = load_field(FIELD)
    source = geometry.sources["bottom_depth"]
    assert "TBD" in source, "deniz derinliği ölçüm gibi gösterilemez"
    assert "4.3.1" in source
    assert "bottom_depth" in geometry.unknown_values()
    # Kare boyu ise artık varsayım listesinde **değil**.
    assert not [name for name in geometry.unknown_values() if name.startswith("squares.")]


# --- Madde 7.2.1 + 7.3.2: tek obje, kurayla ------------------------------


def test_the_detection_object_is_drawn_by_lot_and_hidden_from_the_guidance():
    """Madde 7.2.1: obje karelerden **birinde**, kurayla, önceden söylenmez.

    İkisi birden sınanıyor çünkü ikisi birbirini tutuyor: kura gerçek
    olmalı (tohumla değişmeli) ama güdüm sonucu **görmemeli**, yoksa
    simülasyon takımın bilmediği bir bilgiyle arama yapar ve kare
    puanlarını haksız yere alır.
    """
    geometry = load_field(FIELD)
    names = {sq.name for sq in geometry.squares}
    drawn = {MissionGuidance(geometry, seed=s).object_square for s in range(16)}
    assert drawn <= names
    assert len(drawn) > 1, f"kura hiç değişmiyor: {drawn}"

    # Güdümün davranışı kuraya bağlı **olmamalı**: aynı tohumda iki
    # kareyi de zorlayıp yol planının birebir aynı kaldığını görüyoruz.
    plans = []
    for forced in sorted(names):
        guidance = MissionGuidance(
            geometry, MissionProfile(), detection=DetectionModel(), seed=3, object_square=forced
        )
        plans.append(
            [
                (wp.name, wp.x, wp.y)
                for phase in sorted(guidance._followers, key=str)
                for wp in guidance._followers[phase].waypoints
            ]
        )
    assert plans[0] == plans[1], "yol planı kurayı görüyor"


def test_an_unknown_object_square_is_refused():
    """Olmayan bir kare adı sessizce kabul edilmez.

    Sessiz kabul, puanlayıcıda hiç onaylanmayan bir takipçiye dönerdi:
    tespit puanı her koşuda sıfır çıkar ve nedeni görünmezdi.
    """
    geometry = load_field(FIELD)
    with pytest.raises(KeyError, match="kare bulunamadı"):
        MissionGuidance(geometry, seed=1, object_square="kare3")


# --- Madde 7.3.2 Tablo 3: süre puanı yalnızca tam tamamlamada ------------


def test_the_time_score_needs_every_table_three_item():
    """Sayfa 34: "Süre puanını yalnızca Tablo 3'teki **bütün** görevleri
    bitiren takımlar alır."

    Eski tanım kısmi başarıya da SP veriyordu. Fark küçük değil: 80/100
    GP ile 200 s kalan bir koşu eskiden 26.7 SP alıyordu, artık 0.
    """
    full = card(ALL_KEYS, t_finish=400.0)
    assert full.all_items_earned
    assert full.sp == pytest.approx(100.0 * 200.0 / MISSION_SECONDS)

    # Tek kalem eksik: GP duruyor, SP sıfırlanıyor.
    one_short = card([k for k in ALL_KEYS if k != "tespit_dogru_kare"], t_finish=400.0)
    assert one_short.gp == pytest.approx(85.0)
    assert one_short.remaining == pytest.approx(200.0)
    assert one_short.sp == 0.0, "kısmi başarı süre puanı almaz"


# --- Madde 7.3.1: yüzeye çıkış bütçesi -----------------------------------


def test_the_surface_budget_counts_only_what_follows_the_dive():
    """Madde 7.3.1: konum düzeltmesi için en fazla 5 çıkış, toplam 60 s.

    Kalkıştaki yüzeyde oluş **sayılmaz**: araç yüzeyden dalıyor, bu bir
    çıkış değil. Saymak her koşuya bedava bir ihlal eklerdi.
    """
    t = np.arange(0.0, 10.0, 1.0)
    # 0-2 s kalkışta yüzeyde, 3-5 s dalışta, 6-7 s çıkış, 8-9 s dalışta.
    surfaced = np.array([1, 1, 1, 0, 0, 0, 1, 1, 0, 0], dtype=bool)
    count, seconds = surface_budget(t, surfaced)
    assert count == 1, "kalkış bir çıkış olarak sayıldı"
    # 5->6 ve 7->8 geçişleri yarım, 6->7 tam: 0.5 + 1.0 + 0.5 = 2.0 s.
    assert seconds == pytest.approx(2.0)

    # Hiç dalmayan koşu: çıkış yok, süre yok.
    assert surface_budget(t, np.ones_like(surfaced)) == (0, 0.0)
    # Hiç yüzeye çıkmayan koşu.
    assert surface_budget(t, np.zeros_like(surfaced)) == (0, 0.0)


def test_the_surface_budget_violation_is_flagged_but_not_punished():
    """Aşımın cezası "parkura baştan başlar" (Madde 7.3.1).

    Bu bir **görev mantığı** sonucudur; puanlayıcı onu uygulamaz, yalnızca
    işaretler (karar 230, `docs/SARTNAME_BULGULAR.md` §8.1). Testin
    konusu tam olarak bu ayrım: işaret var, ceza yok.
    """
    assert (MAX_SURFACINGS, MAX_SURFACE_SECONDS) == (5, 60.0)

    ok = card(ALL_KEYS, t_finish=400.0, surfacings=5, surface_seconds=60.0)
    assert not ok.surface_budget_exceeded, "sınırın kendisi aşım değil"

    too_many = card(ALL_KEYS, t_finish=400.0, surfacings=6, surface_seconds=10.0)
    too_long = card(ALL_KEYS, t_finish=400.0, surfacings=3, surface_seconds=61.0)
    for bad in (too_many, too_long):
        assert bad.surface_budget_exceeded
        # Ceza **uygulanmıyor**: GP ve SP dokunulmamış.
        assert bad.gp == pytest.approx(100.0)
        assert bad.sp > 0.0
        assert "7.3.1" in bad.summary()
