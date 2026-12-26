"""T36-T38: puan aritmetiği, kampanya yinelenebilirliği, sıralama kararlılığı.

M11'in kabul testleri. Kampanyanın değeri ortalama puanı bilmekten
değil, **hangi belirsizliğin kaç puana mal olduğunu** bilmekten gelir;
ve o cevabın kendi hata payını birlikte vermekten.
"""

from __future__ import annotations

import numpy as np
import pytest

from uwsim.mission.scoring import (
    BONUS_ITEMS,
    MISSION_SECONDS,
    SCORE_ITEMS,
    TOTAL_BONUS,
    TOTAL_GP,
    ScoreCard,
    match_points,
    score_table,
    unknown_scoring_values,
)
from uwsim.verify.campaign import (
    CampaignReport,
    MissionTrial,
    ScoreDistribution,
    run_score_campaign,
    sample_from_scorecards,
    sample_trials,
    sensitivity_from_samples,
    std_relative_error,
)

ALL_KEYS = tuple(item.key for item in SCORE_ITEMS)


def card(earned_keys=(), t_finish=None, aborted=False) -> ScoreCard:
    return ScoreCard(
        earned={key: (key in earned_keys) for key in ALL_KEYS},
        t_finish=t_finish,
        aborted=aborted,
    )


# --- T36: puan aritmetiği ------------------------------------------------


def test_t36_the_score_items_sum_to_one_hundred():
    """20+20+15+15+30 = 100 GP; 220 = 100 GP + 100 azami SP + 20 BP.

    İlk yazım 220'yi 100 GP + 120 bonus diye bölüyordu ve bonusları
    uyduruyordu. Şartname (Madde 7.3.2, sayfa 34) azami bonusu
    **20** veriyor; kalan 100, SP'nin kuramsal üst sınırıdır.
    """
    assert TOTAL_GP == pytest.approx(100.0)
    assert TOTAL_BONUS == pytest.approx(20.0)
    assert TOTAL_GP + match_points(TOTAL_GP, MISSION_SECONDS) + TOTAL_BONUS == pytest.approx(220.0)
    assert sorted(item.points for item in SCORE_ITEMS) == [15.0, 15.0, 20.0, 20.0, 30.0]
    assert sorted(item.points for item in BONUS_ITEMS) == [5.0, 5.0, 10.0]


@pytest.mark.parametrize(
    ("gp", "remaining", "expected"),
    [
        # Elle hesaplanmış vakalar: SP = GP × (kalan/600).
        (100.0, 600.0, 100.0),  # anında bitmiş (kuramsal üst sınır)
        (100.0, 300.0, 50.0),  # yarı sürede
        (100.0, 202.0, 100.0 * 202.0 / 600.0),  # ölçülen koşu: 397.6 s
        (70.0, 150.0, 17.5),  # 70 × 0.25
        (0.0, 600.0, 0.0),  # hiç puan yok
        (100.0, 0.0, 0.0),  # süre doldu
    ],
)
def test_t36_match_points_is_exact(gp, remaining, expected):
    """`SP = GP × (kalan/600)` birebir."""
    assert match_points(gp, remaining) == pytest.approx(expected, rel=1e-12)


def test_t36_negative_remaining_time_is_clipped():
    """Süreyi aşan koşu süre çarpanından puan kazanamaz, **negatif de** almaz.

    Kırpmamak negatif puan üretirdi ve bu şartnamede yok.
    """
    assert match_points(100.0, -50.0) == 0.0
    assert match_points(100.0, -50.0, bonus=60.0) == pytest.approx(60.0)


def test_t36_bonus_adds_after_the_time_multiplier():
    """Bonus süre çarpanına **tabi değil**: çarpan yalnızca GP'ye uygulanır."""
    assert match_points(100.0, 300.0, bonus=60.0) == pytest.approx(110.0)


def test_t36_scorecard_computes_gp_and_sp():
    """Döküm GP'yi toplar, SP'yi kalan süreyle çarpar."""
    full = card(ALL_KEYS, t_finish=397.6)
    assert full.gp == pytest.approx(100.0)
    assert full.remaining == pytest.approx(MISSION_SECONDS - 397.6)
    assert full.sp == pytest.approx(100.0 * (600.0 - 397.6) / 600.0)
    assert full.completed
    assert full.missing() == ()

    partial = card(("kare1_yuzey", "tespit_gosterim"), t_finish=None)
    assert partial.gp == pytest.approx(35.0)
    assert partial.remaining == 0.0, "görev bitmediyse kalan süre sıfır"
    assert partial.sp == 0.0
    assert not partial.completed
    assert set(partial.missing()) == {"kare2_yuzey", "tespit_dogru_kare", "varis"}


def test_t36_an_aborted_run_is_not_completed_even_with_arrival():
    """İptal edilen koşu, varış kalemini almış olsa da tamamlanmış sayılmaz."""
    aborted = card(ALL_KEYS, t_finish=400.0, aborted=True)
    assert aborted.gp == pytest.approx(100.0)
    assert not aborted.completed
    assert aborted.sp == 0.0, "iptal edilen koşu süre puanı almaz"


def test_t36_every_score_item_cites_the_specification():
    """Puan kalemleri artık **çıkarım değil alıntı**.

    Eski sürüm dağılımı HANDOVER §1'den çıkarıyor ve her kalemi
    `TBD — şartname` ile işaretliyordu. Şartname okundu (Tablo 3,
    Tablo 4, Madde 7.3.2; `docs/SARTNAME_BULGULAR.md`), dolayısıyla
    `TBD` işaretli kalem kalmadı. Test bunun **geriye dönmemesini**
    sınıyor: bir kalem yeniden tahmine dönerse burası yakalar.
    """
    assert unknown_scoring_values() == ()
    rows = score_table()
    assert len(rows) == len(SCORE_ITEMS) + len(BONUS_ITEMS)
    assert sum(row["points"] for row in rows if row["kind"] == "gp") == pytest.approx(100.0)
    assert sum(row["points"] for row in rows if row["kind"] == "bonus") == pytest.approx(20.0)
    for row in rows:
        assert "TBD" not in row["source"], row
        assert "Madde" in row["source"], row


# --- T37: kampanya yinelenebilir -----------------------------------------


def deterministic_runner(trial: MissionTrial) -> ScoreCard:
    """Tohumdan ve parametrelerden türeyen **sentetik** koşucu.

    Gerçek görev koşusu ~80 saniye duvar saati; 32 örneklik bir kampanya
    testte 40 dakika sürerdi. Kampanya **makinesini** sınamak için
    gerçek fizik gerekmiyor: gereken, girdiden çıktıya deterministik bir
    eşleme. Gerçek koşucuyla uçtan uca bağlantıyı aşağıdaki
    `test_t37_the_real_runner_plugs_in` sınıyor.
    """
    table = dict(trial.overrides)
    mass = table.get("mass", 23.0)
    rho = table.get("rho", 1025.0)
    rng = np.random.default_rng(trial.seed)

    # Ağır araç yavaş: süre uzar. Yoğunluk kaldırmayı etkiler.
    t_finish = 360.0 + 6.0 * (mass - 23.0) + 0.05 * (rho - 1025.0) + rng.normal(0.0, 5.0)
    earned = {key: True for key in ALL_KEYS}
    if mass > 24.5:
        earned["tespit_dogru_kare"] = False  # eşik: ağır araç karede yavaş kalıyor
    if t_finish > MISSION_SECONDS:
        earned["varis"] = False
        return ScoreCard(earned=earned, t_finish=None)
    return ScoreCard(earned=earned, t_finish=t_finish)


def test_t37_the_campaign_is_reproducible():
    """Aynı tohum kümesi iki kez: puan dağılımı **birebir** aynı."""
    trials = sample_trials(range(1, 17), {"mass": (23.0, 0.8)}, rng_seed=5)
    first = run_score_campaign(deterministic_runner, trials)
    second = run_score_campaign(deterministic_runner, trials)
    assert np.array_equal(first.distribution.sp, second.distribution.sp)
    assert np.array_equal(first.distribution.gp, second.distribution.gp)
    assert first.distribution.item_rates() == second.distribution.item_rates()
    assert first.ranking() == second.ranking()


def test_t37_sampling_is_reproducible_and_separable():
    """Parametre örneklemesi koşu tohumundan **ayrı** üretilir.

    İkisini aynı tohuma bağlamak, koşu tohumunu değiştirmeden aynı
    parametre örneğini tekrar kullanmayı imkânsız yapardı.
    """
    a = sample_trials([1, 2, 3], {"mass": (23.0, 1.0)}, rng_seed=7)
    b = sample_trials([1, 2, 3], {"mass": (23.0, 1.0)}, rng_seed=7)
    c = sample_trials([1, 2, 3], {"mass": (23.0, 1.0)}, rng_seed=8)
    assert [t.overrides for t in a] == [t.overrides for t in b]
    assert [t.overrides for t in a] != [t.overrides for t in c]
    # Koşu tohumları aynı kalır: aynı parametre örneği farklı tohumlarla.
    d = sample_trials([10, 20, 30], {"mass": (23.0, 1.0)}, rng_seed=7)
    assert [t.overrides for t in a] == [t.overrides for t in d]


def test_t37_the_distribution_reports_what_was_missed():
    """Dağılımın asıl çıktısı kalem kazanma oranları.

    "42 puan" bilgisi hangi kalemin kaçırıldığını söylemez; kampanya da
    hangi parametrenin hangi kalemi düşürdüğünü gösteremez.
    """
    trials = sample_trials(range(1, 33), {"mass": (24.0, 1.0)}, rng_seed=3)
    report = run_score_campaign(deterministic_runner, trials)
    rates = report.distribution.item_rates()
    assert set(rates) == set(ALL_KEYS)
    assert rates["kare1_yuzey"] == pytest.approx(1.0)
    # Ağırlık eşiği Kare 2 tespitini düşürüyor: oran 0 ile 1 arasında.
    assert 0.0 < rates["tespit_dogru_kare"] < 1.0, f"eşik hiç tetiklenmedi: {rates}"
    assert 0.0 <= report.distribution.completion_probability() <= 1.0
    assert 0.0 <= report.distribution.probability_sp_at_least(40.0) <= 1.0
    percentiles = report.distribution.percentiles()
    assert percentiles[5] <= percentiles[50] <= percentiles[95]


def test_t37_an_empty_campaign_does_not_crash():
    """Boş dağılım NaN döner, sıfır değil: sıfır "puan alınmadı" demektir."""
    empty = ScoreDistribution(samples=())
    assert empty.n == 0
    assert np.isnan(empty.completion_probability())
    assert empty.percentiles() == {}
    assert "boş" in empty.summary()


def test_t37_the_real_runner_plugs_in(tmp_path):
    """Gerçek görev koşusu kampanya arayüzüne **uyar**.

    Tek koşu, kısaltılmış süre: amaç fiziği değil, bağlantıyı sınamak.
    Sentetik koşucuyla yapılan bütün testler bu bağlantı sayesinde
    gerçek koşu için de geçerli.
    """
    import numpy as np

    from tests.conftest_control import (
        build,
        closed_loop,
        eskf_config,
        eskf_estimator,
        noisy_sensors,
        write_sea,
    )
    from uwsim.autonomy.eskf import NominalState
    from uwsim.mission.autonomy import MissionGuidance, MissionProfile
    from uwsim.mission.detection import DetectionModel
    from uwsim.mission.field import load_field
    from uwsim.mission.scoring import score_run
    from uwsim.sensors.altimeter import Altimeter

    sea = write_sea(tmp_path)
    field_geometry = load_field("configs/fields/teknofest_2027.yaml")

    def runner(trial: MissionTrial) -> ScoreCard:
        env, veh, bank = build(sea)
        sensors, _ = noisy_sensors()
        sensors.append(Altimeter(name="altimeter", rate_hz=10.0, max_range=50.0, sigma=0.02))
        estimator = eskf_estimator(
            eskf_config(),
            NominalState(p_n=np.zeros(3), q=np.array([1.0, 0.0, 0.0, 0.0])),
            altimeter=True,
        )
        guidance = MissionGuidance(
            field_geometry,
            MissionProfile(),
            detection=DetectionModel(),
            seed=trial.seed,
            # Kura açıkça veriliyor: 150 saniyede yalnızca Kare 1'e
            # varılıyor, obje Kare 2'ye düşseydi test kuranın tohumuna
            # bağlı olurdu.
            object_square="kare1",
        )
        sensors.append(guidance.camera())
        result, _ = closed_loop(
            env,
            veh,
            bank,
            guidance,
            duration=150.0,
            z0=0.0,
            sensors=sensors,
            estimator=estimator,
            seed=trial.seed,
            log_interval=0.5,
        )
        return score_run(result, guidance)

    report = run_score_campaign(runner, [MissionTrial(seed=1, overrides=(("mass", 23.0),))])
    assert report.distribution.n == 1
    sample = report.distribution.samples[0]
    # 150 saniyede Kare 1'e varılıp tespit yapılır, varışa dönülmez.
    assert dict(sample.earned)["tespit_gosterim"], "tespit yapılmadı"
    # Varış puanı **dönüşe** verilir: sahanın varış noktası kalkış
    # noktasıyla aynı (0, 0) olduğu için araç t = 0'da zaten orada ve
    # yüzeyde. İlk yazımda bu koşu varış puanını alıyordu; puanlayıcı
    # artık varış yarıçapından çıkmış olmayı şart koşuyor.
    assert not dict(sample.earned)["varis"], "Kare 2'ye gitmeden varış puanı alındı"
    assert sample.sp == 0.0, "görev bitmediği hâlde SP sıfır değil"
    assert sample.gp > 0.0


# --- T38: sıralama kararlılığı -------------------------------------------


def test_t38_the_std_relative_error_is_printed_next_to_every_ranking():
    """Her sıralamanın yanında `1/√(2(n−1))` basılır.

    Karar 53'te bir bulgu bu sayı basılmadığı için yanlışlıkla
    kaydedilip geri alındı. Aynı hata tekrar edilmez.
    """
    assert std_relative_error(32) == pytest.approx(1.0 / np.sqrt(62.0))
    # n = 2 -> 1/√2 = %70.7: iki örnekle σ'nın kendisi kadar hata var.
    assert std_relative_error(2) == pytest.approx(1.0 / np.sqrt(2.0))
    assert std_relative_error(1) == float("inf")
    # n büyüdükçe daralır.
    assert std_relative_error(200) < std_relative_error(32) < std_relative_error(8)

    trials = sample_trials(range(1, 33), {"mass": (23.5, 1.0), "rho": (1025.0, 8.0)}, rng_seed=1)
    report = run_score_campaign(deterministic_runner, trials)
    text = report.summary()
    assert "göreli hatası" in text
    assert "±12.7%" in text, f"n=32 için ±12.7% beklenirdi:\n{text}"
    assert "σ_SP" in text


def test_t38_a_ranking_within_the_error_is_declared_unresolvable():
    """İki σ birbirinden hatadan az ayrışıyorsa sıralama **anlamsızdır**.

    Bunu söylemek yerine sıralamayı olduğu gibi raporlamak, gürültüyü
    bulgu gibi sunmak olurdu.
    """
    from uwsim.verify.campaign import ParameterSensitivity

    # Elle kurulmuş iki duyarlılık: σ'ları %2 ayrışıyor, n=32'nin hatası
    # %12.7. Ayırt edilemez olmalı.
    close = (
        ParameterSensitivity("a", np.arange(32.0), np.linspace(0.0, 10.0, 32), np.zeros(32)),
        ParameterSensitivity("b", np.arange(32.0), np.linspace(0.0, 10.2, 32), np.zeros(32)),
    )
    distribution = sample_from_scorecards(
        [card(ALL_KEYS, t_finish=400.0) for _ in range(32)],
        seeds=range(32),
        overrides=[(("a", 0.0), ("b", 0.0))] * 32,
    )
    report = CampaignReport(distribution=distribution, sensitivities=close)
    assert not report.ranking_is_resolvable("a", "b")
    assert "ayırt edilemez" in report.summary()

    # Üç kat ayrışan iki σ ayırt edilebilir.
    far = (
        close[0],
        ParameterSensitivity("b", np.arange(32.0), np.linspace(0.0, 30.0, 32), np.zeros(32)),
    )
    report = CampaignReport(distribution=distribution, sensitivities=far)
    assert report.ranking_is_resolvable("a", "b")
    assert report.ranking() == ["b", "a"]


def test_t38_a_small_campaign_says_so():
    """Az örnekle kampanya **kendi güvenilmezliğini** rapora yazar.

    n = 8 ile σ'nın göreli hatası ±%26.7 (`1/√14`); bu sayıyla hiçbir
    sıralama savunulamaz ve rapor bunu not olarak basar.
    """
    trials = sample_trials(range(1, 9), {"mass": (23.5, 1.0), "rho": (1025.0, 8.0)}, rng_seed=2)
    report = run_score_campaign(deterministic_runner, trials)
    assert report.notes, "küçük kampanya uyarı basmadı"
    assert "güvenilir değil" in report.notes[0]
    assert "±26.7%" in report.notes[0]


def test_t38_score_sensitivity_differs_from_trajectory_sensitivity():
    """Puan **eşiklidir** ve bu onu yörünge metriklerinden ayırır.

    M5'in duyarlılığı yörünge üzerindeydi. Ağırlık burada SP'yi iki
    yoldan etkiliyor: süreyi uzatarak (sürekli) ve Kare 2 tespit eşiğini
    geçirerek (kesikli). İkinci etki korelasyonda görünmez ama aralıkta
    görünür; o yüzden ikisi birlikte raporlanıyor.
    """
    trials = sample_trials(range(1, 65), {"mass": (24.0, 1.2)}, rng_seed=4)
    report = run_score_campaign(deterministic_runner, trials)
    mass = sensitivity_from_samples(report.distribution, "mass")
    assert mass.sp_std > 0.0
    assert mass.sp_span > mass.sp_std, "aralık σ'dan küçük: dağılım dejenere"
    assert mass.correlation() < -0.3, f"ağırlık SP'yi düşürmeli, r={mass.correlation():+.2f}"
    # GP de kaydedilir: eşik etkisini SP'den ayırmak için gerekli.
    assert mass.gp.min() < mass.gp.max(), "GP hiç değişmedi: eşik tetiklenmedi"


def test_t38_a_missing_parameter_is_refused():
    """Olmayan bir parametrenin duyarlılığı **sıfır raporlanmaz**.

    Sıfır raporlamak o parametrenin önemsiz olduğu izlenimini verirdi.
    """
    trials = sample_trials(range(1, 9), {"mass": (23.0, 0.5)}, rng_seed=1)
    report = run_score_campaign(deterministic_runner, trials)
    with pytest.raises(KeyError, match="önemsiz"):
        sensitivity_from_samples(report.distribution, "bu_parametre_yok")
