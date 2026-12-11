"""Monte Carlo kampanyası: puan dağılımı ve **puan üzerinde** duyarlılık.

M5'in duyarlılığı yörünge metrikleri üzerindeydi (yol, derinlik sapması).
Asıl soru farklı: *"hangi parametre belirsizliği bana kaç puana mal
oluyor?"* Bir parametre yörüngeyi çok değiştirip puanı hiç
değiştirmeyebilir (araç yine kareye varır) ya da tersine, küçük bir
etkisi eşiği geçirip 20 puan kaybettirebilir. Puan **eşikli** bir
büyüklüktür ve bu onu yörünge metriklerinden niteliksel olarak ayırır.

Örnek sayısı disiplini: σ tahmininin kendi göreli hatası
`1/√(2(n−1))`. Rapor bu sayıyı **her sıralamanın yanında** basar;
karar 53'te bir bulgu bu yüzden yanlışlıkla kaydedilip geri alındı.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

#: Varsayılan örnek sayısı. 32 ile σ'nın göreli hatası %12.7.
DEFAULT_SAMPLES = 32


def std_relative_error(n: int) -> float:
    """`1/√(2(n−1))`: σ tahmininin kendi göreli hatası."""
    if n < 2:
        return float("inf")
    return 1.0 / np.sqrt(2.0 * (n - 1))


@dataclass(frozen=True)
class ScoreSample:
    """Tek koşunun puan sonucu ve onu üreten girdiler."""

    seed: int
    gp: float
    sp: float
    remaining: float
    completed: bool
    aborted: bool
    earned: tuple[tuple[str, bool], ...]
    overrides: tuple[tuple[str, float], ...] = ()
    label: str = ""


@dataclass
class ScoreDistribution:
    """Puan dağılımı ve ondan çıkan istatistikler."""

    samples: tuple[ScoreSample, ...]

    @property
    def n(self) -> int:
        return len(self.samples)

    @property
    def gp(self) -> np.ndarray:
        return np.array([s.gp for s in self.samples], dtype=float)

    @property
    def sp(self) -> np.ndarray:
        return np.array([s.sp for s in self.samples], dtype=float)

    def completion_probability(self) -> float:
        """`P(görevi tamamlama)`."""
        if not self.n:
            return float("nan")
        return float(np.mean([s.completed for s in self.samples]))

    def probability_sp_at_least(self, threshold: float) -> float:
        """`P(SP ≥ x)`."""
        if not self.n:
            return float("nan")
        return float(np.mean(self.sp >= float(threshold)))

    def percentiles(self, which=(5, 25, 50, 75, 95)) -> dict[int, float]:
        if not self.n:
            return {}
        return {int(p): float(np.percentile(self.sp, p)) for p in which}

    def item_rates(self) -> dict[str, float]:
        """Her puan kaleminin kazanılma oranı.

        Dağılımın ortalaması "42 puan" der; bu tablo hangi kalemin
        kaçırıldığını der. Kampanyanın asıl çıktısı bu.
        """
        if not self.n:
            return {}
        keys = [key for key, _ in self.samples[0].earned]
        out = {}
        for key in keys:
            out[key] = float(np.mean([dict(s.earned).get(key, False) for s in self.samples]))
        return out

    def summary(self) -> str:
        if not self.n:
            return "boş dağılım"
        error = std_relative_error(self.n)
        lines = [
            f"n = {self.n}  (σ'nın göreli hatası ±{100 * error:.1f}%)",
            f"  GP  ortalama {self.gp.mean():6.2f}  σ {self.gp.std(ddof=1):5.2f}",
            f"  SP  ortalama {self.sp.mean():6.2f}  σ {self.sp.std(ddof=1):5.2f}",
            f"  P(tamamlama) = {self.completion_probability():.3f}",
        ]
        percentiles = self.percentiles()
        lines.append(
            "  SP yüzdelikleri: " + "  ".join(f"p{p}={v:.1f}" for p, v in percentiles.items())
        )
        lines.append("  kalem kazanma oranları:")
        for key, rate in self.item_rates().items():
            lines.append(f"    {key:14s} {rate:.3f}")
        return "\n".join(lines)


@dataclass
class ParameterSensitivity:
    """Tek bir parametrenin **puan üzerindeki** duyarlılığı."""

    name: str
    values: np.ndarray
    sp: np.ndarray
    gp: np.ndarray

    @property
    def sp_std(self) -> float:
        return float(np.std(self.sp, ddof=1)) if self.sp.size > 1 else 0.0

    @property
    def sp_span(self) -> float:
        return float(self.sp.max() - self.sp.min()) if self.sp.size else 0.0

    def correlation(self) -> float:
        """Parametre ile SP arasındaki Pearson korelasyonu.

        Puan eşikli olduğu için korelasyon zayıf kalabilirken `sp_span`
        büyük olabilir; ikisi birlikte raporlanır.
        """
        if self.values.size < 2 or np.std(self.values) == 0.0 or np.std(self.sp) == 0.0:
            return 0.0
        return float(np.corrcoef(self.values, self.sp)[0, 1])


@dataclass
class CampaignReport:
    """Kampanya çıktısı: dağılım + duyarlılık sıralaması."""

    distribution: ScoreDistribution
    sensitivities: tuple[ParameterSensitivity, ...] = ()
    seeds: tuple[int, ...] = ()
    notes: tuple[str, ...] = field(default_factory=tuple)

    def ranking(self) -> list[str]:
        """Parametreleri SP standart sapmasına göre sıralar (büyükten)."""
        return [s.name for s in sorted(self.sensitivities, key=lambda s: -s.sp_std)]

    def ranking_is_resolvable(self, first: str, second: str) -> bool:
        """İki parametrenin sırası örnek sayısındaki hatanın **içinde** ayırt edilebilir mi.

        `σ`nın göreli hatası `1/√(2(n−1))`; iki σ birbirinden bu
        hatadan az ayrışıyorsa sıralama anlamsızdır ve öyle
        **söylenmek** zorundadır (karar 53).
        """
        lookup = {s.name: s for s in self.sensitivities}
        a, b = lookup[first].sp_std, lookup[second].sp_std
        if max(a, b) == 0.0:
            return False
        error = std_relative_error(self.distribution.n)
        return abs(a - b) > error * max(a, b)

    def summary(self) -> str:
        lines = [self.distribution.summary()]
        if self.sensitivities:
            error = std_relative_error(self.distribution.n)
            lines.append(f"  SP duyarlılığı (σ'nın göreli hatası ±{100 * error:.1f}%):")
            ordered = sorted(self.sensitivities, key=lambda s: -s.sp_std)
            for rank, item in enumerate(ordered, start=1):
                mark = ""
                if rank < len(ordered) and not self.ranking_is_resolvable(
                    item.name, ordered[rank].name
                ):
                    mark = "  <- sıradakiyle ayırt edilemez"
                lines.append(
                    f"    {rank}. {item.name:20s} σ_SP {item.sp_std:6.2f}  "
                    f"aralık {item.sp_span:6.2f}  r {item.correlation():+.2f}{mark}"
                )
        for note in self.notes:
            lines.append(f"  not: {note}")
        return "\n".join(lines)


def sample_from_scorecards(cards, seeds, overrides=None, labels=None) -> ScoreDistribution:
    """`ScoreCard` listesinden dağılım kurar."""
    overrides = overrides or [()] * len(cards)
    labels = labels or [""] * len(cards)
    samples = tuple(
        ScoreSample(
            seed=int(seed),
            gp=card.gp,
            sp=card.sp,
            remaining=card.remaining,
            completed=card.completed,
            aborted=card.aborted,
            earned=tuple(sorted(card.earned.items())),
            overrides=tuple(over),
            label=str(label),
        )
        for card, seed, over, label in zip(cards, seeds, overrides, labels, strict=True)
    )
    return ScoreDistribution(samples=samples)


def sensitivity_from_samples(
    distribution: ScoreDistribution, parameter: str
) -> ParameterSensitivity:
    """Dağılımdan tek bir parametrenin duyarlılığını çıkarır.

    Örneklerin `overrides` alanında o parametre yoksa hata verir:
    olmayan bir parametrenin duyarlılığını sıfır raporlamak, o
    parametrenin önemsiz olduğu izlenimini verirdi.
    """
    values, sp, gp = [], [], []
    for sample in distribution.samples:
        table = dict(sample.overrides)
        if parameter not in table:
            raise KeyError(
                f"örnek (tohum {sample.seed}) {parameter!r} içermiyor; "
                f"duyarlılığı sıfır raporlamak onu önemsiz gösterirdi"
            )
        values.append(table[parameter])
        sp.append(sample.sp)
        gp.append(sample.gp)
    return ParameterSensitivity(
        name=parameter,
        values=np.array(values, dtype=float),
        sp=np.array(sp, dtype=float),
        gp=np.array(gp, dtype=float),
    )


# --- görev kampanyası ------------------------------------------------------


@dataclass(frozen=True)
class MissionTrial:
    """Bir kampanya koşusunun tarifi: tohum + parametre örneği."""

    seed: int
    overrides: tuple[tuple[str, float], ...] = ()
    label: str = ""


def sample_trials(
    seeds,
    parameters: dict[str, tuple[float, float]],
    rng_seed: int = 0,
) -> list[MissionTrial]:
    """Tohum × parametre belirsizliği kombinasyonu.

    `parameters`: ad -> `(ortalama, σ)`. Örnekleme tohumu ayrı
    (`rng_seed`) tutuluyor: koşu tohumunu değiştirmeden parametre
    örneklemesini yeniden üretebilmek gerekiyor; ikisini aynı tohuma
    bağlamak bu ikisini birbirine kilitlerdi.
    """
    rng = np.random.default_rng(rng_seed)
    out = []
    for seed in seeds:
        draw = tuple(
            (name, float(rng.normal(mean, sigma))) for name, (mean, sigma) in parameters.items()
        )
        out.append(MissionTrial(seed=int(seed), overrides=draw, label=f"tohum_{seed}"))
    return out


def run_score_campaign(runner, trials) -> CampaignReport:
    """Kampanyayı koşar ve rapor üretir.

    Args:
        runner: `(MissionTrial) -> ScoreCard` çağrılabiliri. Görev
            koşumunun kendisi buraya **enjekte edilir**; kampanya
            modülü simülatörü, sensörleri ya da otonomiyi bilmez.
            Böylece aynı kampanya kodu hem gerçek koşuyla hem de
            sentetik bir koşucuyla sınanabilir.
        trials: `MissionTrial` dizisi.

    Returns:
        Dağılım + her parametre için SP duyarlılığı.
    """
    trials = list(trials)
    cards = [runner(trial) for trial in trials]
    distribution = sample_from_scorecards(
        cards,
        seeds=[trial.seed for trial in trials],
        overrides=[trial.overrides for trial in trials],
        labels=[trial.label for trial in trials],
    )
    names: list[str] = []
    for trial in trials:
        for name, _ in trial.overrides:
            if name not in names:
                names.append(name)
    sensitivities = tuple(sensitivity_from_samples(distribution, name) for name in names)
    notes = []
    error = std_relative_error(distribution.n)
    if error > 0.2:
        notes.append(
            f"n = {distribution.n} ile σ'nın göreli hatası ±{100 * error:.1f}%: "
            f"sıralama güvenilir değil, örnek sayısı artırılmalı"
        )
    return CampaignReport(
        distribution=distribution,
        sensitivities=sensitivities,
        seeds=tuple(trial.seed for trial in trials),
        notes=tuple(notes),
    )
