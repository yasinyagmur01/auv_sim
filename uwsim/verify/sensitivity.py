"""Monte Carlo duyarlılık analizi — SIM_SPEC 8.3'ün öncelik sırasını teyit eder.

SIM_SPEC 8.3 şu etki sırasını **iddia eder** ve "duyarlılık analiziyle teyit
edilecek" der:

    ağırlık/kaldırma ve aralarındaki mesafe
      -> itici eğrileri
      -> kuadratik sönüm
      -> akıntı
      -> ek kütle
      -> lineer sönüm

Bu modül o iddiayı ölçer. Yöntem **tek seferde bir grup** (one-at-a-time)
Monte Carlo'dur: her grup kendi konfigürasyondaki belirsizliğiyle
örneklenirken diğer tüm parametreler nominal tutulur; görev açısından
anlamlı çıktıların saçılması (standart sapması) ölçülür ve gruplar buna göre
sıralanır.

Neden kendi sigmalarıyla: 8.3'ün sırası "hangi parametre fizikte en
etkili" değil, **"hangi parametrenin belirsizliği sonucu en çok bozar"**
sorusunun cevabıdır. Hacim %3 biliniyorken lineer sönüm %50 bilinmiyorsa,
ikisinin pratik etkisi fiziksel katsayılarından değil bu bilgi düzeyinden
doğar. Bu yüzden perturbasyonlar YAML'daki `sigma` / `sigma_pct` / `range`
değerlerinden alınır.

Çıktı metrikleri yarışma görevinden türetilir (şartname 4.2, 10 dk süre):

* `yol` — yatay kat edilen mesafe (m). Kare 1 / Kare 2'ye yetişip
  yetişmemeyi belirler; `SP = GP × (kalan s / 600)` nedeniyle doğrudan puan.
* `derinlik_sapmasi` — başlangıç derinliğinden sapma (m). Oto İrtifa'nın
  zorluğu; araç hafif pozitif yüzerliyse kendiliğinden yükselir.
* `hiz` — son ileri hız (m/s).

**Sıralama tek bir evrensel sıralama değildir.** İki şeye bağlıdır:

* **Hangi metriğe baktığınıza.** Ağırlık/kaldırma derinlik sapmasında
  ezici biçimde birincidir, yatay yolda sondan birincidir.
Zaman ufkuna ise **bağlı değildir**: ağırlık/kaldırma hem 6 s hem 30 s
ufkunda derinlik sapmasında birincidir. (İlk ölçümde 3-4 örnekle aksi
görünmüştü; bu örnekleme gürültüsüydü, bkz. `std_relative_error`.)

Rapor bu yüzden metrik bazında sıralama ve korelasyon verir, tek bir sayı
değil.

Senaryo dönme sönümü artırılmış araçla koşulur. Örnek aracın kendisi
ileri seyirde Munk momenti yüzünden pitch'te kararsızdır (bkz.
`docs/DECISIONS.md` 42); kararsız bir yörüngede metrikler kaotik olur ve
duyarlılık sinyalini boğar. Kararsızlığı ölçmek bu modülün işi değil, onu
`examples/example_scenario.py` gösterir.
"""

from __future__ import annotations

import copy
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from uwsim.core.frames import rotation_matrix
from uwsim.core.simulator import Simulator
from uwsim.core.state import State
from uwsim.environment.environment import build_env
from uwsim.params.loader import build_vehicle, load_env_spec, load_vehicle_spec
from uwsim.params.sampling import make_rng, sample_value
from uwsim.physics.thrusters import NEUTRAL_PWM, ThrustCurve, ThrusterBank

REPO_ROOT = Path(__file__).resolve().parents[2]
VEHICLE_PATH = REPO_ROOT / "configs" / "vehicles" / "example_auv.yaml"
ENV_PATH = REPO_ROOT / "configs" / "environments" / "harbor.yaml"

#: Senaryo: sabit ileri komut, 4 yatay itici tam ileri.
COMMAND = np.array([1700.0] * 4 + [NEUTRAL_PWM] * 4)
VOLTAGE = 16.0
DURATION = 30.0
#: dt=4e-3'te integrasyon hatası (bkz. convergence_study) parametre kaynaklı
#: saçılmanın mertebelerce altındadır; bu yüzden duyarlılık ölçümünü bozmaz.
DT = 4e-3
START_DEPTH = 5.0
#: İtici eğrisi belirsizliği: `configs/thrusters/example_thruster.yaml`
#: itki tablosu için `sigma_pct: 10`.
THRUST_SIGMA_PCT = 10.0
#: Dönme sönümü: senaryoyu Munk kararsızlığından arındırmak için.
ROTATIONAL_DAMPING = 8.0

#: Grup -> araç parametre adları. SIM_SPEC 8.3 sırasıyla.
VEHICLE_GROUPS: dict[str, tuple[str, ...]] = {
    "agirlik_kaldirma": ("mass", "volume", "r_b", "r_g"),
    "itici_egrisi": (),
    "kuadratik_sonum": (
        "damping.quadratic.surge.area",
        "damping.quadratic.sway.area",
        "damping.quadratic.heave.area",
        "damping.quadratic.roll_pitch_yaw",
    ),
    "akinti": (),
    "ek_kutle": ("added_mass_diag",),
    "lineer_sonum": ("damping.linear_diag",),
    "atalet": ("inertia",),
}
#: SIM_SPEC 8.3'ün iddia ettiği sıra (1 = en etkili). `atalet` listede yok.
SPEC_ORDER: dict[str, int | None] = {
    "agirlik_kaldirma": 1,
    "itici_egrisi": 2,
    "kuadratik_sonum": 3,
    "akinti": 4,
    "ek_kutle": 5,
    "lineer_sonum": 6,
    "atalet": None,
}
METRICS = ("yol", "derinlik_sapmasi", "hiz")


# --------------------------------------------------------------------------- #
# Senaryo
# --------------------------------------------------------------------------- #


def _scenario_spec():
    """Örnek araç dosyasının dönme sönümü artırılmış hâli."""
    spec = load_vehicle_spec(VEHICLE_PATH)
    raw = copy.deepcopy(dict(spec.raw))
    r = ROTATIONAL_DAMPING
    raw["damping"]["quadratic"]["roll_pitch_yaw"]["value"] = [r, r, r]
    raw["damping"]["linear_diag"]["value"] = [4.0, 6.0, 8.0, 2.0, 2.0, 2.0]
    import tempfile

    tmp = Path(tempfile.mkdtemp()) / "scenario_vehicle.yaml"
    tmp.write_text(yaml.safe_dump(raw, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return load_vehicle_spec(tmp)


def run_scenario(
    vehicle,
    env,
    thrust_scale: float = 1.0,
    duration: float = DURATION,
    dt: float = DT,
) -> dict[str, float]:
    """Senaryoyu koşar ve görev metriklerini döner."""
    bank = ThrusterBank.from_vehicle(vehicle)
    if thrust_scale != 1.0:
        curve = bank.curve
        bank = ThrusterBank(
            b_thr=bank.b_thr,
            curve=ThrustCurve(
                voltage=curve.voltage, pwm=curve.pwm, thrust=curve.thrust * thrust_scale
            ),
            time_constant=bank.time_constant,
            names=bank.names,
        )
    sim = Simulator(vehicle, env, thrusters=bank, command=COMMAND, voltage=VOLTAGE)
    result = sim.run(
        duration=duration, dt=dt, state0=State.rest(depth=START_DEPTH), log_interval=0.5
    )
    v_ned = rotation_matrix(result.q[-1]) @ result.nu[-1, 0:3]
    return {
        "yol": float(np.linalg.norm(result.p_n[-1, 0:2] - result.p_n[0, 0:2])),
        "derinlik_sapmasi": float(result.p_n[-1, 2] - START_DEPTH),
        "hiz": float(np.linalg.norm(v_ned[0:2])),
    }


# --------------------------------------------------------------------------- #
# Sonuç kapları
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class GroupSensitivity:
    """Tek bir parametre grubunun duyarlılığı.

    Attributes:
        name: Grup adı.
        spec_rank: SIM_SPEC 8.3'teki sıra; listede yoksa None.
        parameters: Değiştirilen parametre adları (rapor için).
        metrics: Metrik -> Monte Carlo örnek değerleri.
        nominal: Metrik -> nominal değer.
    """

    name: str
    spec_rank: int | None
    parameters: tuple[str, ...]
    metrics: dict[str, np.ndarray]
    nominal: dict[str, float]

    def std(self, metric: str) -> float:
        return float(np.std(self.metrics[metric], ddof=1))

    def relative_std(self, metric: str) -> float:
        """Saçılmanın nominal değere oranı; gruplar arası karşılaştırma için."""
        scale = abs(self.nominal[metric])
        if scale < 1e-12:
            return self.std(metric)
        return self.std(metric) / scale

    def span(self, metric: str) -> tuple[float, float]:
        values = self.metrics[metric]
        return float(np.min(values)), float(np.max(values))


@dataclass(frozen=True)
class SensitivityStudy:
    """Bütün grupların duyarlılığı ve 8.3 ile karşılaştırma."""

    groups: tuple[GroupSensitivity, ...]
    nominal: dict[str, float]
    n_samples: int
    seed: int
    duration: float = DURATION
    dt: float = DT
    primary_metric: str = "yol"

    def ranking(self, metric: str | None = None) -> list[str]:
        """Ölçülen sıra: en etkili grup başta. 8.3'te olmayanlar dışlanır."""
        key = metric or self.primary_metric
        ranked = [g for g in self.groups if g.spec_rank is not None]
        return [g.name for g in sorted(ranked, key=lambda g: -g.relative_std(key))]

    def spec_ranking(self) -> list[str]:
        ranked = [g for g in self.groups if g.spec_rank is not None]
        return [g.name for g in sorted(ranked, key=lambda g: g.spec_rank or 0)]

    def rank_correlation(self, metric: str | None = None) -> float:
        """Ölçülen sıra ile 8.3 arasındaki Spearman sıra korelasyonu."""
        measured = self.ranking(metric)
        spec = self.spec_ranking()
        x = np.arange(len(spec), dtype=float)
        y = np.array([measured.index(name) for name in spec], dtype=float)
        n = len(x)
        if n < 2:
            return float("nan")
        d2 = float(np.sum((x - y) ** 2))
        return 1.0 - 6.0 * d2 / (n * (n * n - 1))

    @property
    def std_relative_error(self) -> float:
        """Standart sapma tahmininin kendi göreli hatası: `1/√(2(n−1))`.

        6 örnekte %32, 24 örnekte %15, 100 örnekte %7. Sıralamadaki iki
        grubun saçılması bu paydan daha yakınsa aralarındaki sıra
        istatistiksel olarak anlamsızdır; rapor bunu açıkça söyler.
        """
        return 1.0 / np.sqrt(2.0 * (self.n_samples - 1))

    def correlations(self) -> dict[str, float]:
        """Her metrik için 8.3 ile sıra korelasyonu."""
        return {m: self.rank_correlation(m) for m in METRICS}

    def summary(self) -> str:
        lines = [
            f"Monte Carlo duyarlılık: {self.n_samples} örnek/grup, seed={self.seed}, "
            f"senaryo {self.duration:g} s @ dt={self.dt:g} s",
            "nominal: " + ", ".join(f"{k}={v:.4f}" for k, v in self.nominal.items()),
            "",
            f"{'grup':<20} {'8.3':>4} " + " ".join(f"{m:>20}" for m in METRICS),
        ]
        for g in sorted(self.groups, key=lambda g: -g.relative_std(self.primary_metric)):
            rank = "-" if g.spec_rank is None else str(g.spec_rank)
            cells = " ".join(f"{g.std(m):10.4f} ({g.relative_std(m) * 100:5.1f}%)" for m in METRICS)
            lines.append(f"{g.name:<20} {rank:>4} {cells}")
        lines += [
            "",
            f"σ tahmininin kendi göreli hatası: {self.std_relative_error * 100:.0f}%",
            "SIM_SPEC 8.3 sırası : " + " > ".join(self.spec_ranking()),
        ]
        for metric, rho in self.correlations().items():
            lines.append(f"ölçülen ({metric:<17}): " + " > ".join(self.ranking(metric)))
            lines.append(f"  Spearman: {rho:+.3f}")
        return "\n".join(lines)


# --------------------------------------------------------------------------- #
# Koşum
# --------------------------------------------------------------------------- #


def run_sensitivity(
    n_samples: int = 24,
    seed: int = 20270101,
    duration: float = DURATION,
    dt: float = DT,
    groups: Sequence[str] | None = None,
) -> SensitivityStudy:
    """Tek seferde bir grup Monte Carlo duyarlılık analizi.

    Args:
        n_samples: Grup başına örnek sayısı.
        seed: Ana tohum; her grup kendi türetilmiş tohumunu alır, böylece
            grup listesi değişse bile diğerlerinin örnekleri değişmez.
        duration, dt: Senaryo süresi ve adımı. Varsayılanlar rapor içindir.
        groups: Yalnızca bu grupları koş (None ise hepsi). Her grubun tohumu
            `VEHICLE_GROUPS` içindeki **konumundan** türetilir, bu yüzden
            filtreleme kalan grupların örneklerini değiştirmez.

    Returns:
        `SensitivityStudy`.
    """
    vehicle_spec = _scenario_spec()
    env_spec = load_env_spec(ENV_PATH)
    nominal_env = build_env(env_spec)
    nominal_vehicle = build_vehicle(vehicle_spec, nominal_env)
    nominal = run_scenario(nominal_vehicle, nominal_env, duration=duration, dt=dt)

    wanted = set(VEHICLE_GROUPS) if groups is None else set(groups)
    unknown = wanted - set(VEHICLE_GROUPS)
    if unknown:
        raise ValueError(f"bilinmeyen grup: {sorted(unknown)}")

    results: list[GroupSensitivity] = []
    for index, (name, param_names) in enumerate(VEHICLE_GROUPS.items()):
        if name not in wanted:
            continue
        rng = make_rng(seed + 1000 * (index + 1))
        samples: dict[str, list[float]] = {m: [] for m in METRICS}

        for _ in range(n_samples):
            values = {key: vehicle_spec.params[key].value for key in vehicle_spec.names()}
            thrust_scale = 1.0
            env = nominal_env

            for key in param_names:
                values[key] = sample_value(vehicle_spec.params[key], rng)

            if name == "itici_egrisi":
                thrust_scale = float(rng.normal(1.0, THRUST_SIGMA_PCT / 100.0))
            elif name == "akinti":
                # harbor.yaml: current_speed_range [0, 0.3] m/s, yön serbest
                speed = float(rng.uniform(*env_spec.params["current_speed_range"].value))
                angle = float(rng.uniform(0.0, 2.0 * np.pi))
                # build_env tam bir değer sözlüğü bekler, üzerine yazmaz.
                env_values = {key: env_spec.params[key].value for key in env_spec.names()}
                env_values["current_n"] = np.array(
                    [speed * np.cos(angle), speed * np.sin(angle), 0.0]
                )
                env = build_env(env_spec, values=env_values)

            vehicle = build_vehicle(vehicle_spec, env, values=values)
            metrics = run_scenario(
                vehicle, env, thrust_scale=thrust_scale, duration=duration, dt=dt
            )
            for metric, value in metrics.items():
                samples[metric].append(value)

        results.append(
            GroupSensitivity(
                name=name,
                spec_rank=SPEC_ORDER[name],
                parameters=param_names,
                metrics={m: np.asarray(v) for m, v in samples.items()},
                nominal=dict(nominal),
            )
        )

    return SensitivityStudy(
        groups=tuple(results),
        nominal=nominal,
        n_samples=n_samples,
        seed=seed,
        duration=duration,
        dt=dt,
    )
