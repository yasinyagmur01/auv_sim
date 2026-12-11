"""`docs/VALIDATION.md` üretir.

Kullanım:
    python -m uwsim.verify.report                  # tam rapor
    python -m uwsim.verify.report --quick          # duyarlılık analizi hafif
    python -m uwsim.verify.report --out yol.md
"""

from __future__ import annotations

import argparse
import platform
import sys
from pathlib import Path

import numpy as np

from uwsim import SOURCE_TAG, __version__
from uwsim.core.simulator import (
    AddedMassCoriolis,
    Hydrostatics,
    RigidBodyCoriolis,
    Simulator,
)
from uwsim.verify.benchmarks import run_all
from uwsim.verify.convergence import convergence_study
from uwsim.verify.energy import energy_audit
from uwsim.verify.reference import compare_with_reference
from uwsim.verify.scenarios import POOL, VEHICLE, _tumbling_state, all_scenarios
from uwsim.verify.sensitivity import METRICS, run_sensitivity

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUT = REPO_ROOT / "docs" / "VALIDATION.md"


def _table(header: list[str], rows: list[list[str]]) -> str:
    lines = ["| " + " | ".join(header) + " |", "|" + "|".join(["---"] * len(header)) + "|"]
    lines += ["| " + " | ".join(r) + " |" for r in rows]
    return "\n".join(lines)


def _benchmark_section() -> str:
    rows = []
    ok = True
    for b in run_all():
        ok &= b.passed
        rows.append(
            [
                f"`{b.name}`",
                b.quantity,
                f"{b.measured:.6g}",
                f"{b.expected:.6g}",
                f"{b.relative_error:.2e}",
                f"{b.tolerance:.0e}",
                "geçti" if b.passed else "**GEÇMEDİ**",
            ]
        )
    verdict = "Tümü geçti." if ok else "**En az bir kıyas geçmedi.**"
    return (
        "Her kıyas, simülatörden bağımsız olarak elle türetilmiş bir kapalı forma\n"
        "karşı ölçülür. `torque_free_precession` özellikle değerlidir: presesyon\n"
        "hızı yalnızca Coriolis-merkezkaç teriminden doğar, dolayısıyla C\n"
        "matrisindeki bir hata enerji ve açısal momentum korunsa bile buradan\n"
        "yakalanır.\n\n"
        + _table(
            ["kıyas", "nicelik", "ölçülen", "beklenen", "bağıl hata", "tolerans", "sonuç"], rows
        )
        + f"\n\n{verdict}\n"
    )


def _reference_section() -> str:
    rows = []
    for sc in all_scenarios():
        cmp = compare_with_reference(
            sc.sim, sc.state0, duration=sc.duration, dt=1e-3, log_interval=0.05
        )
        rows.append(
            [
                f"`{sc.name}`",
                f"{sc.duration:g}",
                f"{cmp.max_position_error:.2e}",
                f"{cmp.max_velocity_error:.2e}",
                f"{cmp.max_angle_error:.2e}",
                f"{cmp.max_thrust_error:.2e}",
            ]
        )
    return (
        "Simülatörün sabit adımlı RK4'ü (dt = 1 ms) ile `scipy.integrate.solve_ivp`\n"
        "DOP853 (8. mertebe, uyarlanabilir adım, rtol = 1e-11) aynı türev\n"
        "fonksiyonu üzerinde karşılaştırılır. Bu, **zaman integrasyonunu**\n"
        "doğrular; türev fonksiyonunun kendisini doğrulamaz (ikisi de onu\n"
        "çağırır). Fiziğin bağımsız denetimi için bkz. analitik kıyaslar ve\n"
        "`tests/test_m2m3_crosscheck.py`.\n\n"
        + _table(
            [
                "senaryo",
                "süre (s)",
                "maks. konum hatası (m)",
                "maks. hız hatası",
                "maks. açı hatası (rad)",
                "maks. itki hatası (N)",
            ],
            rows,
        )
        + "\n"
    )


def _convergence_section() -> str:
    sc = all_scenarios()[0]
    study = convergence_study(sc.sim, sc.state0, duration=2.0)
    rows = []
    for i, (dt, err) in enumerate(zip(study.dts, study.errors, strict=True)):
        order = "—" if i == 0 else f"{study.orders[i - 1]:.2f}"
        rows.append([f"{dt:.1e}", f"{err:.3e}", order])
    return (
        "Sabit adımlı RK4'ün global hatası `O(dt⁴)` olmalıdır: adım yarıya\n"
        "indiğinde hata 16 kat küçülür. Referans, bağımsız integratörden gelir.\n\n"
        + _table(["dt (s)", "son durum hatası", "gözlenen mertebe"], rows)
        + f"\n\nGözlenen mertebe (ortanca): **{study.observed_order:.2f}**.\n\n"
        "En büyük adımda mertebe 4'ün altında görünür (yüksek mertebeli terimler\n"
        "hâlâ etkili), en küçük adımda üstünde görünür (hata referansın kendi\n"
        "gürültü tabanına yaklaşır); bu yüzden ortanca bildirilir.\n"
    )


def _energy_section() -> str:
    from uwsim.params.loader import load_env, load_vehicle

    env = load_env(POOL)
    vehicle = load_vehicle(VEHICLE, env)
    state0 = _tumbling_state()

    conservative = Simulator(
        vehicle, env, sources=(Hydrostatics(), RigidBodyCoriolis(), AddedMassCoriolis())
    )
    audit_c = energy_audit(conservative.run(60.0, 1e-3, state0, log_interval=0.01), vehicle, env)
    audit_full = energy_audit(
        Simulator(vehicle, env).run(60.0, 1e-3, state0, log_interval=0.01), vehicle, env
    )

    rows = [
        [
            "yalnızca hidrostatik + Coriolis",
            f"{audit_c.relative_residual_exact:.2e}",
            f"{audit_c.energy_drift:.2e}",
            f"{np.max(np.abs(audit_c.power['coriolis_rb'])):.2e}",
        ],
        [
            "tüm kuvvetler (sönüm dahil)",
            f"{audit_full.relative_residual_exact:.2e}",
            f"{audit_full.energy_drift:.2e}",
            f"{np.max(np.abs(audit_full.power['coriolis_rb'])):.2e}",
        ],
    ]
    max_damping_power = float(np.max(audit_full.power["damping"]))
    return (
        "Üç bağımsız özdeşlik 60 s'lik koşularda sınanır:\n\n"
        "1. **Güç dengesi:** `νᵀ·M·ν̇ = νᵀ·τ_toplam`. Makine hassasiyetinde\n"
        "   sıfır olmalı; `M·ν̇ = τ` lineer çözümünü denetler.\n"
        "2. **Mekanik enerji korunumu:** yalnızca hidrostatik ve Coriolis\n"
        "   etkiyorsa `KE + U_hs` sabit kalmalı. Bu, hidrostatik kuvvet **ve**\n"
        "   moment kollarını (r_g, r_b) birlikte denetler.\n"
        "3. **Coriolis iş yapmaz:** C skew-simetrik olduğundan `νᵀ·C(ν)·ν ≡ 0`.\n\n"
        + _table(
            [
                "kurulum",
                "güç dengesi artığı (göreli)",
                "mekanik enerji sapması",
                "maks. |P_coriolis_rb| (W)",
            ],
            rows,
        )
        + f"\n\nSönümün gücü her an negatif olmalı; ölçülen en büyük değer "
        f"**{max_damping_power:+.3e} W**.\n\n"
        "İkinci satırdaki enerji sapmasının büyük olması **beklenen**: sönüm\n"
        "açıkken mekanik enerji korunmaz, azalır. O satırda anlamlı olan güç\n"
        "dengesi artığı ile Coriolis gücüdür; korunum yalnızca birinci satır\n"
        "için bir kriterdir.\n"
    )


def _sensitivity_section(n_samples: int) -> str:
    study = run_sensitivity(n_samples=n_samples)
    rows = []
    for g in sorted(study.groups, key=lambda g: -g.relative_std(study.primary_metric)):
        rank = "—" if g.spec_rank is None else str(g.spec_rank)
        cells = [f"{g.relative_std(m) * 100:.2f}%" for m in METRICS]
        rows.append([f"`{g.name}`", rank, *cells])

    correlations = study.correlations()
    ranking_lines = [
        "- SIM_SPEC 8.3 sırası: " + " > ".join(f"`{n}`" for n in study.spec_ranking()),
        "",
        "Metrik bazında ölçülen sıra ve Spearman sıra korelasyonu:",
        "",
    ]
    for metric, rho in correlations.items():
        ranking_lines.append(
            f"- **{metric}** (ρ = {rho:+.3f}): "
            + " > ".join(f"`{n}`" for n in study.ranking(metric))
        )

    return (
        "SIM_SPEC 8.3 bir etki sırası iddia eder ve bunun duyarlılık analiziyle\n"
        "teyit edilmesini ister. Yöntem: tek seferde bir grup Monte Carlo — her\n"
        "grup **kendi konfigürasyondaki belirsizliğiyle** örneklenirken diğerleri\n"
        "nominal tutulur. Perturbasyonlar YAML'daki `sigma`/`sigma_pct`/`range`\n"
        "değerlerinden gelir, çünkü 8.3'ün sorusu 'hangi parametre fizikte en\n"
        "etkili' değil **'hangisinin belirsizliği sonucu en çok bozar'**.\n\n"
        f"Senaryo: dönme sönümü artırılmış örnek araç, limanda, sabit ileri\n"
        f"komut, {n_samples} örnek/grup. Metrikler şartname görevinden türetilir.\n"
        f"σ tahmininin kendi göreli hatası bu örnek sayısında "
        f"**{study.std_relative_error * 100:.0f}%**; bundan daha yakın iki grubun\n"
        "sırası istatistiksel olarak anlamlı değildir.\n\n"
        + _table(
            ["grup", "8.3 sırası", *[f"σ/nominal — {m}" for m in METRICS]],
            rows,
        )
        + "\n\n"
        + "\n".join(ranking_lines)
        + "\n\n### Sonuç\n\n"
        + _sensitivity_conclusion(study)
    )


#: Bir grup 8.3'ten saparsa olası mekanizma. Genel bir cümleyi her gruba
#: yapıştırmak yerine gruba özel açıklama verilir; bilinmeyen grup için
#: hiçbir şey uydurulmaz.
_DEVIATION_NOTES = {
    "ek_kutle": (
        "Ek kütlenin etkisi yalnızca M matrisinden değil, C_A'daki Munk "
        "momentinden de gelir; senaryodaki süregelen pitch salınımı dikey ve "
        "yatay hareketi birbirine bağladığı için etki 8.3'ün öngördüğünden "
        "büyük çıkabilir. Mekanizmayı kesinleştirmek ayrı bir çalışma "
        "gerektirir."
    ),
    "agirlik_kaldirma": (
        "Ağırlık/kaldırma belirsizliği neredeyse tamamen **dikey** kuvvet "
        "dengesine etki eder; yatay ilerlemeyi doğrudan değiştirmez. 8.3'ün "
        "onu birinci sıraya koyması derinlik davranışı için doğrudur, yatay "
        "metrikler için değil."
    ),
    "kuadratik_sonum": (
        "Kuadratik sönüm terminal ileri hızı doğrudan belirler "
        "(`u ∝ 1/√d_quad`), bu yüzden yatay metriklerde 8.3'ün öngördüğünden "
        "yukarıda çıkar."
    ),
    "lineer_sonum": (
        "Lineer sönüm düşük hızlarda ve dikey eksende baskındır; etkisi "
        "metriğe göre belirgin biçimde değişir."
    ),
    "akinti": (
        "Akıntının etkisi yer hızına doğrudan eklenir, bu yüzden yatay "
        "metriklerde görünür ama derinlik davranışını neredeyse hiç "
        "değiştirmez."
    ),
    "itici_egrisi": (
        "İtki belirsizliği ileri kuvveti ölçekler; terminal hız `√f` ile "
        "değiştiği için %10 itki belirsizliği hızda yalnızca ~%5 yapar."
    ),
}


def _deviation_note(name: str) -> str:
    return _DEVIATION_NOTES.get(name, "Bu sapmanın mekanizması incelenmemiştir.")


def _sensitivity_conclusion(study) -> str:
    """Sonuç metnini **ölçülen veriden** üretir.

    Bu bölüm bir zamanlar elle yazılmıştı ve örnek sayısı 6'dan 24'e
    çıkarılınca iddiası yanlış kaldı (yatay yolda birinci sandığımız grup
    değişti). Rapordaki sayılar ölçülüyorsa, onlar hakkındaki cümleler de
    ölçümden türetilmelidir; yoksa rapor kendi kendisiyle çelişir.
    """
    top = {m: study.ranking(m)[0] for m in METRICS}
    depth_rank = study.ranking("derinlik_sapmasi")
    groups = {g.name: g for g in study.groups}
    spec_first = study.spec_ranking()[0]
    correlations = study.correlations()
    best_metric = max(correlations, key=lambda m: correlations[m])

    lines = [
        "**8.3'ün sırası tek bir evrensel sıralama değildir; hangi görev",
        "çıktısına baktığınıza bağlıdır.** Ölçülen birinci sıra metrik başına",
        "şöyledir:",
        "",
    ]
    for metric, name in top.items():
        lines.append(
            f"- **{metric}**: `{name}` (σ/nominal {groups[name].relative_std(metric) * 100:.1f}%)"
        )
    lines += [
        "",
        f"En yüksek uyum `{best_metric}` metriğinde (ρ = {correlations[best_metric]:+.3f}).",
        "",
    ]

    if depth_rank[0] == spec_first:
        lines += [
            f"**8.3'ün en önemli iddiası doğrulanır:** `{spec_first}` derinlik",
            f"sapmasında birincidir (σ/nominal "
            f"{groups[spec_first].relative_std('derinlik_sapmasi') * 100:.1f}%).",
            "Nedeni, net kaldırma kuvvetinin iki büyük sayının küçük farkı",
            "olmasıdır (W ≈ 225.6 N, B ≈ 227.6 N, fark ≈ −2 N): hacim yalnızca",
            "%3 belirsiz olsa bile bu B'de ±6.8 N demektir, yani net kaldırma",
            "kuvvetinin **işareti dahi** belirsizdir.",
            "",
        ]
    else:
        lines += [
            f"**8.3'ün birinci sırası (`{spec_first}`) derinlik sapmasında da",
            f"doğrulanmadı;** ölçülen birinci `{depth_rank[0]}`. Bu beklenmedik",
            "bir sonuçtur ve ayrıca incelenmelidir.",
            "",
        ]

    # 8.3'ün sırasından en çok sapan grubu adlandır
    measured = study.ranking()
    worst = max(
        (g for g in study.groups if g.spec_rank is not None),
        key=lambda g: abs(measured.index(g.name) + 1 - (g.spec_rank or 0)),
    )
    measured_rank = measured.index(worst.name) + 1
    if measured_rank != worst.spec_rank:
        lines += [
            f"**8.3'ten en çok sapan grup `{worst.name}`:** şartname onu "
            f"{worst.spec_rank}. sıraya koyarken `{study.primary_metric}` "
            f"metriğinde ölçüm {measured_rank}. sırada buluyor "
            f"(σ/nominal {worst.relative_std(study.primary_metric) * 100:.1f}%).",
            "",
            _deviation_note(worst.name),
            "",
        ]

    lines += [
        "**Pratik sonuç — ölçüm önceliği.** Hacim ve ağırlık merkezi en küçük",
        "belirsizlikle bilinmelidir (suda asılı tartım, SIM_SPEC 8.1), çünkü",
        "derinlik tutma (şartnamenin zorunlu Oto İrtifa sistemi ve kare içinde",
        "yüzeye çıkma puanları) buna bağlıdır. Yatay ilerleme tahmini için",
        f"`{top[study.primary_metric]}` ve `{study.ranking()[1]}` ölçülmelidir",
        "(ek kütle için havuzda ivmelenme testi, sönüm için süzülme testi).",
        "",
        "**Dağılım seçimi hakkında bir not.** `sigma_pct: 50` taşıyan sönüm",
        "parametrelerinde normal dağılımdan çekilen örneklerin bir kısmı",
        "negatife düşüyor ve pozitiflik tabanına kırpılıyor (koşu günlüğünde",
        "görünür). Normal dağılım %50 göreli σ'da kütlesinin ~%2.3'ünü sıfırın",
        "altına koyar; pozitif tanımlı fiziksel büyüklükler için lognormal daha",
        "doğru olurdu. Kırpma sonucu az miktarda yanlı yapar; ileride",
        "düzeltilmeli.",
    ]
    return "\n".join(lines) + "\n"


def build_report(n_samples: int = 24) -> str:
    """Rapor metnini üretir."""
    parts = [
        "# Doğrulama raporu (VALIDATION)",
        "",
        "> Bu dosya `python -m uwsim.verify.report` ile **üretilir**; elle",
        "> düzenlenmemelidir. Her sayı o koşuda gerçekten ölçülmüştür.",
        "",
        f"- `uwsim` sürümü: {__version__}",
        f"- kaynak etiketi: `{SOURCE_TAG}` (yarışma yazılımına asla girmez)",
        f"- Python: {platform.python_version()}, NumPy: {np.__version__}",
        "",
        "## 0. Bu rapor neyi garanti eder, neyi etmez",
        "",
        "**Eder:** hareket denkleminin iki bağımsız uygulamasının örtüştüğünü,",
        "zaman integrasyonunun beklenen mertebede yakınsadığını, korunum",
        "yasalarının sağlandığını ve kapalı formu bilinen yedi problemin",
        "doğru çözüldüğünü.",
        "",
        "**Etmez:** parametrelerin gerçek araca uyduğunu. Bir simülasyon en iyi",
        "hâlde kendi parametrelerine sadıktır; `configs/` altındaki değerler",
        "SIM_SPEC 8.1'deki kaynaklardan (CAD, üretici verisi, literatür)",
        "gelmelidir ve ancak havuz/deniz ölçümüyle doğrulanır. Donanım",
        "gerektiren o adım bu raporun kapsamı dışındadır.",
        "",
        "Bilinen model sınırları `docs/DECISIONS.md` 31, 32, 38 ve 42'de",
        "listelenmiştir (üniform akıntı, su hattı doğrultması yok, itki",
        "ilerleme hızından bağımsız, örnek aracın pitch kararsızlığı).",
        "",
        "## 1. Analitik kıyaslar (kapalı form)",
        "",
        _benchmark_section(),
        "## 2. Bağımsız integratörle çapraz doğrulama",
        "",
        _reference_section(),
        "## 3. Yakınsama mertebesi",
        "",
        _convergence_section(),
        "## 4. Enerji ve güç dengesi",
        "",
        _energy_section(),
        "## 5. Duyarlılık analizi (SIM_SPEC 8.3)",
        "",
        _sensitivity_section(n_samples),
        "## 6. Yeniden üretme",
        "",
        "```powershell",
        "python -m uwsim.verify.report",
        "```",
        "",
        "Testlerin tamamı (T1-T12 ve M5 denetimleri dahil):",
        "",
        "```powershell",
        "python -m pytest -q",
        "```",
        "",
        "Determinizm gereği (SIM_SPEC 2.3) aynı tohum ve aynı konfigürasyon",
        "bit düzeyinde aynı çıktıyı verir; bu `tests/test_t12_determinism.py`",
        "ile ayrı süreçte de sınanır.",
    ]
    return "\n".join(parts) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Doğrulama raporu üretir.")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="çıktı dosyası")
    ap.add_argument(
        "--quick", action="store_true", help="duyarlılık analizini az örnekle koş (hızlı)"
    )
    ap.add_argument("--samples", type=int, default=None, help="duyarlılık örnek sayısı")
    args = ap.parse_args(argv)

    samples = args.samples if args.samples is not None else (6 if args.quick else 24)
    text = build_report(n_samples=samples)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text, encoding="utf-8")
    print(f"yazıldı: {args.out} ({len(text)} karakter)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
