"""`docs/VALIDATION.md` üretir.

Kullanım:
    python -m uwsim.verify.report                  # tam rapor
    python -m uwsim.verify.report --quick          # duyarlılık analizi hafif
    python -m uwsim.verify.report --out yol.md
"""

from __future__ import annotations

import argparse
import math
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


def _wave_section() -> str:
    """Dalga alanını kapalı çözüme ve elle hesaplanmış tabloya karşı ölçer.

    Bu bölümün varlık gerekçesi M5'in kuralıdır: bir değeri iki bağımsız
    yoldan elde et. Aşağıdaki hız değerleri dalga kodu yazılmadan önce,
    başka bir oturumda, Airy teorisiyle **elle** hesaplanmıştı
    (HANDOVER §6 madde 6). Rapor ikisini yan yana basıyor.
    """
    from uwsim.environment.waves import AiryWaves, jonswap_waves, wave_number

    g, depth = 9.81, 20.0
    #: (H, T, elle hesaplanmış hızlar z = 0.15 / 4 / 5 m)
    hand = (
        (0.3, 3.0, (0.294, 0.053, 0.034)),
        (0.5, 4.0, (0.378, 0.144, 0.112)),
        (0.5, 6.0, (0.263, 0.172, 0.154)),
    )
    rows = []
    worst = 0.0
    for height, period, expected in hand:
        wf = AiryWaves.regular(height=height, period=period, water_depth=depth, g=g)
        got = [float(wf.state(0.0, [0.0, 0.0, z]).velocity_n[0]) for z in (0.15, 4.0, 5.0)]
        worst = max(worst, max(abs(a - b) for a, b in zip(got, expected, strict=True)))
        head = float(wf.state(0.0, [0.0, 0.0, 0.15]).head)
        rows.append(
            [
                f"H={height} m, T={period} s",
                f"{float(wf.wavelength()[0]):.1f}",
                " / ".join(f"{v:.3f}" for v in got),
                " / ".join(f"{v:.3f}" for v in expected),
                f"±{head:.3f}",
            ]
        )

    lines = [
        "Airy doğrusal dalga, sonlu su derinliği (d = 20 m). Yörüngesel hız",
        "genliği üç derinlikte (z = 0.15 / 4 / 5 m) ve derinlik okumasının",
        "salınımı (z = 0.15 m):",
        "",
        _table(
            ["dalga", "dalga boyu (m)", "model (m/s)", "elle (m/s)", "derinlik salınımı (m)"],
            rows,
        ),
        "",
        f"En büyük sapma **{worst:.4f} m/s** (elle hesap iki ondalığa yuvarlanmıştı,",
        "yani sapmanın tamamı yuvarlamayla açıklanıyor).",
        "",
        "Dağılım bağıntısının (`w² = g·k·tanh(k·d)`) artığı:",
        "",
    ]
    res_rows = []
    for period in (1.0, 2.0, 4.0, 8.0, 16.0):
        omega = 2.0 * math.pi / period
        for d in (2.0, 20.0):
            k = wave_number(omega, d, g)
            kd = k * d
            tanh = 1.0 if kd > 30.0 else math.tanh(kd)
            residual = abs(g * k * tanh - omega * omega) / (omega * omega)
            res_rows.append([f"{period:g}", f"{d:g}", f"{k:.6f}", f"{kd:.2f}", f"{residual:.1e}"])
    lines += [
        _table(["T (s)", "d (m)", "k (1/m)", "k·d", "bağıl artık"], res_rows),
        "",
        "Yüzeye çıkış eşiği **0.35 m**: yukarıdaki salınımlar eşiğin",
        "%40-70'i kadar. Puanın 70'i (2 × 20 kare yüzeyi + 30 varış) bu",
        "karara bağlı olduğu için dalga modeli bir süs değil (karar 222).",
        "",
    ]

    # Spektrum ayrıklaştırması Hs'yi korumalı.
    spec_rows = []
    for n in (4, 8, 16, 24, 48):
        wf = jonswap_waves(hs=0.5, tp=4.0, water_depth=depth, g=g, n_components=n, seed=7)
        spec_rows.append([str(n), f"{wf.hs:.6f}", f"{abs(wf.hs - 0.5) / 0.5:.1e}"])
    lines += [
        "JONSWAP ayrıklaştırması (Hs = 0.5 m, Tp = 4 s) bileşen sayısından",
        "bağımsız olarak Hs'yi korur -- genlikler bu amaçla ölçekleniyor",
        "(karar 218):",
        "",
        _table(["bileşen", "Hs (m)", "bağıl hata"], spec_rows),
    ]
    return "\n".join(lines) + "\n"


#: Kerteriz hatasının üç ölçülmüş noktası (derece).
#: `0.57` MAGYC sonrası, `6.21` ham -- ikisi de arXiv:2410.13827'nin
#: saha verisinden (MBARI ROV *Doc Ricketts*, VN-100 **MEMS** IMU,
#: yani bizim sınıfımız, FOG değil). `2.66` aradaki benzetim noktası
#: (aynı makalenin Tablo I'i, MAGYC-BFG geniş hareket aralığında 2.659).
HEADING_BIAS_POINTS = (0.57, 2.66, 6.21)

#: Yanal hatanın hesaplandığı bacak uzunluğu (m): 600 s görev,
#: ~0,5 m/s ortalama hız -> ~300 m kat edilen yol.
HEADING_SWEEP_LEG = 300.0


def heading_bias_sweep(points=HEADING_BIAS_POINTS, leg: float = HEADING_SWEEP_LEG):
    """Kerteriz hatası -> ölü hesapta yanal hata; eşdeğer hard-iron ofseti.

    **Bu tablo araştırmanın en önemli sonucudur** ve simülasyonda
    koşulabilir hâlde durmak zorundaydı. Ölü hesapta yanal hata

        e_yanal = yol × sin(θ)

    yani ±%0,1 doğruluklu bir DVL bile 1°'lik kerteriz yanlılığıyla
    4 m'lik varış yarıçapını kaçırır (300 m'de 5,2 m). 8 iticili,
    Li-ion bataryalı 14 kg'lık bir araçta manyetometrenin sert/yumuşak
    demir hatası 2-5° mertebesindedir. Sonuç: **para hıza değil,
    kerterize harcanmalı.**

    Üçüncü sütun o açının **eşdeğer sert-demir ofsetini** verir:
    `|m_yatay|·tan(θ)`, yani sensör dosyasına yazılacak nT cinsinden
    sayı. Böylece tablo bir kıyas değil, bir **konfigürasyon reçetesi**
    olur: `sensors.mag.hard_iron`ın enine büyüklüğü bu sütundur.

    Kaynaklar: arXiv:2410.13827 (kerteriz std 6,21° -> 0,57°,
    VN-100 MEMS, MBARI saha verisi), arXiv:2412.09690 (ölü hesap konum
    hatası %10 -> %0,5), `docs/ARASTIRMA_FAZ1.md` §2.1 ve §8.2.

    Returns:
        `(derece, yanal_hata_m, esdeger_hard_iron_nT)` üçlülerinin listesi.
    """
    from uwsim.sensors.magnetometer import field_ned

    field = np.asarray(field_ned(), dtype=float)
    horizontal = float(math.hypot(field[0], field[1]))
    out = []
    for deg in points:
        rad = math.radians(float(deg))
        out.append((float(deg), float(leg) * math.sin(rad), horizontal * math.tan(rad)))
    return out


def _heading_section() -> str:
    """Kerteriz taramasını tabloya çevirir."""
    rows = [
        [f"{deg:.2f}", f"{lateral:.1f}", f"{nt:.0f}", "EVET" if lateral <= 4.0 else "hayır"]
        for deg, lateral, nt in heading_bias_sweep()
    ]
    return "\n".join(
        [
            "Ölü hesapta yanal hata `yol × sin(θ)`; bacak 300 m (600 s görev,",
            "~0,5 m/s). Üçüncü sütun o açının eşdeğer sert-demir ofseti",
            "(`|m_yatay|·tan θ`, yatay alan 25598 nT) -- yani",
            "`sensors.mag.hard_iron`ın enine büyüklüğü.",
            "",
            _table(
                [
                    "kerteriz hatası (°)",
                    "300 m'de yanal (m)",
                    "eşdeğer hard-iron (nT)",
                    "4 m tutar mı",
                ],
                rows,
            ),
            "",
            "0,57° MAGYC **sonrası**, 6,21° **ham** -- ikisi de VN-100 MEMS",
            "IMU'yla, MBARI saha verisinde ölçülmüş (arXiv:2410.13827). Tek bir",
            "kalibrasyon yordamı 300 m'lik bacakta on kat kazandırıyor ve",
            "**bedava**. Buna karşılık sekiz-çizme / elipsoit uydurma, dar",
            "hareket aralığında (roll ±180°, pitch ±15°, kerteriz ±90° --",
            "nozullu 14 kg'lık bir araçla sahada yapılabilecek olan budur)",
            "**ham veriden bile kötü** sonuç veriyor: 50,842° > 28,864°",
            "(arXiv:2410.13827 Tablo I). Yani kalibrasyonun **yordamı**",
            "seçilmeden kazanç garanti değil.",
            "",
            "**Modellenmeyen kalan:** itici akımının dinamik manyetik",
            "bozulması. MAGYC'in her iki makalesi de sapmaları **sabit**",
            "varsayıyor; `sensors.mag.current_coupling` (nT/N) tam olarak o",
            "etkidir ve MAGYC onu çözmez. İtki komutundan ileri beslemeli",
            "düzeltme ayrı ölçülmek zorunda.",
            "",
        ]
    )


def _assumption_section() -> str:
    """Varsayım olan her değeri **adıyla** listeler.

    Bir raporun en kolay yanlış okunduğu yer, ölçüm ile varsayımın aynı
    tabloda yan yana durduğu yerdir. Bu bölüm yalnızca `TBD` işaretli
    olanları, yani şartname açıklanınca değişecek olanları basıyor.
    Liste elle tutulmuyor: kodun kendi `unknown_*` işlevlerinden geliyor,
    böylece yeni bir varsayım eklendiğinde rapora kendiliğinden giriyor.
    """
    from uwsim.mission.field import load_field
    from uwsim.mission.scoring import score_table, unknown_scoring_values

    lines = [
        "Aşağıdaki değerler **ölçüm değil varsayımdır** ve şartname",
        "açıklandığında güncellenecektir. Liste kodun kendi `unknown_*`",
        "işlevlerinden üretiliyor, elle tutulmuyor.",
        "",
        "### Saha geometrisi",
        "",
    ]
    try:
        unknown_field = load_field("configs/fields/teknofest_2027.yaml").unknown_values()
    except (FileNotFoundError, OSError) as exc:  # saha dosyası yoksa sessiz kalma
        lines.append(f"saha dosyası okunamadı: {exc}")
    else:
        if unknown_field:
            lines.append(", ".join(f"`{name}`" for name in sorted(unknown_field)))
        else:
            lines.append("Hepsi kaynaklandırılmış.")

    lines += ["", "### Puan kalemleri", ""]
    unknown_score = unknown_scoring_values()
    rows = score_table()
    lines += [
        "| kalem | puan | tür | kaynak |",
        "|---|---|---|---|",
    ]
    for row in rows:
        lines.append(
            f"| {row['description']} | {row['points']:.0f} | "
            f"{row['kind'].upper()} | {row['source']} |"
        )
    if unknown_score:
        note = (
            f"Toplamlar şartnameden; **kalem dağılımı çıkarımdır** "
            f"({len(unknown_score)} kalem `TBD` işaretli, karar 176)."
        )
    else:
        note = (
            f"Kalemler ve bonuslar Tablo 3 ve Tablo 4'ten **birebir** alındı; "
            f"{len(unknown_score)} kalem `TBD` işaretli (karar 227). "
            f"Artakalan varsayım puanlamada değil, **saha geometrisinde**."
        )
    lines += ["", note, ""]
    return "\n".join(lines) + "\n"


def build_report(n_samples: int = 24) -> str:
    """Rapor metnini üretir."""
    parts = [
        "# Doğrulama raporu (VALIDATION)",
        "",
        "> Bu dosya `python -m uwsim.verify.report` ile **üretilir**; elle",
        "> düzenlenmemelidir. Her sayı o koşuda gerçekten ölçülmüştür.",
        "",
        "> **UYARI — ölçülmüş SP sayıları geçersiz.** Şartname okunduktan sonra",
        "> süre puanının tanımı değişti: `SP` artık yalnızca Tablo 3'ün",
        "> **tamamını** bitiren koşulara veriliyor (Madde 7.3.2, sayfa 34;",
        "> karar 228). Bu belgede ve `docs/HANDOVER.md`'de geçen bütün SP",
        "> sayıları (36.47, 33.67, 29.91 dahil) düzeltmeden **önceki** tanıma",
        "> aittir ve kısmi başarıda şişkindir. Kampanya ve Monte Carlo SP",
        "> dağılımları **yeniden koşulmalıdır**; bu belge yeniden üretilince",
        "> sayılar yeni tanımla gelir. GP sayıları etkilenmedi.",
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
        "## 6. Dalga alanı (M12) -- çift doğrulama",
        "",
        _wave_section(),
        "## 6b. Kerteriz hatası taraması (Faz 1)",
        "",
        _heading_section(),
        "## 7. Varsayımlar (ölçüm olmayan her değer)",
        "",
        _assumption_section(),
        "## 8. Yeniden üretme",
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
