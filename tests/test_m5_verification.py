"""M5 — doğrulama altyapısının kendi testleri.

Buradaki testler iki iş yapar:

1. **Doğrulama araçlarının kendisini sınar.** Bir ölçüm aracı sessizce
   yanlış ölçerse işe yaramaz; `quaternion_angle`'ın küçük açılarda
   hassasiyetini kaybetmesi ve yakınsama çalışmasının farklı anları
   karşılaştırması gerçekten yaşanmış iki kusurdur ve burada sabitlenmiştir.
2. **Simülasyonun doğruluğunu çift doğrulamayla garantiler:** analitik
   kıyaslar, bağımsız integratör, yakınsama mertebesi ve korunum yasaları.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from uwsim.core.frames import quat_from_euler, quat_multiply, rotation_matrix
from uwsim.core.simulator import (
    AddedMassCoriolis,
    Damping,
    Hydrostatics,
    RigidBodyCoriolis,
    Simulator,
)
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.verify import benchmarks as bench
from uwsim.verify.convergence import convergence_study
from uwsim.verify.energy import (
    energy_audit,
    hydrostatic_potential,
    kinetic_energy,
    power_by_source,
)
from uwsim.verify.reference import compare_with_reference, quaternion_angle, solve_reference
from uwsim.verify.scenarios import POOL, VEHICLE, _tumbling_state, all_scenarios

pytest.importorskip("scipy")


# --------------------------------------------------------------------------- #
# 1. Analitik kıyaslar (kapalı form) — türev fonksiyonunun bağımsız denetimi
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("fn", bench.ALL_BENCHMARKS, ids=lambda f: f.__name__)
def test_analytic_benchmark_passes(tmp_path, fn):
    result = fn(tmp_path)
    assert result.passed, str(result)


def test_torque_free_precession_is_sensitive_to_a_sign_error(tmp_path):
    """Presesyon kıyasının gerçekten C'yi sınadığını gösterir.

    Coriolis terimi kapatılırsa (dış moment yok, C yok) ω sabit kalır ve
    presesyon hiç olmaz; kıyas bunu yakalamalı. Bu, kıyasın boş
    (her zaman geçen) olmadığının kanıtıdır.
    """
    i1, i3, a_p, a_r = 0.60, 0.95, 0.12, 0.10
    vehicle, env = bench.build(
        tmp_path, inertia=(i1, i1, i3), added_mass=f"[6, 6, 15, {a_p}, {a_p}, {a_r}]"
    )
    state0 = State(
        np.array([0.0, 0.0, 5.0]),
        np.array([1.0, 0, 0, 0]),
        np.array([0.0, 0.0, 0.0, 0.5, 0.0, 3.0]),
    )
    # Coriolis olmadan: ω sabit, presesyon yok
    res = Simulator(vehicle, env, sources=()).run(10.0, 1e-3, state0, log_interval=0.5)
    np.testing.assert_allclose(res.nu[-1, 3:6], state0.nu[3:6], atol=1e-12)

    # Coriolis ile: (ω₁, ω₂) döner, büyüklüğü korunur
    res2 = Simulator(vehicle, env, sources=(RigidBodyCoriolis(), AddedMassCoriolis())).run(
        10.0, 1e-3, state0, log_interval=0.5
    )
    assert abs(res2.nu[-1, 3] - 0.5) > 0.1, "presesyon gözlenmeli"
    assert np.linalg.norm(res2.nu[-1, 3:5]) == pytest.approx(0.5, rel=1e-6)
    assert res2.nu[-1, 5] == pytest.approx(3.0, rel=1e-9), "ω₃ sabit kalmalı"


# --------------------------------------------------------------------------- #
# 2. Bağımsız integratörle çapraz doğrulama
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("scenario", all_scenarios(), ids=lambda s: s.name)
def test_rk4_matches_independent_integrator(scenario):
    """RK4 (dt = 1 ms) ile DOP853 (rtol = 1e-11) aynı yörüngeyi vermeli."""
    cmp = compare_with_reference(
        scenario.sim, scenario.state0, duration=scenario.duration, dt=1e-3, log_interval=0.05
    )
    assert cmp.max_position_error < 1e-6, cmp.summary()
    assert cmp.max_velocity_error < 1e-6, cmp.summary()
    assert cmp.max_angle_error < 1e-6, cmp.summary()
    assert cmp.max_thrust_error < 1e-9, cmp.summary()


def test_reference_preserves_the_quaternion_norm():
    """Türev analitik olarak normu korur; referans integratörde de korunmalı."""
    sc = all_scenarios()[0]
    _, x, _ = solve_reference(sc.sim, sc.state0, 2.0, normalize=False)
    norms = np.linalg.norm(x[:, 3:7], axis=1)
    assert np.max(np.abs(norms - 1.0)) < 1e-8


def test_reference_errors_grow_with_a_coarser_step():
    """Kaba adımda hata büyümeli; aksi halde karşılaştırma bir şey ölçmüyor."""
    sc = all_scenarios()[0]
    fine = compare_with_reference(sc.sim, sc.state0, 2.0, dt=1e-3, log_interval=0.1)
    coarse = compare_with_reference(sc.sim, sc.state0, 2.0, dt=2e-2, log_interval=0.1)
    assert coarse.max_position_error > 10.0 * fine.max_position_error


# --------------------------------------------------------------------------- #
# 3. Yakınsama mertebesi
# --------------------------------------------------------------------------- #


@pytest.mark.slow
def test_observed_convergence_order_is_four():
    sc = all_scenarios()[0]
    study = convergence_study(sc.sim, sc.state0, duration=2.0)
    assert 3.5 <= study.observed_order <= 4.6, study.summary()
    assert np.all(np.diff(study.errors) < 0), "hata adım küçüldükçe azalmalı"


def test_convergence_rejects_steps_that_do_not_divide_the_duration():
    """Yaşanmış kusur: dt süreyi bölmezse koşu erken biter ve iki farklı
    ana ait durumlar karşılaştırılır; mertebe sessizce ~2 çıkar."""
    sc = all_scenarios()[0]
    with pytest.raises(ValueError, match="tam bölmeli"):
        convergence_study(sc.sim, sc.state0, duration=2.0, dts=(3.2e-2, 1.6e-2))


def test_run_warns_when_duration_is_not_a_multiple_of_dt(caplog):
    sc = all_scenarios()[0]
    with caplog.at_level("WARNING"):
        result = sc.sim.run(duration=1.0, dt=0.03, state0=sc.state0, log_interval=1.0)
    assert "tam bölünmüyor" in caplog.text
    assert result.t[-1] == pytest.approx(33 * 0.03)


# --------------------------------------------------------------------------- #
# 4. quaternion_angle: ölçüm aracının kendi hassasiyeti
# --------------------------------------------------------------------------- #


@pytest.mark.parametrize("angle", [1e-12, 1e-10, 1e-8, 1e-6, 1e-3, 0.5, 2.0, 3.0])
def test_quaternion_angle_is_accurate_at_every_scale(angle):
    """Yaşanmış kusur: `2·arccos(|a·b|)` küçük açılarda ~2e-8'in altını
    ölçemez ve sonra tam sıfıra düşer; atan2 formülü hassasiyeti korur."""
    axis = np.array([0.3, -0.5, 0.81])
    axis = axis / np.linalg.norm(axis)
    a = quat_from_euler(0.2, -0.3, 0.7)
    delta = np.concatenate([[math.cos(angle / 2)], math.sin(angle / 2) * axis])
    b = quat_multiply(a, delta)
    assert quaternion_angle(a, b)[0] == pytest.approx(angle, rel=1e-6)


def test_quaternion_angle_treats_q_and_minus_q_as_equal():
    a = quat_from_euler(0.2, -0.3, 0.7)
    assert quaternion_angle(a, -a)[0] == pytest.approx(0.0, abs=1e-15)


def test_quaternion_angle_matches_rotation_matrix_trace():
    """Bağımsız kontrol: `cos θ = (tr(RᵀR') − 1)/2`."""
    rng = np.random.default_rng(5)
    for _ in range(50):
        qs = rng.normal(0, 1, (2, 4))
        qs /= np.linalg.norm(qs, axis=1, keepdims=True)
        r_rel = rotation_matrix(qs[0]).T @ rotation_matrix(qs[1])
        expected = math.acos(np.clip((np.trace(r_rel) - 1.0) / 2.0, -1.0, 1.0))
        assert quaternion_angle(qs[0], qs[1])[0] == pytest.approx(expected, abs=1e-7)


# --------------------------------------------------------------------------- #
# 5. Enerji ve güç dengesi
# --------------------------------------------------------------------------- #


@pytest.fixture(scope="module")
def pool_setup():
    env = load_env(POOL)
    return load_vehicle(VEHICLE, env), env


@pytest.fixture(scope="module")
def conservative_audit(pool_setup):
    vehicle, env = pool_setup
    sim = Simulator(
        vehicle, env, sources=(Hydrostatics(), RigidBodyCoriolis(), AddedMassCoriolis())
    )
    result = sim.run(60.0, 1e-3, _tumbling_state(), log_interval=0.01)
    return energy_audit(result, vehicle, env)


@pytest.mark.slow
def test_power_balance_is_exact(conservative_audit):
    """νᵀ·M·ν̇ = νᵀ·τ makine hassasiyetinde sağlanmalı."""
    assert conservative_audit.relative_residual_exact < 1e-12


@pytest.mark.slow
def test_mechanical_energy_is_conserved(conservative_audit):
    """Yalnızca hidrostatik + Coriolis -> KE + U_hs sabit."""
    assert conservative_audit.energy_drift < 1e-8, conservative_audit.summary()


@pytest.mark.slow
def test_rigid_body_coriolis_does_no_work(conservative_audit):
    """C skew-simetrik: νᵀ·C(ν)·ν ≡ 0."""
    assert np.max(np.abs(conservative_audit.power["coriolis_rb"])) < 1e-12


@pytest.mark.slow
def test_added_mass_coriolis_does_no_work_without_current(conservative_audit):
    """Akıntı yokken ν_r = ν, dolayısıyla C_A da iş yapmaz."""
    assert np.max(np.abs(conservative_audit.power["coriolis_added"])) < 1e-12


def test_damping_only_removes_energy(pool_setup):
    vehicle, env = pool_setup
    result = Simulator(vehicle, env).run(30.0, 1e-3, _tumbling_state(), log_interval=0.05)
    audit = energy_audit(result, vehicle, env)
    assert np.max(audit.power["damping"]) <= 0.0
    assert np.min(audit.power["damping"]) < -1e-3, "sönüm gerçekten iş yapıyor olmalı"


def test_numeric_power_residual_shrinks_with_finer_logging(pool_setup):
    """Sayısal türevli artık `log_interval²` ile küçülmeli (merkezi fark)."""
    vehicle, env = pool_setup
    sim = Simulator(
        vehicle, env, sources=(Hydrostatics(), RigidBodyCoriolis(), AddedMassCoriolis())
    )
    coarse = energy_audit(sim.run(10.0, 1e-3, _tumbling_state(), log_interval=0.04), vehicle, env)
    fine = energy_audit(sim.run(10.0, 1e-3, _tumbling_state(), log_interval=0.01), vehicle, env)
    assert fine.relative_residual < 0.3 * coarse.relative_residual


def test_power_balance_residual_is_the_constraint_power_when_a_dof_is_locked(pool_setup):
    """Serbestlik maskesi varken artık sıfır **olmamalı** ve bu hata değildir.

    Kilitli serbestlikte ν̇ sıfırlanır ama ν sıfır olmayabilir; farkı
    kapatan kısıt kuvveti iş yapar. Ölçülen: tam 6-DOF'ta 1.5e-16,
    heave kilitliyken ~1 (kısıt gücü). Bu testin varlığı, ileride biri
    maskeli bir koşuda enerji denetimi görüp "bozulmuş" sanmasın diye.
    """
    from uwsim.core.simulator import HEAVE_ONLY

    vehicle, env = pool_setup
    free = energy_audit(
        Simulator(vehicle, env).run(5.0, 1e-3, _tumbling_state(), log_interval=0.05),
        vehicle,
        env,
    )
    locked = energy_audit(
        Simulator(vehicle, env, dof_mask=HEAVE_ONLY).run(
            5.0, 1e-3, _tumbling_state(), log_interval=0.05
        ),
        vehicle,
        env,
    )
    assert free.relative_residual_exact < 1e-12
    assert locked.relative_residual_exact > 1e-3


def test_hydrostatic_potential_matches_the_restoring_moment(pool_setup):
    """U_hs'nin yalpa açısına göre türevi doğrultma momenti olmalı.

    `τ_K = −B·BG·sin φ`, dolayısıyla `dU/dφ = +B·BG·sin φ`.
    """
    vehicle, env = pool_setup
    b = vehicle.buoyancy(env.rho, env.g)
    bg = -float(vehicle.r_b[2])
    phi, h = 0.3, 1e-6
    up = hydrostatic_potential([0, 0, 5.0], quat_from_euler(phi + h, 0, 0), vehicle, env)
    down = hydrostatic_potential([0, 0, 5.0], quat_from_euler(phi - h, 0, 0), vehicle, env)
    assert (up - down) / (2 * h) == pytest.approx(b * bg * math.sin(phi), rel=1e-6)


def test_hydrostatic_potential_rejects_a_submerged_table(tmp_path):
    from tests.conftest import write_box_table, write_env, write_vehicle

    table = write_box_table(tmp_path, 0.6, 0.4, 0.2)
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(
        write_vehicle(tmp_path, volume=0.048, submerged_table=f'"{table.as_posix()}"'), env
    )
    with pytest.raises(ValueError, match="batmış hacim tablosu"):
        hydrostatic_potential([0, 0, 0.0], [1.0, 0, 0, 0], vehicle, env)


def test_kinetic_energy_matches_the_quadratic_form(pool_setup):
    vehicle, _ = pool_setup
    rng = np.random.default_rng(2)
    for _ in range(50):
        nu = rng.normal(0, 1.5, 6)
        assert kinetic_energy(nu, vehicle.m_total) == pytest.approx(
            0.5 * nu @ vehicle.m_total @ nu, rel=1e-14
        )


def test_power_by_source_sums_to_total(pool_setup):
    vehicle, env = pool_setup
    result = Simulator(vehicle, env).run(5.0, 1e-3, _tumbling_state(), log_interval=0.1)
    power = power_by_source(result)
    total = sum(v for k, v in power.items() if k != "TOTAL")
    np.testing.assert_allclose(total, power["TOTAL"], rtol=1e-12, atol=1e-12)


def test_energy_audit_needs_enough_samples(pool_setup):
    vehicle, env = pool_setup
    result = Simulator(vehicle, env).run(1.0, 1e-3, _tumbling_state(), log_interval=1.0)
    with pytest.raises(ValueError, match="en az üç kayıt"):
        energy_audit(result, vehicle, env)


# --------------------------------------------------------------------------- #
# 6. Duyarlılık analizi
# --------------------------------------------------------------------------- #


#: Testlerde kısa senaryo: 6 s @ dt=8 ms (süreyi tam böler).
#: Gruplar arası etki farkları mertebe mertebe olduğu için sıralama kısa
#: koşuda da aynı çıkar; rapor tam süreyle koşar.
FAST = {"duration": 6.0, "dt": 8e-3}

#: Sıralama iddiasını sınamak için yeten iki grup: 8.3'ün birinci sırası ve
#: ona en yakın rakip. Tüm grupları koşmak gerekmediği için maliyet 3.5 kat
#: düşer, iddia aynı kalır.
PAIR = ("agirlik_kaldirma", "kuadratik_sonum")


def test_sensitivity_is_deterministic_for_a_given_seed():
    from uwsim.verify.sensitivity import run_sensitivity

    a = run_sensitivity(n_samples=2, seed=123, **FAST)
    b = run_sensitivity(n_samples=2, seed=123, **FAST)
    for ga, gb in zip(a.groups, b.groups, strict=True):
        for metric in ga.metrics:
            np.testing.assert_array_equal(ga.metrics[metric], gb.metrics[metric])


def test_sensitivity_groups_actually_change_the_outcome():
    """Koruma testi: bir grup hiç etki etmiyorsa örnekleme yolu kırılmış olur."""
    from uwsim.verify.sensitivity import run_sensitivity

    study = run_sensitivity(n_samples=3, seed=7, **FAST)
    for group in study.groups:
        assert group.std("yol") > 0.0, f"{group.name} hiçbir şeyi değiştirmedi"


def test_sensitivity_ranking_covers_every_spec_group():
    from uwsim.verify.sensitivity import SPEC_ORDER, run_sensitivity

    study = run_sensitivity(n_samples=2, seed=9, **FAST)
    expected = {k for k, v in SPEC_ORDER.items() if v is not None}
    assert set(study.ranking()) == expected
    assert set(study.spec_ranking()) == expected


@pytest.mark.slow
def test_weight_buoyancy_dominates_depth_over_a_mission_horizon():
    """SIM_SPEC 8.3'ün en önemli iddiası: ağırlık/kaldırma birinci sırada.

    Görev ufkunda (30 s) derinlik sapmasında bu açıkça doğrulanır. Nedeni
    net kaldırma kuvvetinin iki büyük sayının küçük farkı olmasıdır
    (W ≈ 225.6 N, B ≈ 227.6 N, fark ≈ −2 N): hacimdeki %3 belirsizlik B'de
    ±6.8 N demektir, yani net kuvvetin **işareti** bile belirsizdir.
    """
    from uwsim.verify.sensitivity import run_sensitivity

    # 12 örnekte σ tahmininin kendi göreli hatası %21; iki grup arasındaki
    # ~2 kat fark bu payla güvenilir. 4 örnekte (%58) sıra kararsızdı.
    study = run_sensitivity(n_samples=12, seed=31, groups=PAIR)
    ranking = study.ranking("derinlik_sapmasi")
    assert ranking[0] == "agirlik_kaldirma", f"ölçülen sıra: {ranking}"
    # Etkisi ikinciden belirgin biçimde büyük olmalı, sıra tesadüf olmasın
    groups = {g.name: g for g in study.groups}
    first = groups[ranking[0]].relative_std("derinlik_sapmasi")
    second = groups[ranking[1]].relative_std("derinlik_sapmasi")
    assert first > 1.5 * second, f"{first:.3f} vs {second:.3f}"


@pytest.mark.slow
def test_weight_buoyancy_dominates_depth_at_both_horizons():
    """Sonuç zaman ufkuna bağlı **değildir**; bu bir düzeltmedir.

    İlk ölçümde 3-4 örnekle koşulduğunda kısa ufukta (6 s) sıralama
    tersine dönüyor gibi görünmüş ve bu "zaman ufku bağımlılığı" diye
    yorumlanmıştı. 8 örnekle tekrar edildiğinde her iki ufukta da
    ağırlık/kaldırma birinci çıktı: gözlenen fark **örnekleme
    gürültüsüydü**. σ tahmininin kendi göreli hatası 3 örnekte %50,
    4 örnekte %58'dir; bu payla sıralama okunamaz.

    Bu test o düzeltmeyi sabitler: iddia her iki ufukta da geçerlidir.
    """
    from uwsim.verify.sensitivity import run_sensitivity

    for kwargs in ({"duration": 6.0, "dt": 8e-3}, {}):
        study = run_sensitivity(n_samples=8, seed=31, groups=PAIR, **kwargs)
        ranking = study.ranking("derinlik_sapmasi")
        assert ranking[0] == "agirlik_kaldirma", (
            f"{study.duration:g} s ufkunda ölçülen sıra: {ranking}"
        )


@pytest.mark.slow
def test_quadratic_damping_dominates_horizontal_progress():
    """Metrik bağımlılığının öteki yarısı: yatay yolda sıra tersine döner.

    Dikey kuvvet dengesi yatay ilerlemeyi pek etkilemez; ileri hızı
    belirleyen kuadratik sönümdür. Bu, 8.3'ün sırasının tek bir evrensel
    sıralama olmadığının asıl kanıtıdır (zaman ufku değil, metrik).
    """
    from uwsim.verify.sensitivity import run_sensitivity

    study = run_sensitivity(n_samples=8, seed=31, groups=PAIR)
    assert study.ranking("yol")[0] == "kuadratik_sonum"
    assert study.ranking("derinlik_sapmasi")[0] == "agirlik_kaldirma"


# --------------------------------------------------------------------------- #
# 7. Senaryolar ve rapor
# --------------------------------------------------------------------------- #


def test_every_scenario_builds_and_runs():
    for sc in all_scenarios():
        result = sc.sim.run(0.5, 1e-3, sc.state0, log_interval=0.1)
        assert np.all(np.isfinite(result.states))
        assert result.t[-1] == pytest.approx(0.5)


def test_thruster_scenario_carries_the_thrust_block():
    scenario = next(s for s in all_scenarios() if s.name == "iticili")
    result = scenario.sim.run(1.0, 1e-3, scenario.state0, log_interval=0.1)
    assert result.f_thr.shape[1] == 8
    assert result.f_thr[-1, 0] > 0.0


def test_report_builds_without_running_the_slow_sections():
    from uwsim.verify.report import _table

    assert _table(["a", "b"], [["1", "2"]]).count("|") == 9


def test_the_report_lists_every_assumption():
    """Rapor, ölçüm olmayan her değeri **adıyla** basar.

    Bir raporun en kolay yanlış okunduğu yer, ölçüm ile varsayımın aynı
    tabloda yan yana durduğu yerdir. Bu bölüm elle tutulmuyor: kodun
    `unknown_*` işlevlerinden üretiliyor, böylece yeni bir varsayım
    eklendiğinde rapora kendiliğinden giriyor. Test o bağı sınıyor --
    bölüm sabit bir metne dönerse burası yakalar.
    """
    from uwsim.mission.field import load_field
    from uwsim.mission.scoring import SCORE_ITEMS, unknown_scoring_values
    from uwsim.verify.report import _assumption_section

    text = _assumption_section()
    for name in load_field("configs/fields/teknofest_2027.yaml").unknown_values():
        assert f"`{name}`" in text, f"saha varsayımı {name} raporda yok"
    for item in SCORE_ITEMS:
        assert item.description in text, f"puan kalemi {item.key} raporda yok"
    assert str(len(unknown_scoring_values())) in text
    assert "varsayımdır" in text


def test_command_without_a_thruster_bank_is_rejected(tmp_path):
    """Sessizce yok sayılmasın: `command=` verilip `thrusters=` unutulursa
    komut hiçbir şey yapmazdı ve bu fark edilmezdi."""
    vehicle, env = bench.build(tmp_path)
    with pytest.raises(ValueError, match="thrusters=None"):
        Simulator(vehicle, env, command=np.full(8, 1700.0))
    with pytest.raises(ValueError, match="thrusters=None"):
        Simulator(vehicle, env, voltage=16.0)


def test_damping_source_only_is_enough_for_terminal_velocity(tmp_path):
    """Kıyas kurulumlarının gerçekten istenen kuvvetleri içerdiğini doğrular."""
    vehicle, env = bench.build(tmp_path, d_heave=84.0)
    sim = Simulator(vehicle, env, sources=(Damping(),))
    assert [s.name for s in sim.sources] == ["damping"]
