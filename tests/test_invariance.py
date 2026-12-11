"""Değişmezlik (invaryans) testleri — referanssız bağımsız denetim.

Buradaki testler bir referans çözüme ya da kapalı forma ihtiyaç duymaz.
Fiziğin **yapısal** özelliklerini sınarlar: aynı problemi döndürüp
öteleyince ya da zamanda tersine çevirince sonucun nasıl değişmesi
gerektiğini. Bu yüzden hem türev fonksiyonunu hem integrasyonu hem de
çerçeve dönüşümlerini birlikte denetlerler ve bir hata hemen görünür.

1. **Sapma (yaw) kovaryansı.** Bütün problemi NED z ekseni etrafında ψ
   kadar döndürmek (başlangıç yönelimi *ve* akıntı), yörüngeyi aynı
   miktarda döndürmeli ve **gövde çerçevesindeki hızları hiç
   değiştirmemeli**. Yerçekimi ve kaldırma NED z boyunca olduğu için bu
   dönüşüm fiziği değiştirmez. R(q)'nun her yerde tutarlı kullanıldığını
   sınar.
2. **Yatay öteleme değişmezliği.** x, y kaydırmak hiçbir şeyi
   değiştirmemeli (derinlik değiştirmez). Modelin x, y'ye hiç bağlı
   olmadığını sabitler.
3. **Zaman tersinirliği.** Sönüm kapatıldığında hareket denklemi zamanda
   tersinirdir: `ν → −ν` dönüşümü altında `M·ν̇ = −C(ν)·ν + τ_hs(q)`
   aynı kalır (C, ν'de doğrusaldır). Sonuç durumdan hızları ters çevirip
   aynı süre kadar daha koşmak başlangıca dönmeli. Bu, kuvvet zincirinin
   ve integratörün tamamını referanssız denetler.
4. **Sönümle tersinirlik bozulmalı.** 3'ün boş bir test olmadığının
   kanıtı: sönüm açıkken geri dönüş tutmaz.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.frames import quat_from_euler, quat_multiply
from uwsim.core.simulator import (
    AddedMassCoriolis,
    CurrentAcceleration,
    Hydrostatics,
    RigidBodyCoriolis,
    Simulator,
)
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.verify.reference import quaternion_angle

DT = 1e-3
DURATION = 8.0
#: Tersinirlik için sönümsüz kuvvet kümesi (akıntı terimi dahil).
CONSERVATIVE = (Hydrostatics(), RigidBodyCoriolis(), AddedMassCoriolis(), CurrentAcceleration())


def _setup(tmp_path, current="[0.0, 0.0, 0.0]", neutral=False):
    tmp_path.mkdir(parents=True, exist_ok=True)
    env = load_env(write_env(tmp_path, rho=1000.0, current=current))
    volume = 0.023 if neutral else 0.024
    vehicle = load_vehicle(
        write_vehicle(
            tmp_path,
            volume=volume,
            r_g="[0.01, -0.02, 0.03]",
            d_lin="[4.0, 6.0, 8.0, 0.1, 0.12, 0.09]",
        ),
        env,
    )
    return vehicle, env


def _start(roll=0.2, pitch=-0.15, yaw=0.0, depth=5.0):
    return State.from_euler(
        [0.0, 0.0, depth], roll, pitch, yaw, nu=np.array([0.7, -0.3, 0.25, 0.12, -0.1, 0.18])
    )


def _rz(psi: float) -> np.ndarray:
    c, s = np.cos(psi), np.sin(psi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


# --- 1. sapma kovaryansı ------------------------------------------------------


@pytest.mark.parametrize("psi", [0.3, 1.0, -2.2, np.pi])
def test_yaw_covariance_without_current(tmp_path, psi):
    vehicle, env = _setup(tmp_path)
    sim = Simulator(vehicle, env)

    plain = sim.run(DURATION, DT, _start(), log_interval=0.1)
    rotated = sim.run(DURATION, DT, _start(yaw=psi), log_interval=0.1)

    # Gövde hızları hiç değişmemeli
    np.testing.assert_allclose(rotated.nu, plain.nu, rtol=0, atol=1e-9)
    # Konum Rz(ψ) kadar dönmüş olmalı
    np.testing.assert_allclose(rotated.p_n, plain.p_n @ _rz(psi).T, rtol=0, atol=1e-8)
    # Yönelim: q_rot = qz(ψ) ⊗ q
    expected = np.array([quat_multiply(quat_from_euler(0, 0, psi), q) for q in plain.q])
    assert np.max(quaternion_angle(rotated.q, expected)) < 1e-9


@pytest.mark.parametrize("psi", [0.4, -1.3])
def test_yaw_covariance_with_the_current_rotated_too(tmp_path, psi):
    """Akıntı da döndürülürse kovaryans akıntılı durumda da geçerli olmalı."""
    speed = 0.3
    plain_vehicle, plain_env = _setup(tmp_path / "a", current=f"[{speed}, 0.0, 0.0]")
    rot = _rz(psi) @ np.array([speed, 0.0, 0.0])
    # NumPy skalerinin repr'i geçerli YAML değil; açıkça float olarak yaz.
    rot_vehicle, rot_env = _setup(
        tmp_path / "b",
        current="[{:.17g}, {:.17g}, {:.17g}]".format(*(float(v) for v in rot)),
    )

    plain = Simulator(plain_vehicle, plain_env).run(DURATION, DT, _start(), log_interval=0.1)
    rotated = Simulator(rot_vehicle, rot_env).run(DURATION, DT, _start(yaw=psi), log_interval=0.1)

    np.testing.assert_allclose(rotated.nu, plain.nu, rtol=0, atol=1e-9)
    np.testing.assert_allclose(rotated.p_n, plain.p_n @ _rz(psi).T, rtol=0, atol=1e-8)


def test_yaw_covariance_fails_if_only_the_vehicle_is_rotated(tmp_path):
    """Boş test olmadığının kanıtı: akıntı döndürülmezse kovaryans bozulur."""
    vehicle, env = _setup(tmp_path, current="[0.3, 0.0, 0.0]")
    sim = Simulator(vehicle, env)
    plain = sim.run(DURATION, DT, _start(), log_interval=0.5)
    rotated = sim.run(DURATION, DT, _start(yaw=1.0), log_interval=0.5)
    assert np.max(np.abs(rotated.nu - plain.nu)) > 1e-3


# --- 2. yatay öteleme değişmezliği -------------------------------------------


def test_horizontal_translation_invariance(tmp_path):
    vehicle, env = _setup(tmp_path)
    sim = Simulator(vehicle, env)
    shift = np.array([123.0, -456.0, 0.0])

    plain = sim.run(DURATION, DT, _start(), log_interval=0.1)
    start = _start()
    moved = sim.run(DURATION, DT, State(start.p_n + shift, start.q, start.nu), log_interval=0.1)

    np.testing.assert_allclose(moved.nu, plain.nu, rtol=0, atol=0.0)
    np.testing.assert_allclose(moved.q, plain.q, rtol=0, atol=0.0)
    np.testing.assert_allclose(moved.p_n - shift, plain.p_n, rtol=0, atol=1e-10)


def test_depth_is_not_translation_invariant_when_a_table_is_attached(tmp_path):
    """Derinlik gerçekten fark etmeli: batmış hacim tablosu ona bağlıdır."""
    from tests.conftest import write_box_table

    table = write_box_table(tmp_path, 0.6, 0.4, 0.2)
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(
        write_vehicle(tmp_path, volume=0.048, submerged_table=f'"{table.as_posix()}"'), env
    )
    sim = Simulator(vehicle, env)
    shallow = sim.run(2.0, DT, State.rest(depth=0.0), log_interval=1.0)
    deep = sim.run(2.0, DT, State.rest(depth=2.0), log_interval=1.0)
    assert abs(shallow.nu[-1, 2] - deep.nu[-1, 2]) > 1e-3


# --- 3. zaman tersinirliği ----------------------------------------------------


def _reverse(state: State) -> State:
    """Aynı konum ve yönelim, ters hızlar."""
    return State(state.p_n.copy(), state.q.copy(), -state.nu)


def test_time_reversal_returns_to_the_start(tmp_path):
    """Sönümsüz sistemde ileri koş, hızları ters çevir, aynı süre koş -> başa dön."""
    vehicle, env = _setup(tmp_path, neutral=True)
    sim = Simulator(vehicle, env, sources=CONSERVATIVE)

    start = _start()
    forward = sim.run(DURATION, DT, start, log_interval=DURATION)
    back = sim.run(DURATION, DT, _reverse(forward.final_state), log_interval=DURATION)

    np.testing.assert_allclose(back.p_n[-1], start.p_n, rtol=0, atol=1e-7)
    np.testing.assert_allclose(back.nu[-1], -start.nu, rtol=0, atol=1e-8)
    assert quaternion_angle(back.q[-1], start.q)[0] < 1e-8


def test_time_reversal_with_current_needs_the_current_reversed_too(tmp_path):
    """Akıntı tercihli bir yön tanımlar: zamanı tersine çevirmek akıntıyı da
    tersine çevirmeyi gerektirir.

    Türetme: `ν_r = ν − [v_c_b; 0]`. Yalnızca `ν → −ν` yapılırsa
    `ν_r' = −ν − [v_c_b; 0]` olur, ama tersinirlik için `ν_r' = −ν_r
    = −ν + [v_c_b; 0]` gerekir. İkisi ancak `v_c = 0` ise eşittir. Akıntı
    da ters çevrilirse eşitlik sağlanır ve ayrıca
    `a_c' = [S(−ω)·(−v_c_b); 0] = a_c` olur, ki `M_A·a_c` teriminin
    değişmemesi gerektiği için bu da doğrudur.

    Bu test akıntının denklemlere tam olarak bir akış yönü gibi girdiğini
    doğrular; M3'ün tam formunun yapısal bir özelliğidir.
    """
    speed = np.array([0.25, -0.1, 0.0])
    fwd_vehicle, fwd_env = _setup(
        tmp_path / "fwd",
        current="[{:.17g}, {:.17g}, {:.17g}]".format(*speed),
        neutral=True,
    )
    rev_vehicle, rev_env = _setup(
        tmp_path / "rev",
        current="[{:.17g}, {:.17g}, {:.17g}]".format(*(-speed)),
        neutral=True,
    )

    start = _start()
    forward = Simulator(fwd_vehicle, fwd_env, sources=CONSERVATIVE).run(
        DURATION, DT, start, log_interval=DURATION
    )
    back = Simulator(rev_vehicle, rev_env, sources=CONSERVATIVE).run(
        DURATION, DT, _reverse(forward.final_state), log_interval=DURATION
    )

    np.testing.assert_allclose(back.p_n[-1], start.p_n, rtol=0, atol=1e-7)
    np.testing.assert_allclose(back.nu[-1], -start.nu, rtol=0, atol=1e-8)
    assert quaternion_angle(back.q[-1], start.q)[0] < 1e-8

    # Akıntı ters çevrilmezse tutmaz: testin boş olmadığının kanıtı
    wrong = Simulator(fwd_vehicle, fwd_env, sources=CONSERVATIVE).run(
        DURATION, DT, _reverse(forward.final_state), log_interval=DURATION
    )
    assert np.linalg.norm(wrong.p_n[-1] - start.p_n) > 0.01


def test_time_reversal_breaks_with_damping(tmp_path):
    """3'ün boş olmadığının kanıtı: sönüm enerjiyi aldığı için geri dönüş tutmaz."""
    vehicle, env = _setup(tmp_path, neutral=True)
    sim = Simulator(vehicle, env)  # sönüm dahil

    start = _start()
    forward = sim.run(DURATION, DT, start, log_interval=DURATION)
    back = sim.run(DURATION, DT, _reverse(forward.final_state), log_interval=DURATION)
    assert np.linalg.norm(back.p_n[-1] - start.p_n) > 0.01


def test_time_reversal_conserves_energy_both_ways(tmp_path):
    """Gidiş ve dönüşte mekanik enerji aynı kalmalı."""
    from uwsim.verify.energy import hydrostatic_potential, kinetic_energy

    vehicle, env = _setup(tmp_path, neutral=True)
    sim = Simulator(vehicle, env, sources=CONSERVATIVE)
    start = _start()

    def energy(state):
        return kinetic_energy(state.nu, vehicle.m_total) + hydrostatic_potential(
            state.p_n, state.q, vehicle, env
        )

    forward = sim.run(DURATION, DT, start, log_interval=DURATION)
    back = sim.run(DURATION, DT, _reverse(forward.final_state), log_interval=DURATION)

    e0 = energy(start)
    assert energy(forward.final_state) == pytest.approx(e0, abs=1e-9)
    assert energy(back.final_state) == pytest.approx(e0, abs=1e-9)


# --- 4. diğer yapısal özellikler ---------------------------------------------


def test_zero_initial_state_stays_at_rest_when_exactly_neutral(tmp_path):
    """Nötr, dik ve hareketsiz -> hiçbir şey olmamalı (r_b = r_g olduğunda)."""
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(
        write_vehicle(tmp_path, volume=23.0 / 1000.0, bg=0.0, r_g="[0, 0, 0]"), env
    )
    result = Simulator(vehicle, env).run(10.0, DT, State.rest(depth=5.0), log_interval=1.0)
    np.testing.assert_allclose(result.nu, 0.0, atol=1e-12)
    np.testing.assert_allclose(result.p_n[:, 2], 5.0, atol=1e-12)


def test_doubling_the_time_step_does_not_change_the_answer_materially(tmp_path):
    """Çözüm adım boyundan bağımsız olmalı (yakınsamışsa)."""
    vehicle, env = _setup(tmp_path)
    sim = Simulator(vehicle, env)
    fine = sim.run(DURATION, 5e-4, _start(), log_interval=DURATION)
    coarse = sim.run(DURATION, 1e-3, _start(), log_interval=DURATION)
    np.testing.assert_allclose(coarse.p_n[-1], fine.p_n[-1], rtol=0, atol=1e-8)
    np.testing.assert_allclose(coarse.nu[-1], fine.nu[-1], rtol=0, atol=1e-8)
