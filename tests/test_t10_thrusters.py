"""T10 — İtici geometrisi ve itki modeli (SIM_SPEC Bölüm 9, 4.7).

Kurulum: örnek 4 yatay vektörel itici, saf ileri komut.
Beklenen: sapma (yaw) momenti ve yanal kuvvet ≈ 0.

Ek olarak itki eğrisi interpolasyonu, birinci derece gecikme ve sözde-ters
yardımcısı burada doğrulanır.
"""

from __future__ import annotations

import numpy as np
import pytest

from tests.conftest import write_env
from uwsim.core.simulator import Simulator, Thrusters
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.thrusters import (
    NEUTRAL_PWM,
    ThrustCurve,
    ThrusterBank,
    achievable_wrench,
    allocation_matrix,
    pseudo_inverse,
)

DT = 1e-3
EXAMPLE_VEHICLE = "configs/vehicles/example_auv.yaml"
VOLTAGE = 16.0
#: 4 yatay itici tam ileri, 4 dikey itici nötr.
FORWARD_PWM = np.array([1700.0] * 4 + [NEUTRAL_PWM] * 4)


@pytest.fixture
def example(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(EXAMPLE_VEHICLE, env)
    return vehicle, env, ThrusterBank.from_vehicle(vehicle)


# --- T10 kabul kriteri --------------------------------------------------------


def test_pure_forward_command_produces_no_sway_and_no_yaw(example):
    """T10 kabul kriteri."""
    vehicle, env, bank = example
    f = bank.commanded_thrust(FORWARD_PWM, VOLTAGE)
    tau = bank.wrench(f)

    assert tau[0] > 0.0, "ileri kuvvet pozitif olmalı"
    assert tau[1] == pytest.approx(0.0, abs=1e-12), f"yanal kuvvet {tau[1]:.3e} N"
    assert tau[5] == pytest.approx(0.0, abs=1e-12), f"sapma momenti {tau[5]:.3e} N*m"


def test_forward_command_produces_no_roll_or_pitch_either(example):
    _, _, bank = example
    tau = bank.wrench(bank.commanded_thrust(FORWARD_PWM, VOLTAGE))
    np.testing.assert_allclose(tau[2:5], 0.0, atol=1e-12)


def test_forward_thrust_magnitude_matches_hand_computation(example):
    """4 itici × 23 N × cos(45°) = 65.05 N."""
    _, _, bank = example
    tau = bank.wrench(bank.commanded_thrust(FORWARD_PWM, VOLTAGE))
    assert tau[0] == pytest.approx(4 * 23.0 * 0.7071067811865475, rel=1e-9)


def test_vertical_command_produces_pure_heave(example):
    _, _, bank = example
    pwm = np.array([NEUTRAL_PWM] * 4 + [1700.0] * 4)
    tau = bank.wrench(bank.commanded_thrust(pwm, VOLTAGE))
    assert tau[2] > 0.0
    np.testing.assert_allclose(tau[[0, 1, 3, 4, 5]], 0.0, atol=1e-12)


def test_differential_horizontal_thrust_produces_pure_yaw(example):
    """İşaret kontrolü: f = [+,−,+,−] saf sapma momenti vermeli.

    İtki eğrisi ileri/geri simetrik olmadığı için (1700 -> +23 N ama
    1300 -> −18.5 N) bu kontrol doğrudan newton komutuyla yapılır; sınanan
    şey yerleşimin geometrisidir.
    """
    _, _, bank = example
    direct = ThrusterBank(b_thr=bank.b_thr)  # curve=None -> komut newton
    f = np.array([10.0, -10.0, 10.0, -10.0, 0.0, 0.0, 0.0, 0.0])
    tau = direct.wrench(direct.commanded_thrust(f, 0.0))

    assert abs(tau[5]) > 1.0, "sapma momenti oluşmalı"
    np.testing.assert_allclose(tau[0:5], 0.0, atol=1e-12)


def test_neutral_command_produces_no_wrench(example):
    _, _, bank = example
    tau = bank.wrench(bank.commanded_thrust(np.full(8, NEUTRAL_PWM), VOLTAGE))
    np.testing.assert_allclose(tau, 0.0, atol=1e-15)


# --- itki eğrisi --------------------------------------------------------------


def test_thrust_curve_hits_tabulated_points_exactly(example):
    _, _, bank = example
    curve = bank.curve
    for i, v in enumerate(curve.voltage):
        for j, pwm in enumerate(curve.pwm):
            assert curve(pwm, v) == pytest.approx(curve.thrust[i, j], abs=1e-12)


def test_thrust_curve_interpolates_linearly_between_voltages(example):
    _, _, bank = example
    curve = bank.curve
    mid = 0.5 * (curve.voltage[0] + curve.voltage[1])
    expected = 0.5 * (curve.thrust[0] + curve.thrust[1])
    np.testing.assert_allclose(curve(curve.pwm, mid), expected, atol=1e-12)


def test_thrust_curve_clamps_outside_the_table(example):
    """Ölçülmemiş bölgede ekstrapolasyon yapılmaz, uç değere kırpılır."""
    _, _, bank = example
    curve = bank.curve
    assert curve(500.0, VOLTAGE) == pytest.approx(curve.thrust[-1, 0])
    assert curve(3000.0, VOLTAGE) == pytest.approx(curve.thrust[-1, -1])
    assert curve(1700.0, 1.0) == pytest.approx(curve(1700.0, curve.voltage[0]))
    assert curve(1700.0, 99.0) == pytest.approx(curve(1700.0, curve.voltage[-1]))


def test_thrust_curve_deadband_gives_zero(example):
    _, _, bank = example
    for pwm in (1475.0, 1490.0, 1500.0, 1510.0, 1525.0):
        assert bank.curve(pwm, VOLTAGE) == pytest.approx(0.0, abs=1e-12)


def test_reverse_command_gives_negative_thrust(example):
    _, _, bank = example
    assert bank.curve(1100.0, VOLTAGE) < 0.0
    assert abs(bank.curve(1100.0, VOLTAGE)) < bank.curve(1900.0, VOLTAGE), (
        "iki yönlü itici geri yönde daha az itki verir"
    )


def test_lower_voltage_gives_less_thrust(example):
    _, _, bank = example
    assert bank.curve(1900.0, 12.0) < bank.curve(1900.0, 16.0)


def test_thrust_curve_rejects_inconsistent_table():
    with pytest.raises(ValueError, match="thrust biçimi"):
        ThrustCurve(voltage=[12.0, 16.0], pwm=[1100.0, 1900.0], thrust=np.zeros((2, 3)))
    with pytest.raises(ValueError, match="kesin artan"):
        ThrustCurve(voltage=[16.0, 12.0], pwm=[1100.0, 1900.0], thrust=np.zeros((2, 2)))


def test_single_voltage_table_is_allowed():
    curve = ThrustCurve(voltage=[16.0], pwm=[1100.0, 1500.0, 1900.0], thrust=[[-10.0, 0.0, 20.0]])
    assert curve(1900.0, 12.0) == pytest.approx(20.0)
    assert curve(1300.0, 16.0) == pytest.approx(-5.0)


# --- birinci derece gecikme ---------------------------------------------------


def test_lag_step_response_matches_exponential(example):
    """ḟ = (f_cmd − f)/T -> f(t) = f_∞·(1 − e^{−t/T})."""
    vehicle, env, bank = example
    sim = Simulator(vehicle, env, thrusters=bank, command=FORWARD_PWM, voltage=VOLTAGE)
    res = sim.run(duration=1.0, dt=DT, state0=State.rest(depth=5.0), log_interval=DT)

    tau_const = bank.time_constant[0]
    f_inf = bank.commanded_thrust(FORWARD_PWM, VOLTAGE)[0]
    expected = f_inf * (1.0 - np.exp(-res.t / tau_const))
    np.testing.assert_allclose(res.f_thr[:, 0], expected, rtol=1e-6, atol=1e-9)


def test_lag_reaches_63_percent_at_one_time_constant(example):
    vehicle, env, bank = example
    sim = Simulator(vehicle, env, thrusters=bank, command=FORWARD_PWM, voltage=VOLTAGE)
    res = sim.run(duration=1.0, dt=DT, state0=State.rest(depth=5.0), log_interval=DT)
    i = int(np.searchsorted(res.t, bank.time_constant[0]))
    f_inf = bank.commanded_thrust(FORWARD_PWM, VOLTAGE)[0]
    assert res.f_thr[i, 0] / f_inf == pytest.approx(1.0 - np.exp(-1.0), rel=1e-4)


def test_zero_time_constant_applies_the_command_immediately(example):
    _, _, bank = example
    fast = ThrusterBank(b_thr=bank.b_thr, curve=bank.curve, time_constant=np.zeros(8))
    np.testing.assert_array_equal(fast.lag_derivative(np.zeros(8), np.ones(8)), np.zeros(8))


def test_thrust_settles_to_the_commanded_value(example):
    vehicle, env, bank = example
    sim = Simulator(vehicle, env, thrusters=bank, command=FORWARD_PWM, voltage=VOLTAGE)
    res = sim.run(duration=5.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.1)
    np.testing.assert_allclose(
        res.f_thr[-1], bank.commanded_thrust(FORWARD_PWM, VOLTAGE), rtol=1e-9
    )


def test_time_varying_command_is_followed(example):
    """Komut çağrılabilir olabilir: 2. saniyede ileri komut verilsin."""
    vehicle, env, bank = example

    def command(t, state):
        return FORWARD_PWM if t >= 2.0 else np.full(8, NEUTRAL_PWM)

    sim = Simulator(vehicle, env, thrusters=bank, command=command, voltage=VOLTAGE)
    res = sim.run(duration=5.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.05)
    before = res.f_thr[int(np.searchsorted(res.t, 1.9)), 0]
    after = res.f_thr[-1, 0]
    assert abs(before) < 1e-9 and after == pytest.approx(23.0, rel=1e-6)


# --- dağıtım matrisi ve sözde-ters -------------------------------------------


def test_allocation_matrix_single_thruster():
    b = allocation_matrix([[1.0, 0.0, 0.0]], [[0.0, 0.0, 1.0]])
    np.testing.assert_allclose(b[:, 0], [0, 0, 1, 0, -1, 0])


def test_pseudo_inverse_recovers_feasible_wrenches(example):
    _, _, bank = example
    rng = np.random.default_rng(3)
    for _ in range(100):
        f = rng.normal(0, 10, bank.n)
        tau = bank.wrench(f)
        np.testing.assert_allclose(bank.wrench(pseudo_inverse(bank.b_thr) @ tau), tau, atol=1e-9)


def test_eight_thruster_layout_is_fully_actuated(example):
    """Örnek yerleşim 6 serbestliğin tamamını üretebilir (rank(B_thr) = 6).

    4 yatay vektörel itici (X, Y, N) ve 4 dikey itici (Z, K, M) için üçer
    bağımsız satır verir; 8 itici − 6 serbestlik = 2 boyutlu boş uzay kalır,
    yani aynı τ'yu üreten sonsuz çok itki dağılımı vardır.
    """
    _, _, bank = example
    assert np.linalg.matrix_rank(bank.b_thr) == 6
    assert bank.n - np.linalg.matrix_rank(bank.b_thr) == 2

    rng = np.random.default_rng(11)
    for _ in range(50):
        wanted = rng.normal(0, 5, 6)
        np.testing.assert_allclose(achievable_wrench(bank.b_thr, wanted), wanted, atol=1e-9)


def test_underactuated_layout_reports_the_unreachable_component():
    """Tahrik yetersizse `achievable_wrench` ulaşılamayan bileşeni gösterir.

    Tek bir dikey itici yalnızca Z ve ona bağlı momentleri verir; istenen
    saf yaw momentinin tamamı ulaşılamazdır.
    """
    b = allocation_matrix([[0.0, 0.0, 0.0]], [[0.0, 0.0, 1.0]])
    wanted = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 5.0])
    got = achievable_wrench(b, wanted)
    np.testing.assert_allclose(got, 0.0, atol=1e-12)
    assert np.linalg.norm(got - wanted) == pytest.approx(5.0)


def test_thrusters_source_rejects_mismatched_state(example):
    vehicle, env, bank = example
    src = Thrusters(bank)
    with pytest.raises(ValueError, match="itici"):
        src.wrench(0.0, State.rest(depth=1.0, n_thrusters=3), vehicle, env)


# --- Munk momenti (C_A'nın fiziksel sonucu) ----------------------------------


def test_munk_moment_matches_closed_form(example):
    """C_A'dan çıkan Munk momenti: M = (A_w − A_u)·u·w.

    Bu, itici senaryosunda örnek aracın pitch'te kararsızlaşmasının nedeni;
    fiziğin doğru kurulduğunu kapalı formla doğruluyoruz.
    """
    vehicle, env, _ = example
    a_u, a_w = vehicle.added_mass_diag[0], vehicle.added_mass_diag[2]
    u, w = 1.2, 0.4
    state = State(np.zeros(3), np.array([1.0, 0, 0, 0]), np.array([u, 0.0, w, 0.0, 0.0, 0.0]))

    from uwsim.core.simulator import AddedMassCoriolis

    tau = AddedMassCoriolis().wrench(0.0, state, vehicle, env)
    assert tau[4] == pytest.approx((a_w - a_u) * u * w, rel=1e-12)
    np.testing.assert_allclose(tau[[0, 1, 2, 3, 5]], 0.0, atol=1e-12)


def test_munk_moment_is_destabilising(example):
    """İşaret: pozitif u ve w'de moment pitch'i artırır (A_w > A_u olduğundan)."""
    vehicle, _, _ = example
    assert vehicle.added_mass_diag[2] > vehicle.added_mass_diag[0]


# --- çıktı: itici sütunları --------------------------------------------------


def test_csv_carries_the_thrust_columns_in_the_right_order(tmp_path, example):
    """Sütun başlıkları ile veri sütunlarının hizalandığını doğrular.

    `write_csv` durum vektörünü bir blok olarak yazar; `columns()` ise
    başlıkları `durum + itici + ivme + kuvvetler` sırasında üretir. İkisi
    kayarsa dosya sessizce yanlış olur, bu yüzden adlandırılmış sütun
    üzerinden karşılaştırılır.
    """
    from uwsim.io.logger import read_csv, write_run

    vehicle, env, bank = example
    sim = Simulator(vehicle, env, thrusters=bank, command=FORWARD_PWM, voltage=VOLTAGE)
    result = sim.run(duration=2.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.1)

    csv_path, _ = write_run(tmp_path / "thr.csv", result, vehicle, env)
    header, data = read_csv(csv_path)

    assert header.count("f_h_fl") == 1
    for i, name in enumerate(bank.names):
        np.testing.assert_array_equal(data[:, header.index(f"f_{name}")], result.f_thr[:, i])
    # İtici bloğunun hemen öncesi ve sonrası da kaymamalı
    np.testing.assert_array_equal(data[:, header.index("r")], result.nu[:, 5])
    np.testing.assert_array_equal(data[:, header.index("du")], result.nu_dot[:, 0])
    np.testing.assert_array_equal(
        data[:, header.index("tau_thrusters_X")], result.forces["thrusters"][:, 0]
    )


def test_metadata_lists_the_thrusters(tmp_path, example):
    import json

    from uwsim.io.logger import write_run

    vehicle, env, bank = example
    sim = Simulator(vehicle, env, thrusters=bank, command=FORWARD_PWM, voltage=VOLTAGE)
    result = sim.run(duration=0.5, dt=DT, state0=State.rest(depth=5.0), log_interval=0.1)
    _, meta_path = write_run(tmp_path / "thr.csv", result, vehicle, env)

    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    assert meta["thrusters"] == list(bank.names)
    assert "thrusters" in meta["force_sources"]
    assert meta["source"] == "sim"


def test_thruster_run_is_bitwise_reproducible(tmp_path, example):
    from uwsim.io.logger import write_run

    vehicle, env, bank = example
    paths = []
    for label in ("a", "b"):
        sim = Simulator(vehicle, env, thrusters=bank, command=FORWARD_PWM, voltage=VOLTAGE)
        result = sim.run(duration=1.0, dt=DT, state0=State.rest(depth=5.0), log_interval=0.05)
        paths.append(write_run(tmp_path / f"{label}.csv", result, vehicle, env)[0])
    assert paths[0].read_bytes() == paths[1].read_bytes()
