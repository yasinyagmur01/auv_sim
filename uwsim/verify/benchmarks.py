"""Kapalı formu bilinen referans problemler.

`reference.py` zaman integrasyonunu doğrular ama türev fonksiyonunu
doğrulamaz (iki yol da aynı `derivative`i çağırır). Buradaki kıyaslar o
boşluğu kapatır: her biri simülatörden **tamamen bağımsız**, elle türetilmiş
bir kapalı forma karşı ölçülür.

Kıyaslar ve neyi denetledikleri:

======================================  =========================================
kıyas                                   denetlediği
======================================  =========================================
`terminal_velocity`                     hidrostatik + kuadratik/lineer sönüm
`linear_drag_relaxation`                M⁻¹ ve lineer sönüm, kapalı üstel form
`quadratic_drag_decay`                  yalnızca kuadratik sönüm, kapalı form
`roll_pendulum_period`                  hidrostatik moment kolu + atalet + A
`constant_body_rate`                    kuaterniyon kinematiği (eksen-açı)
`torque_free_precession`                C_RB ve C_A'nın dönme bloğu (Euler denk.)
`current_drift`                         akıntının tam formu, ν_r
======================================  =========================================

`torque_free_precession` en değerli olanıdır: dış moment sıfırken eksenel
simetrik bir cismin presesyon hızı `Ω = ω₃·(J₃ − J₁)/J₁` kapalı formuyla
bilinir ve bu yalnızca Coriolis-merkezkaç teriminden doğar. Yanlış bir C
matrisi enerjiyi koruyabilir, açısal momentumu bile koruyabilir, ama
presesyon hızını tutturamaz.
"""

from __future__ import annotations

import math
import tempfile
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from uwsim.core.simulator import (
    HEAVE_ONLY,
    AddedMassCoriolis,
    Damping,
    Hydrostatics,
    RigidBodyCoriolis,
    Simulator,
)
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle

DT = 1e-3


@dataclass(frozen=True)
class Benchmark:
    """Tek bir kıyasın sonucu.

    Attributes:
        name: Kıyas adı.
        quantity: Ölçülen niceliğin adı ve birimi.
        measured: Simülasyondan ölçülen değer.
        expected: Kapalı formdan beklenen değer.
        tolerance: Kabul edilen bağıl hata.
        detail: Kapalı formun kendisi (rapora yazılır).
    """

    name: str
    quantity: str
    measured: float
    expected: float
    tolerance: float
    detail: str = ""

    @property
    def relative_error(self) -> float:
        scale = max(abs(self.expected), 1e-30)
        return abs(self.measured - self.expected) / scale

    @property
    def passed(self) -> bool:
        return self.relative_error <= self.tolerance

    def __str__(self) -> str:
        mark = "GEÇTİ" if self.passed else "GEÇMEDİ"
        return (
            f"[{mark}] {self.name}: {self.quantity} "
            f"ölçülen {self.measured:.6g}, beklenen {self.expected:.6g}, "
            f"bağıl hata {self.relative_error:.3e} (tolerans {self.tolerance:.0e})"
        )


# --------------------------------------------------------------------------- #
# Minimal konfigürasyon üreticileri (test fikstürlerinden bağımsız)
# --------------------------------------------------------------------------- #

_ENV = """\
name: {name}
rho:       {{value: {rho}, unit: kg/m^3, source: "kıyas"}}
g:         {{value: 9.81, unit: m/s^2, source: "kıyas"}}
current_n: {{value: {current}, unit: m/s, source: "kıyas"}}
seabed:    {{flat_depth: {{value: 100.0, unit: m, source: "kıyas"}}}}
"""

_VEHICLE = """\
name: {name}
inertia_about: origin
mass:    {{value: {mass}, unit: kg, source: "kıyas"}}
inertia: {{value: [[{i1},0,0],[0,{i2},0],[0,0,{i3}]], unit: kg*m^2, source: "kıyas"}}
r_g:     {{value: {r_g}, unit: m, source: "kıyas"}}
volume:  {{value: {volume}, unit: m^3, source: "kıyas"}}
r_b:     {{value: {r_b}, unit: m, source: "kıyas"}}
added_mass_diag:
  {{value: {added_mass}, unit: dimensionless, source: "kıyas"}}
damping:
  linear_diag: {{value: {d_lin}, unit: dimensionless, source: "kıyas"}}
  quadratic:
    surge: {{value: {d_surge}, unit: dimensionless, source: "kıyas"}}
    sway:  {{value: 0.0, unit: dimensionless, source: "kıyas"}}
    heave: {{value: {d_heave}, unit: dimensionless, source: "kıyas"}}
    roll_pitch_yaw: {{value: {d_rpy}, unit: dimensionless, source: "kıyas"}}
submerged_table: null
thrusters:
  units:
    - {{name: v1, position: [0, 0, 0], direction: [0, 0, 1]}}
"""


def _write(directory: Path, name: str, text: str) -> Path:
    path = directory / name
    path.write_text(text, encoding="utf-8")
    return path


def build(
    directory: Path,
    *,
    mass: float = 23.0,
    volume: float = 0.023,  # ρ=1000'de tam nötr
    inertia: tuple[float, float, float] = (0.45, 0.80, 0.85),
    r_g: str = "[0, 0, 0]",
    r_b: str = "[0, 0, 0]",
    added_mass: str = "[6, 12, 15, 0.12, 0.15, 0.10]",
    d_lin: str = "[0, 0, 0, 0, 0, 0]",
    d_surge: float = 0.0,
    d_heave: float = 0.0,
    d_rpy: str = "[0, 0, 0]",
    rho: float = 1000.0,
    current: str = "[0.0, 0.0, 0.0]",
):
    """Kıyas için araç + ortam kurar. Varsayılan: nötr, sönümsüz, akıntısız."""
    env = load_env(
        _write(directory, "env.yaml", _ENV.format(name="bench", rho=rho, current=current))
    )
    vehicle = load_vehicle(
        _write(
            directory,
            "vehicle.yaml",
            _VEHICLE.format(
                name="bench",
                mass=mass,
                volume=volume,
                i1=inertia[0],
                i2=inertia[1],
                i3=inertia[2],
                r_g=r_g,
                r_b=r_b,
                added_mass=added_mass,
                d_lin=d_lin,
                d_surge=d_surge,
                d_heave=d_heave,
                d_rpy=d_rpy,
            ),
        ),
        env,
    )
    return vehicle, env


# --------------------------------------------------------------------------- #
# Kıyaslar
# --------------------------------------------------------------------------- #


def terminal_velocity(directory: Path) -> Benchmark:
    """Net kaldırma kuvvetine karşı lineer + kuadratik sönümün dengesi.

    `(W − B) = d_lin·w + d_quad·w|w|` -> ikinci derece denklemin kökü.
    """
    mass, volume, rho, g = 23.0, 0.024, 1000.0, 9.81
    d_lin_w, d_quad_w = 8.0, 84.0
    vehicle, env = build(
        directory,
        mass=mass,
        volume=volume,
        rho=rho,
        d_lin=f"[0, 0, {d_lin_w}, 0, 0, 0]",
        d_heave=d_quad_w,
    )
    net = mass * g - rho * g * volume  # NED'de +z (aşağı); negatifse yükselir
    # d_quad·w² + d_lin·w − net = 0, w'nin işareti net ile aynı
    sign = math.copysign(1.0, net)
    a, b, c = d_quad_w, d_lin_w, -abs(net)
    expected = sign * (-b + math.sqrt(b * b - 4 * a * c)) / (2 * a)

    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY, sources=(Hydrostatics(), Damping()))
    result = sim.run(duration=40.0, dt=DT, state0=State.rest(depth=5.0), log_interval=1.0)
    return Benchmark(
        name="terminal_velocity",
        quantity="son dikey hız w (m/s)",
        measured=float(result.nu[-1, 2]),
        expected=expected,
        tolerance=1e-4,
        detail="w: d_quad·w² + d_lin·w = |W − B|",
    )


def linear_drag_relaxation(directory: Path) -> Benchmark:
    """Yalnızca lineer sönüm: `w(t) = w_∞·(1 − e^{−t/T})`, `T = M₃₃/d_lin`.

    Ölçülen nicelik zaman sabiti T'dir: `w(T)/w_∞ = 1 − 1/e`.
    """
    mass, volume, rho, g = 23.0, 0.024, 1000.0, 9.81
    d_lin_w = 8.0
    vehicle, env = build(
        directory, mass=mass, volume=volume, rho=rho, d_lin=f"[0, 0, {d_lin_w}, 0, 0, 0]"
    )
    m33 = float(vehicle.m_total[2, 2])
    tau = m33 / d_lin_w
    w_inf = (mass * g - rho * g * volume) / d_lin_w

    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY, sources=(Hydrostatics(), Damping()))
    result = sim.run(duration=10.0 * tau, dt=DT, state0=State.rest(depth=5.0), log_interval=DT)
    # w(t)/w_inf = 1 − e^{−t/T} -> T = −t / ln(1 − w/w_inf); orta noktada ölç
    i = int(np.searchsorted(result.t, tau))
    measured = -result.t[i] / math.log(1.0 - result.nu[i, 2] / w_inf)
    return Benchmark(
        name="linear_drag_relaxation",
        quantity="zaman sabiti T (s)",
        measured=float(measured),
        expected=tau,
        tolerance=1e-6,
        detail="T = M₃₃ / d_lin,w",
    )


def quadratic_drag_decay(directory: Path) -> Benchmark:
    """Kuvvet yokken yalnızca kuadratik sönüm: `w(t) = w₀/(1 + w₀·k·t/M₃₃)`."""
    d_quad_w = 84.0
    vehicle, env = build(directory, d_heave=d_quad_w)  # nötr -> hidrostatik sıfır
    m33 = float(vehicle.m_total[2, 2])
    w0 = 1.5
    duration = 8.0
    expected = w0 / (1.0 + w0 * d_quad_w * duration / m33)

    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY, sources=(Damping(),))
    state0 = State(
        np.array([0.0, 0.0, 5.0]), np.array([1.0, 0, 0, 0]), np.array([0, 0, w0, 0, 0, 0.0])
    )
    result = sim.run(duration=duration, dt=DT, state0=state0, log_interval=duration)
    return Benchmark(
        name="quadratic_drag_decay",
        quantity=f"w({duration:g} s) (m/s)",
        measured=float(result.nu[-1, 2]),
        expected=expected,
        tolerance=1e-6,
        detail="w(t) = w₀ / (1 + w₀·d_quad·t/M₃₃)",
    )


def roll_pendulum_period(directory: Path) -> Benchmark:
    """Küçük genlikli yalpa sarkacı: `T = 2π·√((I_xx + A_pp)/(B·BG))`."""
    mass, g, rho = 23.0, 9.81, 1000.0
    volume = mass / rho  # tam nötr
    bg = 0.03
    vehicle, env = build(directory, mass=mass, volume=volume, rho=rho, r_b=f"[0, 0, {-bg}]")
    i_pp = float(vehicle.m_total[3, 3])
    b = rho * g * volume
    expected = 2.0 * math.pi * math.sqrt(i_pp / (b * bg))

    sim = Simulator(
        vehicle, env, sources=(Hydrostatics(), RigidBodyCoriolis(), AddedMassCoriolis())
    )
    start = State.from_euler([0.0, 0.0, 5.0], math.radians(3.0), 0.0, 0.0)
    result = sim.run(duration=10.0 * expected, dt=DT, state0=start, log_interval=DT)

    roll = np.array([2.0 * math.atan2(q[1], q[0]) for q in result.q])
    crossings = np.flatnonzero((roll[:-1] <= 0.0) & (roll[1:] > 0.0))
    if len(crossings) < 3:
        raise RuntimeError(f"yeterli periyot bulunamadı ({len(crossings)} geçiş)")
    # Doğrusal ara değerle geçiş anları, sonra ardışık farkların ortalaması
    times = []
    for k in crossings:
        frac = -roll[k] / (roll[k + 1] - roll[k])
        times.append(result.t[k] + frac * (result.t[k + 1] - result.t[k]))
    measured = float(np.mean(np.diff(times)))
    return Benchmark(
        name="roll_pendulum_period",
        quantity="yalpa periyodu (s)",
        measured=measured,
        expected=expected,
        tolerance=2e-3,  # 3°'de doğrusallaştırma hatası ~%0.02
        detail="T = 2π·√((I_xx + A_pp)/(B·BG))",
    )


def constant_body_rate(directory: Path) -> Benchmark:
    """Sabit gövde dönme hızı: toplam dönme açısı `|ω|·t` olmalı.

    Yalnızca kuaterniyon kinematiğini (`q̇ = ½·q⊗ω`) sınar; dinamik
    kapatılır (hiç kuvvet kaynağı yok, eksenel simetrik atalet).
    """
    vehicle, env = build(directory, inertia=(0.8, 0.8, 0.8), added_mass="[6, 6, 6, 0.1, 0.1, 0.1]")
    omega = np.array([0.4, -0.7, 0.5])
    duration = 6.0
    expected = float(np.linalg.norm(omega)) * duration

    sim = Simulator(vehicle, env, sources=())
    state0 = State(np.zeros(3), np.array([1.0, 0, 0, 0]), np.concatenate([np.zeros(3), omega]))
    result = sim.run(duration=duration, dt=DT, state0=state0, log_interval=duration)
    q = result.q[-1]
    measured = 2.0 * math.atan2(float(np.linalg.norm(q[1:4])), abs(float(q[0])))
    # Açı 2π'ye sarılır; beklenen değeri aynı aralığa indir
    wrapped = expected % (2.0 * math.pi)
    if wrapped > math.pi:
        wrapped = 2.0 * math.pi - wrapped
    return Benchmark(
        name="constant_body_rate",
        quantity="toplam dönme açısı (rad)",
        measured=measured,
        expected=wrapped,
        tolerance=1e-9,
        detail="θ = |ω|·t (eksen-açı, 2π'ye sarılı)",
    )


def torque_free_precession(directory: Path) -> Benchmark:
    """Dış moment yokken eksenel simetrik cismin presesyonu.

    Euler denklemleri `J·ω̇ = −ω × (J·ω)`; `J = diag(J₁, J₁, J₃)` için
    `ω₃` sabittir ve `(ω₁, ω₂)` düzleminde dönme hızı

        Ω = ω₃·(J₁ − J₃)/J₁

    olur. Bu kıyas **yalnızca** Coriolis-merkezkaç teriminden doğar; C
    matrisi yanlışsa (ör. bir blokta işaret hatası) presesyon periyodu
    tutmaz, oysa enerji ve açısal momentum korunmaya devam edebilir.
    """
    # Eksenel simetri: J = M_RB + M_A dönme bloğu diag(J1, J1, J3) olmalı.
    i1, i3 = 0.60, 0.95
    a_p, a_r = 0.12, 0.10
    vehicle, env = build(
        directory,
        inertia=(i1, i1, i3),
        added_mass=f"[6, 6, 15, {a_p}, {a_p}, {a_r}]",
    )
    j1, j3 = i1 + a_p, i3 + a_r
    omega3, omega_perp = 3.0, 0.5
    big_omega = omega3 * (j1 - j3) / j1
    expected = 2.0 * math.pi / abs(big_omega)

    sim = Simulator(vehicle, env, sources=(RigidBodyCoriolis(), AddedMassCoriolis()))
    state0 = State(
        np.array([0.0, 0.0, 5.0]),
        np.array([1.0, 0, 0, 0]),
        np.array([0.0, 0.0, 0.0, omega_perp, 0.0, omega3]),
    )
    result = sim.run(duration=3.0 * expected, dt=DT, state0=state0, log_interval=DT)

    phase = np.arctan2(result.nu[:, 4], result.nu[:, 3])
    unwrapped = np.unwrap(phase)
    rate = float(np.polyfit(result.t, unwrapped, 1)[0])
    return Benchmark(
        name="torque_free_precession",
        quantity="presesyon periyodu (s)",
        measured=2.0 * math.pi / abs(rate),
        expected=expected,
        tolerance=1e-5,
        detail="Ω = ω₃·(J₁ − J₃)/J₁",
    )


def current_drift(directory: Path) -> Benchmark:
    """Akıntıda serbest sürüklenme: yer hızı akıntıya eşitlenmeli."""
    speed = 0.35
    vehicle, env = build(
        directory,
        d_lin="[4, 6, 8, 1, 1, 1]",
        current=f"[{speed}, 0.0, 0.0]",
    )
    sim = Simulator(vehicle, env)
    result = sim.run(duration=120.0, dt=2e-3, state0=State.rest(depth=5.0), log_interval=1.0)
    from uwsim.core.frames import rotation_matrix

    v_ned = rotation_matrix(result.q[-1]) @ result.nu[-1, 0:3]
    return Benchmark(
        name="current_drift",
        quantity="yer hızı, kuzey bileşeni (m/s)",
        measured=float(v_ned[0]),
        expected=speed,
        tolerance=1e-3,
        detail="ν_r -> 0, dolayısıyla v_yer -> v_akıntı",
    )


#: Tüm kıyaslar.
ALL_BENCHMARKS = (
    terminal_velocity,
    linear_drag_relaxation,
    quadratic_drag_decay,
    roll_pendulum_period,
    constant_body_rate,
    torque_free_precession,
    current_drift,
)


def run_all(directory: Path | None = None) -> list[Benchmark]:
    """Bütün kıyasları koşar ve sonuçları döner."""
    if directory is not None:
        return [fn(Path(directory)) for fn in ALL_BENCHMARKS]
    with tempfile.TemporaryDirectory() as tmp:
        return [fn(Path(tmp)) for fn in ALL_BENCHMARKS]
