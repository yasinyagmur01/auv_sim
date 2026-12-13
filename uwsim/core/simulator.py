"""Adım döngüsü, kuvvet dökümü ve sonuç kabı.

Kuvvet kaynakları bir listeye eklenen bileşenlerdir (`ForceSource`); kablo,
dalga ve sensörler aynı döngüye takılır (SIM_SPEC Bölüm 11).
Her adımda her terimin katkısı ayrı ayrı loglanabilir -- hata ayıklamanın ana
aracı budur (SIM_SPEC 2.4).

**Kapsam.** M2 itibarıyla varsayılan tam 6-DOF'tur: hidrostatik, sönüm,
C_RB(ν) ve C_A(ν_r). Hareket denklemi (SIM_SPEC 4.2):

    (M_RB + M_A)·ν̇ = τ_hs + τ_thr + τ_ext − C_RB(ν)·ν − C_A(ν_r)·ν_r
                      − D(ν_r)·ν_r − M_A·a_c

`τ_thr` M4'te eklenecek. Akıntının tam formu (`M_A·a_c`) M3 itibarıyla
devrededir; ω = 0 iken bu terim birebir sıfırdır.

`dof_mask` ile bir alt küme integre edilebilir (M1'in 1-DOF dikey kipi:
`HEAVE_ONLY`). Kilitli serbestlikler için kısıt kuvvetleri örtük sağlanır:
serbest alt blok çözülür, M⁻¹ alınıp maskelenmez.
"""

from __future__ import annotations

import logging
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Protocol

import numpy as np

from uwsim.core.frames import cross3, quat_derivative, quat_normalize, rotation_matrix
from uwsim.core.integrator import DEFAULT_DT, rk4_step
from uwsim.core.state import STATE_SIZE, State
from uwsim.environment.current import current_at
from uwsim.environment.waves import wave_force_from_env
from uwsim.physics.damping import damping_force
from uwsim.physics.hydrostatics import hydrostatic_wrench
from uwsim.physics.rigid_body import check_symmetric, coriolis_force
from uwsim.physics.thrusters import NEUTRAL_PWM, ThrusterBank

#: Serbestlik maskeleri.
ALL_DOF = np.ones(6, dtype=bool)
HEAVE_ONLY = np.array([False, False, True, False, False, False])
SURGE_ONLY = np.array([True, False, False, False, False, False])

#: Kuvvet dökümünde kullanılan eksen adları.
logger = logging.getLogger(__name__)

WRENCH_LABELS = ("X", "Y", "Z", "K", "M", "N")


def relative_velocity(nu, q, current_n, r_mat=None) -> np.ndarray:
    """ν_r = ν − [v_c_b; 0, 0, 0], yani suya göre bağıl hız (SIM_SPEC 4.2).

    Akıntı NED'de sabit ve dönmesiz kabul edilir: `v_c_b = R(q)ᵀ · v_c_n`.
    Akıntı sıfırsa dönüşüm atlanır (ν_r = ν).
    """
    nu = np.asarray(nu, dtype=float).reshape(6)
    current_n = np.asarray(current_n, dtype=float).reshape(3)
    if not current_n.any():
        return nu
    r = rotation_matrix(q) if r_mat is None else np.asarray(r_mat)
    out = nu.copy()
    out[0:3] -= r.T @ current_n
    return out


def _as_command(command, n: int):
    """Komutu `(t, state) -> (n,)` biçimine getirir.

    Kabul edilenler: None (nötr PWM), skaler, (n,) dizi, ya da
    `command(t, state)` çağrılabiliri.
    """
    if n == 0:
        return lambda t, state: np.zeros(0)
    if command is None:
        return lambda t, state: np.full(n, NEUTRAL_PWM)
    if callable(command):
        return command
    fixed = np.atleast_1d(np.asarray(command, dtype=float))
    if fixed.size == 1:
        fixed = np.full(n, float(fixed[0]))
    if fixed.size != n:
        raise ValueError(f"komut {fixed.size} eleman, {n} itici var")
    fixed.setflags(write=False)
    return lambda t, state: fixed


def _as_voltage(voltage, thrusters):
    """Gerilimi `(t) -> float` biçimine getirir.

    Varsayılan: itki eğrisindeki **en yüksek** tablolanmış gerilim (dolu
    batarya). Bu bilinçli bir seçimdir; gerçek koşularda gerilim düşüşü
    `voltage=` ile verilmelidir.
    """
    if callable(voltage):
        return voltage
    if voltage is not None:
        return lambda t: float(voltage)
    if thrusters is not None and thrusters.curve is not None:
        default = float(thrusters.curve.voltage[-1])
        return lambda t: default
    return lambda t: 0.0


class ForceSource(Protocol):
    """Gövde çerçevesinde 6 elemanlı kuvvet/moment üreten bileşen."""

    name: str

    def wrench(self, t: float, state: State, vehicle, env) -> np.ndarray:
        """τ (6×1), gövde çerçevesinde, denklemin sağ tarafına eklenmek üzere."""
        ...


@dataclass(frozen=True)
class Hydrostatics:
    """τ_hs: ağırlık + kaldırma (SIM_SPEC 4.6).

    Araçta batmış hacim tablosu varsa `V_sub(h)` ve `r_b(h)` derinliğe göre
    interpolasyonla okunur (M3); yoksa araç tam batmış kabul edilir.
    """

    name: str = "hydrostatic"

    def wrench(self, t: float, state: State, vehicle, env) -> np.ndarray:
        return hydrostatic_wrench(state.q, vehicle, env, depth=state.depth, r_mat=state.rotation)


@dataclass(frozen=True)
class Damping:
    """−D(ν_r)·ν_r: lineer + kuadratik sönüm (SIM_SPEC 4.5).

    Sönümün argümanı **suya göre bağıl** hızdır; akıntının kalan terimleri
    (M_A·a_c, C_A) M3'te eklenir ve ω = 0 iken birebir sıfırdır.
    """

    name: str = "damping"

    def wrench(self, t: float, state: State, vehicle, env) -> np.ndarray:
        current = current_at(env, t, state.depth)
        nu_r = relative_velocity(state.nu, state.q, current, r_mat=state.rotation)
        return -damping_force(vehicle.d_lin, vehicle.d_quad, nu_r)


@dataclass(frozen=True)
class RigidBodyCoriolis:
    """−C_RB(ν)·ν: rijit gövdenin Coriolis-merkezcil terimi (SIM_SPEC 4.4).

    Argümanı **mutlak** hızdır (yere göre), çünkü rijit gövde terimleri suyla
    ilgili değildir. C çarpık simetrik olduğundan bu terim iş yapmaz; enerji
    korunumu testi (T4) bunu doğrular.
    """

    name: str = "coriolis_rb"

    def wrench(self, t: float, state: State, vehicle, env) -> np.ndarray:
        return -coriolis_force(vehicle.m_rb, state.nu)


@dataclass(frozen=True)
class AddedMassCoriolis:
    """−C_A(ν_r)·ν_r: ek kütlenin Coriolis terimi (SIM_SPEC 4.4).

    Argümanı suya göre **bağıl** hızdır. Uzun gövdelerdeki Munk momenti bu
    terimden kendiliğinden çıkar.
    """

    name: str = "coriolis_added"

    def wrench(self, t: float, state: State, vehicle, env) -> np.ndarray:
        current = current_at(env, t, state.depth)
        nu_r = relative_velocity(state.nu, state.q, current, r_mat=state.rotation)
        return -coriolis_force(vehicle.m_a, nu_r)


@dataclass(frozen=True)
class CurrentAcceleration:
    """−M_A·a_c: akıntının gövde çerçevesinde görünen ivmesi (SIM_SPEC 4.2).

    `ν̇_r = ν̇ + a_c` ve `a_c = [S(ω_b)·v_c_b; 0, 0, 0]` olduğundan ek kütle
    terimi `M_A·ν̇_r = M_A·ν̇ + M_A·a_c` olur; ikinci parça sağ tarafa geçer.

    Akıntı NED'de sabit ve dönmesiz kabul edilir. ω = 0 iken bu terim birebir
    sıfırdır, bu yüzden dönmeyen koşularda hiçbir etkisi olmaz.
    """

    name: str = "current_accel"

    def wrench(self, t: float, state: State, vehicle, env) -> np.ndarray:
        current = current_at(env, t, state.depth)
        if not np.asarray(current).any():
            return np.zeros(6)
        v_c_b = state.rotation.T @ current
        a_c = np.zeros(6)
        a_c[0:3] = cross3(state.omega_b, v_c_b)
        return -(vehicle.m_a @ a_c)


@dataclass(frozen=True)
class Thrusters:
    """τ_thr = B_thr · f (SIM_SPEC 4.7).

    `f` durumun parçasıdır (birinci derece gecikmeli), bu yüzden bu kaynak
    yalnızca onu kuvvete çevirir; komuttan itkiye dönüşüm ve gecikme
    `Simulator`ın türev fonksiyonundadır.
    """

    bank: ThrusterBank
    name: str = "thrusters"

    def wrench(self, t: float, state: State, vehicle, env) -> np.ndarray:
        if state.n_thrusters != self.bank.n:
            raise ValueError(
                f"durumda {state.n_thrusters} itici itkisi var, kümede {self.bank.n} itici"
            )
        return self.bank.wrench(state.f_thr)


#: M3 varsayılanı: tam 6-DOF + akıntının tam formu.
def default_sources() -> tuple[ForceSource, ...]:
    """Tam 6-DOF koşu için varsayılan kuvvet kaynakları (SIM_SPEC 4.2)."""
    return (
        Hydrostatics(),
        Damping(),
        RigidBodyCoriolis(),
        AddedMassCoriolis(),
        CurrentAcceleration(),
    )


@dataclass
class SimResult:
    """Koşu sonucu: zaman, durum, ivme ve kuvvet dökümü.

    Diziler log anlarında örneklenir (`log_interval`); ilk ve son adım daima
    kayıtlıdır.
    """

    t: np.ndarray
    states: np.ndarray  # (N, 13)
    nu_dot: np.ndarray  # (N, 6)
    forces: dict[str, np.ndarray] = field(default_factory=dict)  # ad -> (N, 6)
    dt: float = DEFAULT_DT
    log_interval: float = DEFAULT_DT
    dof_mask: np.ndarray = field(default_factory=lambda: ALL_DOF.copy())
    thruster_names: tuple[str, ...] = ()

    @property
    def p_n(self) -> np.ndarray:
        """NED konumu (N, 3)."""
        return self.states[:, 0:3]

    @property
    def q(self) -> np.ndarray:
        """Kuaterniyon (N, 4)."""
        return self.states[:, 3:7]

    @property
    def nu(self) -> np.ndarray:
        """Gövde hızları (N, 6)."""
        return self.states[:, 7:13]

    @property
    def f_thr(self) -> np.ndarray:
        """İtici itkileri (N), (N, n_itici). İtici yoksa (N, 0)."""
        return self.states[:, 13:]

    @property
    def total(self) -> np.ndarray:
        """Bütün kuvvet terimlerinin toplamı (N, 6)."""
        if not self.forces:
            return np.zeros((len(self.t), 6))
        return sum(self.forces.values())

    @property
    def final_state(self) -> State:
        return State.from_vector(self.states[-1])

    def kinetic_energy(self, m_total) -> np.ndarray:
        """½·νᵀ·M·ν (J), T4 için."""
        nu = self.nu
        return 0.5 * np.einsum("ni,ij,nj->n", nu, np.asarray(m_total), nu)


class Simulator:
    """Sabit adımlı 6-DOF (ya da maskelenmiş) simülatör.

    Args:
        vehicle: `VehicleParams`.
        env: `EnvParams`.
        dof_mask: İntegre edilecek serbestlikler. Varsayılan hepsi; M1 için
            `HEAVE_ONLY`.
        sources: Kuvvet kaynakları. Verilmezse `[Hydrostatics(), Damping()]`.
    """

    def __init__(
        self,
        vehicle,
        env,
        dof_mask=None,
        sources: Sequence[ForceSource] | None = None,
        thrusters: ThrusterBank | None = None,
        command=None,
        voltage=None,
    ):
        if getattr(vehicle, "d_quad_needs_rho", False) and not np.isclose(
            vehicle.rho_ref, env.rho, rtol=0.0, atol=1e-9
        ):
            raise ValueError(
                f"araç ρ={vehicle.rho_ref} kg/m^3 ile kuruldu ama ortamın ρ={env.rho} kg/m^3; "
                f"kuadratik sönüm ½·ρ·Cd·A ile türetildiği için bayat kalır. "
                f"Aracı bu ortamla yeniden kur: build_vehicle(spec, env)."
            )
        self.vehicle = vehicle
        self.env = env
        self.dof_mask = ALL_DOF.copy() if dof_mask is None else np.asarray(dof_mask, dtype=bool)
        if self.dof_mask.shape != (6,):
            raise ValueError(f"dof_mask 6 elemanlı olmalı, {self.dof_mask.shape} geldi")
        if not self.dof_mask.any():
            raise ValueError("dof_mask en az bir serbestlik içermeli")
        if thrusters is None and (command is not None or voltage is not None):
            raise ValueError(
                "command/voltage verildi ama thrusters=None; itici kümesini de ver "
                "(ThrusterBank.from_vehicle(vehicle)), yoksa komut sessizce yok sayılırdı"
            )
        self.thrusters = thrusters
        self.n_thrusters = 0 if thrusters is None else thrusters.n
        self._command = _as_command(command, self.n_thrusters)
        self._voltage = _as_voltage(voltage, thrusters)

        base = default_sources() if sources is None else tuple(sources)
        if sources is None:
            # Ortam dosyasında dalga varsa kuvvet kaynağı **kendiliğinden**
            # devreye girer (karar 219). Kaynak listesi elle verildiğinde
            # dokunulmaz: `sources=()` yine birebir boş kalır (T_ext
            # sözleşmesi, tests/test_extensibility.py).
            wave = wave_force_from_env(env)
            if wave is not None:
                base = (*base, wave)
        if thrusters is not None and not any(isinstance(s, Thrusters) for s in base):
            base = (*base, Thrusters(thrusters))
        self.sources: tuple[ForceSource, ...] = base
        names = [s.name for s in self.sources]
        if len(set(names)) != len(names):
            raise ValueError(f"kuvvet kaynağı adları tekil olmalı: {names}")

        # Kilitli serbestlikler varsa yalnızca serbest alt blok çözülür; bu,
        # kısıt kuvvetlerinin tam karşılığıdır, yaklaşım değildir.
        check_symmetric(vehicle.m_rb)
        check_symmetric(vehicle.m_a)
        self._free = np.flatnonzero(self.dof_mask)
        m_ff = np.asarray(vehicle.m_total)[np.ix_(self._free, self._free)]
        self._m_ff_inv = np.linalg.inv(m_ff)

    # --- kuvvetler ve türev ---------------------------------------------------

    def wrenches(self, t: float, state: State) -> dict[str, np.ndarray]:
        """Her kuvvet kaynağının katkısı (kuvvet dökümü)."""
        return {
            s.name: np.asarray(s.wrench(t, state, self.vehicle, self.env), dtype=float).reshape(6)
            for s in self.sources
        }

    def accel(self, t: float, state: State) -> tuple[np.ndarray, np.ndarray]:
        """(ν̇, τ_toplam). Kilitli serbestliklerde ν̇ sıfırdır."""
        parts = self.wrenches(t, state)
        tau = np.zeros(6)
        for value in parts.values():
            tau += value
        nu_dot = np.zeros(6)
        nu_dot[self._free] = self._m_ff_inv @ tau[self._free]
        return nu_dot, tau

    def derivative(self, t: float, x) -> np.ndarray:
        """ẋ = [ṗ_n, q̇, ν̇, ḟ] (SIM_SPEC 4.1, 4.2, 4.7)."""
        state = State.from_vector(x)
        out = np.zeros(STATE_SIZE + self.n_thrusters)
        out[0:3] = state.rotation @ state.v_b
        out[3:7] = quat_derivative(state.q, state.omega_b)
        out[7:13] = self.accel(t, state)[0]
        if self.n_thrusters:
            f_cmd = self.thrusters.commanded_thrust(self._command(t, state), self._voltage(t))
            out[13:] = self.thrusters.lag_derivative(state.f_thr, f_cmd)
        return out

    def voltage_at(self, t: float) -> float:
        """O andaki batarya gerilimi (V); itici ya da eğri yoksa 0."""
        return float(self._voltage(t))

    def commanded_thrust(self, t: float, state: State) -> np.ndarray:
        """O anki komutun karşılık geldiği hedef itki (N) -- hata ayıklama için."""
        if not self.n_thrusters:
            return np.zeros(0)
        return self.thrusters.commanded_thrust(self._command(t, state), self._voltage(t))

    # --- koşu -----------------------------------------------------------------

    def run(
        self,
        duration: float,
        dt: float = DEFAULT_DT,
        state0: State | None = None,
        log_interval: float | None = None,
        t0: float = 0.0,
    ) -> SimResult:
        """Sabit adımlı koşu.

        Args:
            duration: Koşu süresi (s).
            dt: İntegrasyon adımı (s).
            state0: Başlangıç durumu; None ise hareketsiz ve yüzeyde.
            log_interval: Kayıt aralığı (s); None ise her adım kaydedilir.
            t0: Başlangıç zamanı (s).

        Determinizm: adım sayısı `round(duration/dt)` ile tam sayıya
        yuvarlanır ve zaman `t0 + k·dt` olarak **yeniden hesaplanır**
        (biriktirilmez), böylece aynı konfigürasyon aynı zaman ızgarasını verir.
        """
        if dt <= 0:
            raise ValueError("dt pozitif olmalı")
        if duration < 0:
            raise ValueError("duration negatif olamaz")
        n_steps = int(round(duration / dt))
        if abs(n_steps * dt - duration) > 1e-9 * max(duration, 1.0):
            logger.warning(
                "duration=%g, dt=%g ile tam bölünmüyor; koşu %d adımda t=%g'de bitecek. "
                "Son kayıt bu gerçek zamanı taşır, ama istenen süreye ulaşılmaz.",
                duration,
                dt,
                n_steps,
                n_steps * dt,
            )
        stride = 1 if log_interval is None else max(1, int(round(log_interval / dt)))

        state = State.rest() if state0 is None else State.from_vector(state0.to_vector())
        state = state.with_thrusters(self.n_thrusters).normalized()
        x = state.to_vector()

        t_log: list[float] = []
        x_log: list[np.ndarray] = []
        a_log: list[np.ndarray] = []
        f_log: dict[str, list[np.ndarray]] = {s.name: [] for s in self.sources}

        def record(k: int) -> None:
            t = t0 + k * dt
            st = State.from_vector(x)
            parts = self.wrenches(t, st)
            nu_dot = np.zeros(6)
            tau = np.zeros(6)
            for value in parts.values():
                tau += value
            nu_dot[self._free] = self._m_ff_inv @ tau[self._free]
            t_log.append(t)
            x_log.append(x.copy())
            a_log.append(nu_dot)
            for name, value in parts.items():
                f_log[name].append(value)

        for k in range(n_steps):
            if k % stride == 0:
                record(k)
            x = rk4_step(self.derivative, t0 + k * dt, x, dt)
            x[3:7] = quat_normalize(x[3:7])  # her adımdan sonra normalize
        record(n_steps)

        return SimResult(
            t=np.asarray(t_log),
            states=np.asarray(x_log),
            nu_dot=np.asarray(a_log),
            forces={k: np.asarray(v) for k, v in f_log.items()},
            dt=dt,
            log_interval=dt * stride,
            dof_mask=self.dof_mask.copy(),
            thruster_names=() if self.thrusters is None else tuple(self.thrusters.names),
        )
