"""İki oranlı (multi-rate) kapalı döngü zamanlayıcısı -- M6a.

**Neden gerekli (SIM_SPEC_2 1.1).** `Simulator.run()` sürekli zamanlı sabit
adımlı bir RK4 döngüsüdür ve komut kancasını `derivative()` içinden çağırır.
RK4 türevi adım başına **dört kez**, ara zamanlarda ve ara durumlarla
değerlendirir. Saf bir zaman fonksiyonu için bu sorun değildir; ama bir
otonomi yığını

* **durum taşır** (integral terimi, filtre durumu, görev durum makinesi) --
  ara adımlarda dört kez ilerletilirse `dt`'ye bağımlı davranır;
* çıkışını periyot boyunca **tutar** (zero-order hold);
* gerçek durumu **görmez**, yalnızca sensör ölçümlerini görür;
* **rastgelelik** taşır -- türev içinde çekilen gürültü RK4'ün dört
  değerlendirmesinde farklı olur, determinizmi `dt`'ye bağlar ve
  `verify/reference.py`'nin DOP853 çapraz doğrulamasını anlamsız kılar.

**Çözüm.** Dış döngü kontrol periyodunda koşar (sensör -> kestirim -> güdüm
-> kontrol -> dağıtım), çıkışı bir `ZeroOrderHold`'a yazar; iç döngü `dt`
adımlı RK4 ile ilerler. `derivative()` **saf kalır**: RNG yok, yan etki yok,
ayrık durum ilerletme yok. Böylece M5'in bütün doğrulama altyapısı
(yakınsama mertebesi, DOP853 çapraz kontrolü, güç dengesi) olduğu gibi
geçerli kalır.

Adım sırası (her iç adımda):

1. veri yolunun zamanı güncellenir
2. oranı gelmiş sensörler örneklenir -> gecikme kuyruğu
3. teslim zamanı gelmiş ölçümler veri yoluna düşer
4. kontrol periyodu sınırındaysa `autonomy.step(t, bus)` -> ZOH
5. kayıt (log aralığı)
6. sağlık/sınır denetimi
7. bir RK4 adımı + kuaterniyon normalizasyonu

Son adımdan sonra durum bir kez daha kaydedilir ama **teslim yapılmaz**:
o anda otonomi koşmaz, yani teslim edilecek ölçümün tüketicisi yoktur.
Kuyrukta kalan (teslim anı koşu sonunu aşan) ölçümler kaybolur -- bu
doğrudur, çünkü gerçekten de hiç varmamışlardır.
"""

from __future__ import annotations

import heapq
import logging
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Protocol

import numpy as np

from uwsim.core.bus import Measurement, MeasurementBus
from uwsim.core.integrator import DEFAULT_DT, rk4_step
from uwsim.core.signals import ChannelRecorder, Event
from uwsim.core.simulator import ALL_DOF, SimResult, Simulator
from uwsim.core.state import State
from uwsim.physics.thrusters import NEUTRAL_PWM, ThrusterBank
from uwsim.sensors.base import sensor_rng

logger = logging.getLogger(__name__)

#: PWM komutunun fiziksel sınırları (mikrosaniye). Dışına çıkan komut
#: sessizce kırpılmaz, hata verir (SIM_SPEC_2 1.5).
PWM_MIN = 1100.0
PWM_MAX = 1900.0

#: İtki eğrisi olmayan iticilerde komut doğrudan newton'dur; bu, o kipte
#: makul kabul edilen üst sınır (yarışma sınıfı bir itici ~100 N veremez).
FORCE_COMMAND_LIMIT = 1.0e4

#: Kayan nokta karşılaştırma payı (zamanlama kıyasları için).
_EPS = 1e-9


class ZeroOrderHold:
    """Kontrol periyodu boyunca sabit tutulan komut (SIM_SPEC_2 1.2).

    `Simulator` bunu bir çağrılabilir komut olarak kullanır; `__call__`
    **yalnızca tutulan değeri okur**, hiçbir hesap yapmaz ve `state`
    argümanını kullanmaz. Komut hesabı dış döngüde, periyot başına tam bir
    kez yapılır (`set`); T13 bunu sayaçlarla kanıtlar.
    """

    __slots__ = ("_value", "n_updates", "n_reads", "_lo", "_hi")

    def __init__(
        self,
        n: int,
        initial: float = NEUTRAL_PWM,
        limits: tuple[float, float] = (PWM_MIN, PWM_MAX),
    ) -> None:
        self._lo, self._hi = float(limits[0]), float(limits[1])
        self._value = np.full(int(n), float(initial))
        self._value.setflags(write=False)
        self.n_updates = 0
        self.n_reads = 0

    @property
    def n(self) -> int:
        return int(self._value.size)

    @property
    def value(self) -> np.ndarray:
        """Tutulan komut (salt okunur)."""
        return self._value

    def set(self, value) -> None:
        """Tutulan komutu değiştirir. Periyot başına bir kez çağrılır."""
        arr = np.atleast_1d(np.asarray(value, dtype=float).reshape(-1))
        if arr.size != self._value.size:
            raise ValueError(f"komut {arr.size} eleman, {self._value.size} itici var")
        if not np.isfinite(arr).all():
            raise ValueError(f"komut sonlu olmalı: {arr}")
        lo, hi = np.min(arr), np.max(arr)
        if lo < self._lo - _EPS or hi > self._hi + _EPS:
            raise ValueError(
                f"PWM komutu [{self._lo:g}, {self._hi:g}] dışında: [{lo:g}, {hi:g}]. "
                f"Sessiz kırpma yapılmaz; dağıtım katmanı sınırları gözetmeli."
            )
        out = arr.copy()
        out.setflags(write=False)
        self._value = out
        self.n_updates += 1

    def __call__(self, t: float, state) -> np.ndarray:
        """Tutulan değeri döner. `state` **kullanılmaz** (kasten)."""
        self.n_reads += 1
        return self._value


class TruthView:
    """Sensörlerin gerçek durum görünümü: `State` + türetilmiş büyüklükler.

    Çoğu sensör yalnızca durumu okur (`depth`, `p_n`, `nu`, `rotation`), ama
    ivmeölçer **özgül kuvveti** ölçer ve bunun için `ν̇`ye ihtiyaç duyar; ν̇
    ise bütün kuvvet modelinin çözülmesini gerektirir. Bu görünüm, `State`in
    bütün özniteliklerini olduğu gibi geçirir ve `nu_dot`u **gerektiğinde**
    (tembel) hesaplar: ivmeölçer örneklemeyen bir adımda hiç hesaplanmaz.

    Otonomi yığını bu nesneyi **görmez**; yalnızca sensörler görür (T16).
    """

    __slots__ = ("state", "t", "_accel", "_nu_dot", "_tau")

    def __init__(self, state: State, t: float, accel) -> None:
        self.state = state
        self.t = float(t)
        self._accel = accel
        self._nu_dot: np.ndarray | None = None
        self._tau: np.ndarray | None = None

    def __getattr__(self, name):
        return getattr(self.state, name)

    def _solve(self) -> None:
        self._nu_dot, self._tau = self._accel(self.t, self.state)

    @property
    def nu_dot(self) -> np.ndarray:
        """ν̇ (6,), gövde çerçevesinde. İlk erişimde çözülür."""
        if self._nu_dot is None:
            self._solve()
        return self._nu_dot

    @property
    def tau_total(self) -> np.ndarray:
        """Toplam wrench (6,). İlk erişimde çözülür."""
        if self._tau is None:
            self._solve()
        return self._tau

    @property
    def v_n(self) -> np.ndarray:
        """NED'de yere göre öteleme hızı = R(q)·v_b."""
        return self.state.rotation @ self.state.v_b


@dataclass
class AutonomyOutput:
    """Otonomi yığınının bir kontrol periyodundaki çıkışı.

    Attributes:
        command: İtici PWM komutu (n,).
        channels: Loglanacak ayrık sinyaller (ad -> değer). Kestirim,
            referans, kontrol çıkışı, görev fazı burada raporlanır.
    """

    command: np.ndarray
    channels: dict[str, np.ndarray] = field(default_factory=dict)


class Autonomy(Protocol):
    """Kapalı döngü karar katmanı.

    İmzası bilinçli olarak **yalnızca** `(t, bus)` alır: gerçek `State`
    nesnesine erişim yoktur ve T16 bunu yapısal olarak sınar.
    """

    def step(self, t: float, bus: MeasurementBus) -> AutonomyOutput:
        """O kontrol periyodunun komutunu üretir."""
        ...


@dataclass(frozen=True)
class HealthPolicy:
    """Sınır ve sağlık denetimi politikası (SIM_SPEC_2 1.5).

    Attributes:
        nu_limit: `‖ν‖` bu değeri aşarsa koşu ıraksamış sayılır ve **hata**
            verir. Sessizce devam etmek, anlamsız bir "başarılı" koşu üretir.
        seabed: Zemin temasında davranış -- `"warn"` (olay kaydı),
            `"stop"` (koşuyu bitir) ya da `"ignore"`.
        surface_breach: Araç tamamen sudan çıkarsa davranış.
        hull_height: Gövdenin yarı yüksekliği (m); `z < −hull_height` ise
            araç tamamen havada kabul edilir.
        quat_tol: RK4 adımı sonrası (normalizasyondan **önce**) kuaterniyon
            normunun 1'den sapma toleransı.
    """

    nu_limit: float = 50.0
    seabed: str = "warn"
    surface_breach: str = "warn"
    hull_height: float = 0.2
    quat_tol: float = 1e-6

    def __post_init__(self) -> None:
        for field_name in ("seabed", "surface_breach"):
            value = getattr(self, field_name)
            if value not in ("warn", "stop", "ignore"):
                raise ValueError(f"{field_name}: warn|stop|ignore bekleniyor, {value!r} geldi")


class DivergenceError(RuntimeError):
    """Koşu ıraksadı (NaN/Inf, hız sınırı, kuaterniyon normu)."""


@dataclass
class ClosedLoopResult:
    """Kapalı döngü koşusunun sonucu.

    `sim` alanı `Simulator.run()` ile birebir aynı biçimde sürekli zamanlı
    sonucu taşır (durum, ivme, kuvvet dökümü), böylece M5'in bütün çözümleme
    araçları (`verify/energy.py`, `verify/convergence.py`, logger) doğrudan
    çalışır. Ayrık sinyaller `channels`, olaylar `events` içindedir.
    """

    sim: SimResult
    channels: dict = field(default_factory=dict)
    events: list = field(default_factory=list)
    control_period: float = 0.02
    n_control_steps: int = 0
    seed: int | None = None

    @property
    def t(self) -> np.ndarray:
        return self.sim.t

    @property
    def p_n(self) -> np.ndarray:
        return self.sim.p_n

    @property
    def nu(self) -> np.ndarray:
        return self.sim.nu

    def events_of(self, kind: str) -> list[Event]:
        return [e for e in self.events if e.kind == kind]

    def has_event(self, kind: str) -> bool:
        return any(e.kind == kind for e in self.events)


def build_closed_loop(
    vehicle,
    env,
    *,
    thrusters: ThrusterBank | None = None,
    voltage=None,
    sources=None,
    dof_mask=None,
    initial_command: float | None = None,
) -> tuple[Simulator, ZeroOrderHold]:
    """Kapalı döngüye hazır bir `Simulator` ve onun ZOH'unu kurar.

    İtici kümesi verilmezse araçtan türetilir. Dönen ZOH, `run_closed_loop`'a
    verilmelidir; komutu başka bir yerden değiştirmek ZOH sayaçlarını
    anlamsız kılar.

    Komutun birimi itki eğrisinin varlığına bağlıdır (`ThrusterBank`
    kuralı): eğri varsa komut **PWM** (mikrosaniye) ve ZOH sınırları
    `[PWM_MIN, PWM_MAX]`; eğri yoksa komut **doğrudan newton** ve sınırlar
    iticinin itki aralığından gelir. Sınırı birime göre seçmek zorunludur,
    yoksa newton cinsinden bir komut PWM sınırına çarpar.
    """
    bank = ThrusterBank.from_vehicle(vehicle) if thrusters is None else thrusters
    if bank.curve is not None:
        limits = (PWM_MIN, PWM_MAX)
        initial = NEUTRAL_PWM if initial_command is None else float(initial_command)
    else:
        limits = (-FORCE_COMMAND_LIMIT, FORCE_COMMAND_LIMIT)
        initial = 0.0 if initial_command is None else float(initial_command)
    hold = ZeroOrderHold(bank.n, initial=initial, limits=limits)
    sim = Simulator(
        vehicle,
        env,
        dof_mask=dof_mask,
        sources=sources,
        thrusters=bank,
        command=hold,
        voltage=voltage,
    )
    return sim, hold


def _sensor_attr(sensor, name: str, default):
    value = getattr(sensor, name, default)
    return default if value is None else value


def run_closed_loop(
    sim: Simulator,
    hold: ZeroOrderHold,
    autonomy: Autonomy,
    sensors: Sequence = (),
    *,
    duration: float,
    dt: float = DEFAULT_DT,
    control_hz: float = 50.0,
    state0: State | None = None,
    seed: int | None = None,
    log_interval: float | None = None,
    t0: float = 0.0,
    health: HealthPolicy | None = None,
    record_truth: bool = True,
    plant: Sequence = (),
    stop: Callable[[], bool] | None = None,
) -> ClosedLoopResult:
    """İki oranlı kapalı döngü koşusu.

    Args:
        sim: `build_closed_loop` ile kurulmuş simülatör.
        hold: Aynı çağrıdan dönen ZOH.
        autonomy: `step(t, bus) -> AutonomyOutput`.
        sensors: `SensorSource` listesi. Boş olabilir (açık döngü ZOH koşusu).
        duration: Koşu süresi (s).
        dt: İntegrasyon adımı (s).
        control_hz: Kontrol periyodu frekansı. `1/control_hz`, `dt`'nin tam
            katı olmalıdır; değilse hata (M5'te `duration/dt` tam sayı
            değilken yakınsama mertebesinin sessizce 2 çıktığı tuzağın
            aynısı).
        state0: Başlangıç durumu.
        seed: Gürültü tohumu. Aynı tohum + aynı konfigürasyon -> bit
            düzeyinde aynı çıktı (T14).
        log_interval: Sürekli durumun kayıt aralığı.
        health: Sınır/sağlık politikası.
        record_truth: Kontrol anlarında gerçek durumu `truth.*` kanallarına
            yaz. Kestirim metrikleri (RMSE, NEES) bunu kullanır. Otonomi
            yığını bu kanalları **görmez**; yalnızca sonuçta bulunurlar.
        stop: Doğru döndüğünde koşu `duration` dolmadan biter (görev
            tamamlandı). Kontrol periyodu başına bir kez sorulur.

    Returns:
        `ClosedLoopResult`.
    """
    if dt <= 0:
        raise ValueError("dt pozitif olmalı")
    if duration < 0:
        raise ValueError("duration negatif olamaz")
    if control_hz <= 0:
        raise ValueError("control_hz pozitif olmalı")

    control_period = 1.0 / float(control_hz)
    n_sub = int(round(control_period / dt))
    if n_sub < 1 or abs(n_sub * dt - control_period) > _EPS * control_period:
        raise ValueError(
            f"kontrol periyodu {control_period:g} s, dt={dt:g} s'nin tam katı değil "
            f"(oran {control_period / dt:.6f}). Tam kat olmazsa kontrol anları ızgaraya "
            f"düşmez ve zamanlama sessizce kayar."
        )
    n_periods = int(round(duration / control_period))
    if abs(n_periods * control_period - duration) > _EPS * max(duration, 1.0):
        raise ValueError(
            f"duration={duration:g} s, kontrol periyodu {control_period:g} s'nin tam katı değil."
        )
    n_steps = n_periods * n_sub
    stride = 1 if log_interval is None else max(1, int(round(log_interval / dt)))
    policy = HealthPolicy() if health is None else health

    if hold.n != sim.n_thrusters:
        raise ValueError(f"ZOH {hold.n} itici, simülatörde {sim.n_thrusters} itici")

    # Fizik tarafı ayrık güncellemeleri (batarya, bozucu üreteçleri). Otonomi
    # ile aynı periyotta ama **ondan sonra** ve tutulan komutla çalışırlar:
    # gerilim gibi büyüklükler fizik durumudur, otonominin kararı değil.
    for item in plant:
        if not callable(getattr(item, "step", None)):
            raise TypeError(f"plant öğesi step(t, dt, command, state, sim) sunmalı: {item!r}")
        reset = getattr(item, "reset", None)
        if callable(reset):
            reset()

    # --- sensör zamanlaması ve bağımsız RNG akışları ---
    names = [s.name for s in sensors]
    if len(set(names)) != len(names):
        raise ValueError(f"sensör adları tekil olmalı: {names}")
    rngs = {s.name: sensor_rng(seed, s.name) for s in sensors}
    next_k = {s.name: 0 for s in sensors}
    # Sensörler bias ve fix durumu gibi dahili durum taşır. Aynı nesne iki
    # koşuda kullanılırsa ikinci koşu birincinin bias'ıyla başlar ve
    # determinizm (SIM_SPEC 2.3) sessizce kırılır. Bu yüzden koşu başında
    # her sensör sıfırlanır.
    for sensor in sensors:
        reset = getattr(sensor, "reset", None)
        if callable(reset):
            reset()
    queue: list[tuple[float, int, Measurement]] = []
    seq = 0

    bus = MeasurementBus()
    rec = ChannelRecorder()
    events: list[Event] = []

    state = State.rest() if state0 is None else State.from_vector(state0.to_vector())
    state = state.with_thrusters(sim.n_thrusters).normalized()
    x = state.to_vector()

    t_log: list[float] = []
    x_log: list[np.ndarray] = []
    a_log: list[np.ndarray] = []
    f_log: dict[str, list[np.ndarray]] = {s.name: [] for s in sim.sources}

    on_seabed = False
    breached = False
    stopped = False
    n_control = 0

    def record_continuous(t: float, st: State) -> None:
        parts = sim.wrenches(t, st)
        nu_dot, _ = sim.accel(t, st)
        t_log.append(t)
        x_log.append(x.copy())
        a_log.append(nu_dot)
        for name, value in parts.items():
            f_log[name].append(value)

    def check_health(t: float, st: State) -> bool:
        """Olayları kaydeder; koşu durmalıysa True döner."""
        nonlocal on_seabed, breached
        if not np.isfinite(x).all():
            raise DivergenceError(f"t={t:g} s: durum vektörü sonlu değil ({x})")
        speed = float(np.linalg.norm(st.nu))
        if speed > policy.nu_limit:
            raise DivergenceError(
                f"t={t:g} s: ‖ν‖={speed:g} > {policy.nu_limit:g} sınırı; koşu ıraksadı"
            )
        if policy.seabed != "ignore":
            altitude = sim.env.altitude(st.depth)
            if altitude <= 0.0 and not on_seabed:
                on_seabed = True
                events.append(Event(t, "seabed_contact", f"irtifa={altitude:.3f} m"))
                if policy.seabed == "stop":
                    return True
            elif altitude > 0.0 and on_seabed:
                on_seabed = False
                events.append(Event(t, "seabed_clear", f"irtifa={altitude:.3f} m"))
        if policy.surface_breach != "ignore":
            if st.depth < -policy.hull_height and not breached:
                breached = True
                events.append(Event(t, "surface_breach", f"z={st.depth:.3f} m"))
                if policy.surface_breach == "stop":
                    return True
            elif st.depth >= -policy.hull_height and breached:
                breached = False
                events.append(Event(t, "surface_reentry", f"z={st.depth:.3f} m"))
        return False

    for k in range(n_steps):
        t = t0 + k * dt
        st = State.from_vector(x)
        bus.set_time(t)

        # 1. oranı gelmiş sensörler
        truth = TruthView(st, t, sim.accel) if sensors else None
        for sensor in sensors:
            rate = float(sensor.rate_hz)
            if rate <= 0.0:
                continue
            rng = rngs[sensor.name]
            while t0 + next_k[sensor.name] / rate <= t + _EPS:
                t_sample = t0 + next_k[sensor.name] / rate
                next_k[sensor.name] += 1
                latency = float(_sensor_attr(sensor, "latency", 0.0))
                jitter = float(_sensor_attr(sensor, "jitter", 0.0))
                if jitter > 0.0:
                    latency += float(rng.uniform(0.0, jitter))
                for m in sensor.sample(t_sample, truth, sim.vehicle, sim.env, rng):
                    seq += 1
                    heapq.heappush(queue, (t_sample + latency, seq, m))

        # 2. teslim zamanı gelenler veri yoluna
        while queue and queue[0][0] <= t + _EPS:
            _, _, m = heapq.heappop(queue)
            bus.publish(m)
            rec.record(f"meas.{m.name}", m.t_sample, m.value)
            rec.record(f"valid.{m.name}", m.t_sample, [1.0 if m.valid else 0.0])

        # 3. kontrol periyodu sınırı: otonomi tam bir kez
        if k % n_sub == 0:
            out = autonomy.step(t, bus)
            if not isinstance(out, AutonomyOutput):
                raise TypeError(f"autonomy.step AutonomyOutput döndürmeli, {type(out)} döndü")
            hold.set(out.command)
            n_control += 1
            rec.record("cmd.pwm", t, hold.value)
            for name, value in out.channels.items():
                rec.record(name, t, value)
            for item in plant:
                extra = item.step(t, control_period, hold.value, st, sim)
                for name, value in (extra or {}).items():
                    rec.record(name, t, value)
            if record_truth:
                rec.record("truth.p_n", t, st.p_n, columns=("x", "y", "z"))
                rec.record("truth.nu", t, st.nu, columns=("u", "v", "w", "p", "q", "r"))
                rec.record("truth.euler", t, st.euler, columns=("roll", "pitch", "yaw"))
                rec.record("truth.v_n", t, st.rotation @ st.v_b, columns=("vn", "ve", "vd"))

        # 4. kayıt
        if k % stride == 0:
            record_continuous(t, st)

        # 5. sağlık
        if check_health(t, st) or (stop is not None and k % n_sub == 0 and stop()):
            stopped = True
            break

        # 6. bir adım
        x = rk4_step(sim.derivative, t, x, dt)
        norm = float(np.linalg.norm(x[3:7]))
        if abs(norm - 1.0) > policy.quat_tol:
            raise DivergenceError(
                f"t={t + dt:g} s: ‖q‖={norm:.12f}, 1'den {abs(norm - 1.0):.3g} sapma "
                f"(tolerans {policy.quat_tol:g}); integrasyon bozuldu"
            )
        x[3:7] = x[3:7] / norm

    t_end = t0 + (n_steps if not stopped else len(t_log) * stride) * dt
    if not stopped:
        final = State.from_vector(x)
        bus.set_time(t_end)
        record_continuous(t_end, final)
        check_health(t_end, final)

    result = SimResult(
        t=np.asarray(t_log),
        states=np.asarray(x_log),
        nu_dot=np.asarray(a_log),
        forces={k: np.asarray(v) for k, v in f_log.items()},
        dt=dt,
        log_interval=dt * stride,
        dof_mask=sim.dof_mask.copy() if sim.dof_mask is not None else ALL_DOF.copy(),
        thruster_names=() if sim.thrusters is None else tuple(sim.thrusters.names),
    )
    return ClosedLoopResult(
        sim=result,
        channels=rec.finish(),
        events=events,
        control_period=control_period,
        n_control_steps=n_control,
        seed=seed,
    )
