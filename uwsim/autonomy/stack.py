"""Otonomi yığınının kablolaması: kestirim -> güdüm -> kontrol -> dağıtım.

`ControlAutonomy`, M6a'nın `Autonomy` sözleşmesini (`step(t, bus)`) yerine
getirir ve bir kontrol periyodunda şu sırayı işletir:

1. `estimator.update(t, bus)` -> `StateEstimate`
2. `guidance.step(t, estimate)` -> `ControlReference`
3. `controller.step(...)` -> wrench komutu (+ kaldırma ileri beslemesi)
4. `allocate(...)` -> itici itkileri, **artık bildirimiyle**
5. itki -> PWM (itki eğrisinin tersi)
6. batarya güncellemesi -> yeni gerilim (bir sonraki periyotta kullanılır)

**Anti-windup zinciri.** Dağıtımın bildirdiği artık (`tau_residual`) bir
sonraki periyotta kontrolcünün integral terimini dondurur. Donma sinyali
kontrolcünün tahmininden değil, **dağıtımın ölçümünden** gelir: itici
doyduğunda integral büyümeye devam ederse araç serbest kaldığı anda fırlar.
Bu, M7'nin artığı bildirmesinin asıl sebebidir.

**Batarya burada güncellenmez.** İlk yazımda batarya bu sınıfın içinde
ilerletiliyordu. Yanlıştı: gerilim bir **fizik durumudur**, otonominin
kararı değil. Batarya `BatteryPlant` olarak `run_closed_loop`un fizik
tarafı kancasına verilir; bu sınıf yalnızca gerilimi **okur**, çünkü itki
eğrisinin tersini almak için ona ihtiyacı var.

Gerilimi doğrudan okumak küçük bir basitleştirmedir (gerçekte bir gerilim
bölücüden ADC ile ölçülür, gürültülü ve kuantize). Ölçüm hatası ihmal
edilir; etkisi, itki komutunun birkaç onda bir newton kayması
mertebesindedir ve ölü bant kuantizasyonunun (T27) altındadır.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from uwsim.autonomy.allocation import ThrusterLimits, allocate, pwm_from_thrust
from uwsim.autonomy.control import (
    ControlReference,
    StateEstimate,
    VehicleController,
    feedforward_vertical,
)
from uwsim.core.bus import MeasurementBus
from uwsim.core.scheduler import AutonomyOutput
from uwsim.physics.thrusters import NEUTRAL_PWM


@dataclass
class FixedReference:
    """Sabit referans veren en basit güdüm (M8 testleri için)."""

    reference: ControlReference

    def step(self, t: float, estimate: StateEstimate) -> ControlReference:
        return self.reference

    def reset(self) -> None:
        """Durum taşımaz."""


class ScheduledReference:
    """Zamana göre değişen referans: `[(t_başlangıç, referans), ...]`.

    Basamak cevabı testleri (T23, T24) bunu kullanır. Gerçek bir güdüm
    **değildir**: kestirime bakmaz.
    """

    def __init__(self, schedule) -> None:
        items = sorted(((float(t), ref) for t, ref in schedule), key=lambda kv: kv[0])
        if not items:
            raise ValueError("çizelge boş olamaz")
        if items[0][0] > 0.0:
            raise ValueError("çizelge t=0 ile başlamalı")
        self.schedule = items

    def reset(self) -> None:
        """Durum taşımaz."""

    def step(self, t: float, estimate: StateEstimate) -> ControlReference:
        current = self.schedule[0][1]
        for start, ref in self.schedule:
            if t + 1e-12 >= start:
                current = ref
            else:
                break
        return current


class ControlAutonomy:
    """Kestirim + güdüm + kontrol + dağıtım, tek bir `Autonomy` olarak.

    Args:
        estimator: `update(t, bus) -> StateEstimate`.
        guidance: `step(t, estimate) -> ControlReference`.
        controller: `VehicleController`.
        b_thr: (6, n) dağıtım matrisi.
        limits: İtici sınırları.
        curve: İtki eğrisi; None ise komut doğrudan newton olarak verilir.
        dt: Kontrol periyodu (s). `run_closed_loop`un periyoduyla aynı
            olmak zorundadır; farklı olursa integral ve türev terimleri
            yanlış ölçeklenir.
        vehicle, env: Kaldırma ileri beslemesi için (None ise ileri besleme yok).
        voltage_source: Gerilimi dönen çağrılabilir (`BatteryPlant.voltage_source()`).
        voltage: Batarya yoksa kullanılacak sabit gerilim.
        weights: Dağıtımda eksen ağırlıkları.
    """

    def __init__(
        self,
        estimator,
        guidance,
        controller: VehicleController,
        b_thr,
        limits: ThrusterLimits,
        curve=None,
        dt: float = 0.02,
        vehicle=None,
        env=None,
        voltage_source=None,
        voltage: float | None = None,
        weights=None,
        use_feedforward: bool = True,
    ) -> None:
        self.estimator = estimator
        self.guidance = guidance
        self.controller = controller
        self.b_thr = np.asarray(b_thr, dtype=float)
        self.limits = limits
        self.curve = curve
        self.dt = float(dt)
        self.voltage_source = voltage_source
        self.weights = None if weights is None else np.asarray(weights, dtype=float)
        self.use_feedforward = bool(use_feedforward)

        if self.dt <= 0.0:
            raise ValueError("dt pozitif olmalı")
        if curve is None and voltage is None and voltage_source is None:
            voltage = 0.0
        if curve is not None and voltage is None and voltage_source is None:
            raise ValueError(
                "itki eğrisi varken gerilim gerekir: `voltage` (sabit) ya da "
                "`voltage_source` (batarya) verin"
            )
        self._fixed_voltage = voltage
        self.feedforward = (
            feedforward_vertical(vehicle, env)
            if (use_feedforward and vehicle is not None and env is not None)
            else 0.0
        )
        if self.feedforward != 0.0:
            # İleri besleme kontrolcünün konfigürasyonuna yazılır, wrench'e
            # sonradan eklenmez: kaldırma kestirimi (`ff + ki·I`) ancak
            # kontrolcü ff'i bildiğinde anlamlıdır.
            controller.config = replace(controller.config, vertical_feedforward=self.feedforward)
        self.n_steps = 0
        self._freeze = np.zeros(6, dtype=bool)
        self._last_allocation = None

    def reset(self) -> None:
        self.controller.reset()
        for part in (self.estimator, self.guidance):
            fn = getattr(part, "reset", None)
            if callable(fn):
                fn()
        self.n_steps = 0
        self._freeze = np.zeros(6, dtype=bool)
        self._last_allocation = None

    @property
    def voltage(self) -> float:
        """Okunan batarya gerilimi (V). Sabitse konfigürasyondan gelir."""
        if self.voltage_source is not None:
            return float(self.voltage_source())
        return float(self._fixed_voltage or 0.0)

    @property
    def last_allocation(self):
        return self._last_allocation

    def step(self, t: float, bus: MeasurementBus) -> AutonomyOutput:
        self.n_steps += 1
        estimate = self.estimator.update(t, bus)
        # Araç durumu olmayan ölçümler (kamera tespiti, GPS fix durumu)
        # kestirimden geçmez; isteyen güdüm onları veri yolundan okur.
        observe = getattr(self.guidance, "observe", None)
        if callable(observe):
            observe(bus)
        reference = self.guidance.step(t, estimate)

        tau, channels = self.controller.step(estimate, reference, self.dt, freeze_axes=self._freeze)

        alloc = allocate(self.b_thr, tau, self.limits, weights=self.weights)
        self._last_allocation = alloc
        # Bir sonraki periyodun integralleri: yalnızca **karşılanamayan**
        # eksenler donar. Ölçülmüş bir gerçek, tahmin değil.
        self._freeze = alloc.short_axes()

        voltage = self.voltage
        if self.curve is not None:
            command = pwm_from_thrust(self.curve, alloc.f, voltage)
        else:
            command = alloc.f

        channels.update(
            {
                "alloc.f": alloc.f,
                "alloc.tau_achieved": alloc.tau_achieved,
                "alloc.residual": alloc.tau_residual,
                "alloc.saturated": alloc.saturated.astype(float),
                "alloc.freeze": self._freeze.astype(float),
                "est.z": np.array([np.nan if estimate.z is None else estimate.z]),
                "est.altitude": np.array(
                    [np.nan if estimate.altitude is None else estimate.altitude]
                ),
                "est.yaw": np.array([np.nan if estimate.yaw is None else estimate.yaw]),
                "est.v_b": (np.full(3, np.nan) if estimate.v_b is None else estimate.v_b[0:3]),
                "ref.depth": np.array([np.nan if reference.depth is None else reference.depth]),
                "ref.altitude": np.array(
                    [np.nan if reference.altitude is None else reference.altitude]
                ),
                "ref.yaw": np.array([np.nan if reference.yaw is None else reference.yaw]),
                "ref.surge": np.array([np.nan if reference.surge is None else reference.surge]),
            }
        )
        channels["cmd.voltage_used"] = np.array([voltage])

        # Kestirimci kendi kanallarını sunuyorsa (ESKF kovaryansı gibi)
        # kayda geçir. Kovaryansı raporlamamak, kestirimin yarısını
        # kaybetmek demektir: görev kararı belirsizliğe bakar.
        estimator_channels = getattr(self.estimator, "channels", None)
        if callable(estimator_channels):
            channels.update(estimator_channels())

        # Güdüm de kendi kanallarını sunabilir (görev fazı, çapraz yol
        # hatası, tespit durumu). Aynı gerekçe: karar verileni kaydetmek.
        guidance_channels = getattr(self.guidance, "channels", None)
        if callable(guidance_channels):
            channels.update(guidance_channels())

        if self.curve is None:
            command = np.asarray(command, dtype=float)
        else:
            command = np.clip(command, 1100.0, 1900.0)
        if self.curve is not None:
            channels["cmd.neutral_offset"] = command - NEUTRAL_PWM

        return AutonomyOutput(command=command, channels=channels)
