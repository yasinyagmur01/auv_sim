"""Batarya modeli -- itkiyi kapalı bir döngüye sokar (SIM_SPEC_2 3.2).

M4'te gerilim bir **girdi**ydi: `--voltage 16` verilir, itki eğrisi o satırdan
okunurdu. Gerçekte gerilim bir **durum**dur:

    V_bat = V_oc(SOC) − I_toplam · R_iç
    I_i   = P_i(f_i) / V_bat
    SOC   = SOC₀ − ∫I_toplam dt / Q

Bu bir geri besleme halkasıdır: itki çek -> akım artar -> gerilim düşer ->
itki eğrisi aşağı kayar -> aynı PWM daha az itki verir. Görev sonuna doğru
araç yavaşlar; açık döngü bir simülasyon bunu hiç göstermez.

**İtki -> güç.** Pervane disk teorisinden ideal indüklenmiş güç

    P_ideal = T^{3/2} / sqrt(2·ρ·A)

(`A` = pervane disk alanı). Gerçek güç buna verimle bölünür ve boşta
tüketim eklenir:

    P = T^{3/2} / (η · sqrt(2·ρ·A)) + P_boş

Bu, keyfi bir eğri uydurmaktan iyidir: üs 3/2 fiziktendir ve yük hücresi
tezgâh testiyle doğrulanabilir tek parametre `η`dir. **Yine de bir
yaklaşımdır**: pervane burulma kaybı, motor bakır kaybı ve ilerleme hızının
etkisi (karar 38) yoktur.

SOC ilerletmesi **dış döngüde** yapılır (M6a kuralı: `derivative()` saf
kalır). Gerilim kontrol periyodu boyunca sabit tutulur -- ZOH, komutla aynı
mantık.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

#: Saniye -> amper-saat dönüşümü.
SECONDS_PER_HOUR = 3600.0


@dataclass(frozen=True)
class ThrustPower:
    """İtki -> elektrik gücü dönüşümü (pervane disk teorisi).

    Attributes:
        disk_area: Pervane disk alanı (m²).
        efficiency: Toplam verim (motor + sürücü + pervane), (0, 1].
        idle_power: İtki sıfırken tüketilen güç (W) -- sürücü elektroniği.
        rho: Su yoğunluğu (kg/m³).
    """

    disk_area: float
    efficiency: float = 0.5
    idle_power: float = 0.0
    rho: float = 1000.0

    def __post_init__(self) -> None:
        if self.disk_area <= 0.0:
            raise ValueError("disk_area pozitif olmalı")
        if not 0.0 < self.efficiency <= 1.0:
            raise ValueError("efficiency (0, 1] aralığında olmalı")
        if self.idle_power < 0.0:
            raise ValueError("idle_power negatif olamaz")
        if self.rho <= 0.0:
            raise ValueError("rho pozitif olmalı")

    @property
    def coefficient(self) -> float:
        """`P = k·|T|^{3/2} + P_boş` içindeki `k`."""
        return 1.0 / (self.efficiency * np.sqrt(2.0 * self.rho * self.disk_area))

    def power(self, thrust) -> np.ndarray:
        """İtki vektöründen itici başına elektrik gücü (W).

        İşaretten bağımsızdır: geri itki de güç çeker. Verim asimetrisi
        (geri itkinin daha verimsiz olması) modellenmez.
        """
        t = np.abs(np.asarray(thrust, dtype=float))
        return self.coefficient * t**1.5 + self.idle_power

    def total_power(self, thrust) -> float:
        return float(np.sum(self.power(thrust)))


@dataclass(frozen=True)
class BatteryParams:
    """Batarya parametreleri.

    Attributes:
        capacity_ah: Nominal kapasite (Ah).
        soc_points: Artan SOC noktaları [0, 1].
        ocv_points: Her SOC'ta açık devre gerilimi (V).
        r_internal: İç direnç (Ω).
        max_current: Akım sınırı (A) ya da None. Aşılırsa güç kırpılır.
        min_voltage: Kesme gerilimi (V); altına inince itki sıfırlanır.
    """

    capacity_ah: float
    soc_points: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.1, 0.5, 0.9, 1.0]))
    ocv_points: np.ndarray = field(default_factory=lambda: np.array([12.8, 14.0, 15.4, 16.4, 16.8]))
    r_internal: float = 0.03
    max_current: float | None = None
    min_voltage: float = 12.0

    def __post_init__(self) -> None:
        soc = np.asarray(self.soc_points, dtype=float).reshape(-1)
        ocv = np.asarray(self.ocv_points, dtype=float).reshape(-1)
        if soc.size != ocv.size or soc.size < 2:
            raise ValueError("soc_points ve ocv_points aynı uzunlukta ve en az 2 elemanlı olmalı")
        if np.any(np.diff(soc) <= 0):
            raise ValueError("soc_points kesin artan olmalı")
        if np.any(np.diff(ocv) < 0):
            raise ValueError("ocv_points azalmamalı (SOC arttıkça gerilim düşmez)")
        if self.capacity_ah <= 0.0:
            raise ValueError("capacity_ah pozitif olmalı")
        if self.r_internal < 0.0:
            raise ValueError("r_internal negatif olamaz")
        soc.setflags(write=False)
        ocv.setflags(write=False)
        object.__setattr__(self, "soc_points", soc)
        object.__setattr__(self, "ocv_points", ocv)

    def ocv(self, soc: float) -> float:
        """Açık devre gerilimi (V). Tablo dışına **kırpılır**."""
        return float(np.interp(float(soc), self.soc_points, self.ocv_points))

    @property
    def capacity_coulomb(self) -> float:
        return float(self.capacity_ah) * SECONDS_PER_HOUR


class Battery:
    """Batarya durumu: SOC, gerilim, tüketilen enerji.

    Kullanım (dış döngüde):

        battery.update(thrust, dt)     # SOC ve gerilimi ilerlet
        sim_voltage = battery.voltage  # ZOH ile periyot boyunca sabit

    `voltage` yük altındaki uç gerilimidir ve itki eğrisine verilen değerdir.
    """

    __slots__ = ("params", "power_model", "soc", "_voltage", "_current", "energy_j", "charge_c")

    def __init__(self, params: BatteryParams, power_model: ThrustPower, soc0: float = 1.0) -> None:
        if not 0.0 <= soc0 <= 1.0:
            raise ValueError("soc0 [0, 1] aralığında olmalı")
        self.params = params
        self.power_model = power_model
        self.soc = float(soc0)
        self._current = 0.0
        self._voltage = params.ocv(soc0)
        self.energy_j = 0.0
        self.charge_c = 0.0

    def reset(self, soc0: float | None = None) -> None:
        """Determinizm için: koşu başında çağrılır."""
        if soc0 is not None:
            self.soc = float(soc0)
        self._current = 0.0
        self._voltage = self.params.ocv(self.soc)
        self.energy_j = 0.0
        self.charge_c = 0.0

    @property
    def voltage(self) -> float:
        """Yük altındaki uç gerilimi (V)."""
        return self._voltage

    @property
    def current(self) -> float:
        """O andaki toplam akım (A)."""
        return self._current

    def solve_operating_point(self, power_demand: float) -> tuple[float, float]:
        """Güç talebinden (W) uç gerilimi ve akımı çözer.

        `V·I = P` ve `V = V_oc − I·R` birlikte ikinci derece bir denklem verir:

            I·R·I − V_oc·I + P = 0   ->   I = (V_oc − sqrt(V_oc² − 4·R·P)) / (2R)

        Küçük kök alınır (fiziksel çalışma noktası). Diskriminant negatifse
        talep bataryanın verebileceği en büyük gücü (`V_oc²/4R`) aşıyordur;
        o durumda akım en büyük değerine (`V_oc/2R`) kırpılır ve gerilim
        `V_oc/2`ye düşer. Gerçek bir bataryada bu koruma devresinin
        kesmesine karşılık gelir.
        """
        v_oc = self.params.ocv(self.soc)
        r = float(self.params.r_internal)
        p = max(float(power_demand), 0.0)
        if r <= 0.0:
            return v_oc, (p / v_oc if v_oc > 0.0 else 0.0)
        disc = v_oc * v_oc - 4.0 * r * p
        if disc <= 0.0:
            current = v_oc / (2.0 * r)
        else:
            current = (v_oc - np.sqrt(disc)) / (2.0 * r)
        if self.params.max_current is not None:
            current = min(current, float(self.params.max_current))
        return float(v_oc - current * r), float(current)

    def update(self, thrust, dt: float) -> float:
        """SOC'u `dt` kadar ilerletir ve yeni uç gerilimini döner.

        Yalnızca dış döngüden çağrılır (M6a: `derivative()` saf kalır).
        """
        if dt < 0.0:
            raise ValueError("dt negatif olamaz")
        demand = self.power_model.total_power(thrust)
        voltage, current = self.solve_operating_point(demand)
        self.charge_c += current * dt
        self.energy_j += voltage * current * dt
        self.soc = float(np.clip(self.soc - current * dt / self.params.capacity_coulomb, 0.0, 1.0))
        self._voltage = voltage if voltage >= self.params.min_voltage else 0.0
        self._current = current
        return self._voltage

    @property
    def energy_wh(self) -> float:
        """Tüketilen elektrik enerjisi (Wh)."""
        return self.energy_j / SECONDS_PER_HOUR

    @property
    def depleted(self) -> bool:
        return self.soc <= 0.0 or self._voltage < self.params.min_voltage

    def voltage_source(self):
        """`Simulator(voltage=...)` için çağrılabilir.

        Tutulan gerilimi döner; `t`'yi kullanmaz, çünkü gerilim dış döngüde
        güncellenir ve periyot boyunca sabittir (ZOH).
        """

        def read(t: float) -> float:
            return self._voltage

        return read
