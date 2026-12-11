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

    def operating_point_for_pwm(self, curve, pwm) -> tuple[float, float, np.ndarray]:
        """Sabit PWM'de gerilim, akım ve itkiyi **eş anlı** çözer.

        İtki ve gerilim aynı anda birbirine bağlıdır:

            f = eğri(pwm, V)     ve     V = V_oc − I(P(f))·R

        İlk yazımda bu iki denklem bir adım gecikmeyle sırayla
        güncelleniyordu (önce `f`, sonra `V`) ve sonuç **salındı**: T21
        monoton azalma testi `[−7.58, +2.61, −1.75, +0.26, ...]` gibi işaret
        değiştiren farklar gösterdi. Sebep cebirsel bir halkayı açık
        (explicit) çözmekti; itki düşünce akım düşer, gerilim toparlanır,
        itki yeniden yükselir.

        Çözüm: `g(V) = V − (V_oc − I(P(eğri(pwm, V)))·R` fonksiyonunun
        kökü. `V` arttıkça itki artar, güç artar, akım artar, sağ taraf
        düşer; dolayısıyla `g` **kesin artandır** ve ikili arama kökü
        garantili bulur. Newton'a gerek yok, eğri parçalı doğrusal
        olduğundan türev süreksizdir.

        Returns:
            (gerilim, akım, itki vektörü).
        """
        v_oc = self.params.ocv(self.soc)

        def residual(v: float) -> float:
            f = np.asarray(curve(pwm, v), dtype=float)
            _, current = self.solve_operating_point(self.power_model.total_power(f))
            return v - (v_oc - current * self.params.r_internal)

        if residual(0.0) > 0.0:
            # Boşta bile talep bataryayı aşıyor: koruma noktası.
            voltage, current = self.solve_operating_point(float("inf"))
            return voltage, current, np.asarray(curve(pwm, voltage), dtype=float)

        lo, hi = 0.0, v_oc
        for _ in range(80):
            mid = 0.5 * (lo + hi)
            if residual(mid) < 0.0:
                lo = mid
            else:
                hi = mid
        voltage = 0.5 * (lo + hi)
        thrust = np.asarray(curve(pwm, voltage), dtype=float)
        _, current = self.solve_operating_point(self.power_model.total_power(thrust))
        return voltage, current, thrust

    def update_from_pwm(self, curve, pwm, dt: float) -> tuple[float, np.ndarray]:
        """Eş anlı çalışma noktasını çözer, SOC'u ilerletir.

        `update`ten farkı: itki **verilmez**, PWM'den çözülür. Kapalı
        döngüde doğru olan budur -- otonomi PWM komut eder, üretilen itki
        o anki gerilime bağlıdır.
        """
        if dt < 0.0:
            raise ValueError("dt negatif olamaz")
        voltage, current, thrust = self.operating_point_for_pwm(curve, pwm)
        self.charge_c += current * dt
        self.energy_j += voltage * current * dt
        self.soc = float(np.clip(self.soc - current * dt / self.params.capacity_coulomb, 0.0, 1.0))
        self._voltage = voltage if voltage >= self.params.min_voltage else 0.0
        self._current = current
        return self._voltage, thrust

    def voltage_source(self):
        """Tutulan gerilimi dönen çağrılabilir.

        `t` **isteğe bağlıdır** ve kullanılmaz: gerilim dış döngüde
        güncellenir ve kontrol periyodu boyunca sabittir (ZOH). İki ayrı
        çağıran var ve sözleşmeleri farklı -- `Simulator(voltage=...)` onu
        `voltage(t)` diye çağırır, otonomi ise `voltage()` diye. Aynı
        nesnenin ikisine de hizmet etmesi gerekir, yoksa gerilim
        kaynaklarından biri bağlanmadan kalır.
        """

        def read(t: float | None = None) -> float:
            return self._voltage

        return read


class BatteryPlant:
    """Bataryayı `run_closed_loop`un **fizik tarafı** kancası olarak sarar.

    Gerilim bir fizik durumudur, otonominin değil: araç ne komut ederse
    etsin batarya boşalır ve gerilim düşer. İlk yazımda batarya
    `ControlAutonomy` içinde güncelleniyordu; bu, hem komut edilen itkiyi
    (gerçekleşeni değil) kullanmak hem de otonomiye ait olmayan bir durumu
    ona vermek demekti. Doğru yer burası: ZOH'un **tuttuğu** komutla, her
    kontrol periyodunda bir kez.
    """

    def __init__(self, battery: Battery, curve, soc0: float | None = None) -> None:
        self.battery = battery
        self.curve = curve
        self.soc0 = soc0
        self.history: list[tuple[float, float, float]] = []

    def reset(self) -> None:
        self.battery.reset(self.soc0)
        self.history = []

    @property
    def voltage(self) -> float:
        return self.battery.voltage

    def voltage_source(self):
        return self.battery.voltage_source()

    def step(self, t: float, dt: float, command, state, sim) -> dict:
        """Bir kontrol periyodu; kaydedilecek kanalları döner."""
        voltage, thrust = self.battery.update_from_pwm(self.curve, command, dt)
        self.history.append((float(t), voltage, self.battery.soc))
        return {
            "batt.voltage": np.array([voltage]),
            "batt.soc": np.array([self.battery.soc]),
            "batt.current": np.array([self.battery.current]),
            "batt.energy_wh": np.array([self.battery.energy_wh]),
            "batt.thrust_available": thrust,
        }
