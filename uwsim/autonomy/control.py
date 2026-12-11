"""Kontrol katmanı: Oto İrtifa, Oto Kerteriz, derinlik, hız, yönelim (M8).

Şartname Madde 7.2.2 **Oto İrtifa** ve **Oto Kerteriz**'i zorunlu tutar.
Bu modül o iki halkayı ve onları destekleyen derinlik, ileri hız ve
roll/pitch sönümleme halkalarını kurar.

**Kademeli yapı.** Derinlik ve irtifa halkaları konumdan doğrudan kuvvet
üretmez; önce bir **hedef dikey hız** üretir, sonra bir hız halkası onu
kuvvete çevirir. Sebep: dikey hız sınırlanabilir (araç 0.5 m/s'den hızlı
dalmasın) ve hız halkası hidrodinamik sönümle doğrudan ilişkilidir,
dolayısıyla kazançları fizikten tahmin edilebilir. Tek kademeli bir PID'de
aynı sınırlamayı yapmak mümkün değildir.

**Yönelim halkalarında türev yerine ölçülen hız.** Roll ve pitch
sönümlemesi `kp·e − kd·ω_ölçülen` biçimindedir; açının sayısal türevi
**alınmaz**. İki sebep:

1. *Faz gecikmesi.* Türev filtresi (`tau_d`) kaçınılmazdır ama bedeli
   vardır. Ölçüm: `tau_d = 0.05` s ile pitch, 0.8 m/s ileri hızda ±9.4°
   genlikli kalıcı bir limit çevrimine giriyordu; kazancı artırmak
   **kötüleştiriyordu** (±15°). Filtre 1.64 rad/s'te ~5°, iticinin 0.15 s
   gecikmesi ~14° faz yiyordu ve kapalı döngü kazanç geçişinde (~6 rad/s)
   toplam gecikme faz marjını tüketiyordu. `tau_d = 0` ile çevrim tamamen
   kayboldu (her hızda 0.000°).
2. *Gürültü.* `tau_d = 0` gerçek sensörle kullanılamaz: açı gürültüsünün
   türevi `1/dt` ile büyür.

İkisini birden çözen yol, türev almamaktır: jiro açısal hızı **doğrudan
ölçer**. Ölçülen hız hem gecikmesiz hem de türevden çok daha az
gürültülüdür. `StateEstimate.rates` yoksa halka filtreli türeve düşer ve
bunu `ctrl.*_rate_fallback` kanalıyla **bildirir**.

**Kaldırma ileri beslemesi -- M5 bulgusunun doğrudan karşılığı.**
M5 şunu ölçtü: derinlik sapmasının σ'sının **%99'u** ağırlık/kaldırma
belirsizliğinden geliyor ve net kuvvetin (≈ −2 N) **işareti bile** belirsiz
(hacimde %3 -> B'de ±6.8 N). Bu, kontrolcü açısından şu demektir: dikey
eksende büyüklüğü ve yönü bilinmeyen sabit bir bozucu var. Çözüm, dikey hız
halkasının integral terimini bir **bias gözlemcisi** olarak açıkça
raporlamaktır (`BuoyancyObserver`): yakınsadığı değer net kaldırmanın
kestirimidir ve T28 bunu ±6.8 N bandının her yerinde sınar.

**Anti-windup.** Dağıtım bir ekseni karşılayamadığında o eksenin
integrali **dondurulur**. Dondurulmazsa araç yüzeye dayanıp dikey itki
doyarken integral büyür ve araç serbest kaldığında fırlar. Donma sinyali
dağıtımdan gelir, kontrolcünün tahmininden değil -- M7 artığı bu yüzden
bildirir.

Donma **eksen başınadır** (`AllocationResult.short_axes`). Küresel tek bir
bayrak kullanmak iki hatayı birden yapar: ileri hız doyduğu için kerteriz
integralini dondurur, ve eşik mutlak seçilirse düzenlileştirme artığı
yüzünden bütün integralleri kalıcı olarak kapatır.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from uwsim.sensors.ahrs import wrap_angle


@dataclass(frozen=True)
class PidGains:
    """PID kazançları ve türev filtresi.

    Attributes:
        kp, ki, kd: Oransal, integral, türev kazançları.
        tau_d: Türev filtresinin zaman sabiti (s). 0 = filtre yok; **gerçek
            bir sistemde 0 kullanılmaz**, çünkü ölçüm gürültüsünün türevi
            gürültüyü `1/dt` ile yükseltir.
        i_limit: İntegral teriminin mutlak sınırı (çıkış biriminde).
    """

    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    tau_d: float = 0.0
    i_limit: float = float("inf")

    def __post_init__(self) -> None:
        if self.tau_d < 0.0:
            raise ValueError("tau_d negatif olamaz")
        if self.i_limit <= 0.0:
            raise ValueError("i_limit pozitif olmalı")


class Pid:
    """Ayrık PID: koşullu integral, filtrelenmiş türev, çıkış sınırı.

    Türev **ölçüm üzerinden** alınır (hata üzerinden değil): referans
    basamak yaptığında hata türevi sonsuza gider ("derivative kick") ve
    çıkış bir anda doyar.
    """

    __slots__ = ("gains", "out_min", "out_max", "_i", "_prev_meas", "_d", "_started")

    def __init__(self, gains: PidGains, out_min: float = -np.inf, out_max: float = np.inf) -> None:
        if out_max <= out_min:
            raise ValueError("out_max > out_min olmalı")
        self.gains = gains
        self.out_min = float(out_min)
        self.out_max = float(out_max)
        self.reset()

    def reset(self) -> None:
        self._i = 0.0
        self._d = 0.0
        self._prev_meas = 0.0
        self._started = False

    @property
    def integral(self) -> float:
        """İntegral terimi (çıkış biriminde) -- bias gözlemcisi olarak okunur."""
        return self._i

    def set_integral(self, value: float) -> None:
        """İntegrali doğrudan kurar (ön bilgiyle sıcak başlatma)."""
        self._i = float(np.clip(value, -self.gains.i_limit, self.gains.i_limit))

    def step(self, setpoint: float, measurement: float, dt: float, freeze: bool = False) -> float:
        """Bir kontrol periyodu.

        Args:
            setpoint: Referans.
            measurement: Ölçüm.
            dt: Kontrol periyodu (s).
            freeze: `True` ise integral ilerletilmez (anti-windup). Çağıran
                bunu dağıtım artığından türetir.
        """
        g = self.gains
        error = float(setpoint) - float(measurement)

        if not self._started:
            self._prev_meas = float(measurement)
            self._started = True

        if g.kd != 0.0:
            raw = (float(measurement) - self._prev_meas) / dt
            if g.tau_d > 0.0:
                alpha = dt / (g.tau_d + dt)
                self._d += alpha * (raw - self._d)
            else:
                self._d = raw
        self._prev_meas = float(measurement)

        unsat = g.kp * error + g.ki * self._i - g.kd * self._d
        out = float(np.clip(unsat, self.out_min, self.out_max))

        if g.ki != 0.0 and not freeze:
            # Koşullu integrasyon: çıkış doymuşsa ve hata doymayı derinleştiren
            # yöndeyse integral ilerletilmez.
            pushing_further = (out >= self.out_max and error > 0.0) or (
                out <= self.out_min and error < 0.0
            )
            if not pushing_further:
                self._i = float(np.clip(self._i + error * dt, -g.i_limit, g.i_limit))
        return out


@dataclass
class StateEstimate:
    """Kontrolcünün gördüğü durum -- **kestirim**, gerçek değil.

    Eksik alanlar `None`'dır: ölçüm yoksa kontrolcü bunu bilmek ve o halkayı
    devre dışı bırakmak zorundadır. Son değeri sessizce sürdürmek (sticky)
    en sinsi hata kaynağıdır.
    """

    t: float = 0.0
    z: float | None = None
    altitude: float | None = None
    roll: float | None = None
    pitch: float | None = None
    yaw: float | None = None
    rates: np.ndarray | None = None
    v_b: np.ndarray | None = None
    p_xy: np.ndarray | None = None
    net_buoyancy: float | None = None

    @property
    def has_attitude(self) -> bool:
        return self.roll is not None and self.pitch is not None and self.yaw is not None


@dataclass
class ControlReference:
    """Güdüm katmanının kontrolcüye verdiği referanslar.

    `depth` ve `altitude` birbirini dışlar: ikisi de verilirse irtifa
    kazanır (zemine çarpmamak derinlik tutmaktan önemlidir) ve bu seçim
    kayda geçer.
    """

    depth: float | None = None
    altitude: float | None = None
    yaw: float | None = None
    surge: float | None = 0.0
    roll: float = 0.0
    pitch: float = 0.0

    @property
    def vertical_mode(self) -> str:
        if self.altitude is not None:
            return "altitude"
        if self.depth is not None:
            return "depth"
        return "idle"


#: Kontrolcünün ürettiği wrench bileşenlerinin indeksleri.
IDX_X, IDX_Y, IDX_Z, IDX_K, IDX_M, IDX_N = range(6)


@dataclass
class ControllerConfig:
    """Bütün halkaların kazançları ve sınırları.

    Varsayılanlar örnek araç (23 kg, `d_lin_w ≈ 8`, `d_quad_w ≈ 84`) için
    elle kaba ayarlanmıştır; gerçek ayar `verify/linearize.py` ile marjlara
    bakılarak yapılır (T26).
    """

    #: Derinlik -> hedef dikey hız (m/s per m) ve hız sınırı.
    depth_kp: float = 0.6
    depth_rate_limit: float = 0.5
    #: İrtifa -> hedef dikey hız.
    altitude_kp: float = 0.6
    altitude_rate_limit: float = 0.5
    #: Dikey hız -> τ_Z.
    heave: PidGains = field(
        default_factory=lambda: PidGains(kp=180.0, ki=60.0, kd=10.0, tau_d=0.1, i_limit=120.0)
    )
    heave_limit: float = 200.0
    #: Kerteriz -> hedef yaw hızı (rad/s per rad) ve sınır.
    #:
    #: `yaw_kp = 4.0` keyfi değil: araç yön olarak **kararsızdır** ve
    #: `verify/linearize.py` büyüme oranını `≈ 2.1·u` 1/s ölçer (0.8 m/s'te
    #: 1.69 1/s). Halka bant genişliği kararsız modun en az iki katı olmak
    #: zorundadır. İlk denemedeki 1.2 rad/s yetersizdi: kerteriz ±2.3°
    #: genlikli kalıcı bir salınımda kalıyordu.
    yaw_kp: float = 4.0
    yaw_rate_limit: float = 0.8
    #: Yaw hızı -> τ_N.
    yaw_rate: PidGains = field(
        default_factory=lambda: PidGains(kp=25.0, ki=8.0, kd=2.0, tau_d=0.1, i_limit=20.0)
    )
    yaw_limit: float = 35.0
    #: İleri hız -> τ_X.
    surge: PidGains = field(
        default_factory=lambda: PidGains(kp=120.0, ki=30.0, kd=0.0, i_limit=120.0)
    )
    surge_limit: float = 140.0
    #: Roll/pitch sönümleme: `kp·e − kd·ω_ölçülen`. `kd` ölçülen hıza
    #: uygulanır, açının türevine değil (bkz. modül başlığı).
    roll: PidGains = field(default_factory=lambda: PidGains(kp=12.0, kd=6.0, tau_d=0.02))
    pitch: PidGains = field(default_factory=lambda: PidGains(kp=25.0, kd=12.0, tau_d=0.02))
    roll_limit: float = 25.0
    pitch_limit: float = 20.0
    #: Dikey eksende sabit ileri besleme (N, gövde +Z). `feedforward_vertical`
    #: ile parametrelerden hesaplanır. Kontrolcünün **içinde** durur, çünkü
    #: net kaldırma kestirimi `ff + ki·I` olarak ancak burada tek bir tutarlı
    #: büyüklük hâline gelir.
    vertical_feedforward: float = 0.0
    #: Ölçümün en fazla bu kadar eski olmasına izin verilir (s).
    max_age: float = 0.5


class VehicleController:
    """Kademeli kontrolcü: kestirim + referans -> wrench komutu.

    Çıkış **wrench**tir (6,), PWM değil: dağıtım ayrı bir katmandır
    (SIM_SPEC 4.7'nin "ters dağıtım kontrolcü tarafıdır" ayrımı).
    """

    def __init__(self, config: ControllerConfig | None = None) -> None:
        self.config = config or ControllerConfig()
        c = self.config
        self.heave = Pid(c.heave, -c.heave_limit, c.heave_limit)
        self.yaw_rate = Pid(c.yaw_rate, -c.yaw_limit, c.yaw_limit)
        self.surge = Pid(c.surge, -c.surge_limit, c.surge_limit)
        self.roll = Pid(c.roll, -c.roll_limit, c.roll_limit)
        self.pitch = Pid(c.pitch, -c.pitch_limit, c.pitch_limit)
        self._last = {}

    def reset(self) -> None:
        for loop in (self.heave, self.yaw_rate, self.surge, self.roll, self.pitch):
            loop.reset()
        self._last = {}

    @property
    def estimated_net_buoyancy(self) -> float:
        """Net kaldırma kestirimi `B − W` (N), ileri besleme **dahil**.

        Türetme. Denge noktasında `w = 0` ve `w_cmd = 0` olduğundan dikey
        halkanın oransal ve türev terimleri sıfırlanır; uygulanan toplam
        dikey kuvvet `τ_Z = ff + ki·I`'dir. Denge için bu kuvvetin
        hidrostatiği tam dengelemesi gerekir, yani `τ_Z = B − W`. Dolayısıyla

            B − W  ≈  ff + ki·I

        **İleri besleme dahil edilmek zorundadır.** İlk yazımda yalnızca
        `−ki·I` döndürülüyordu; ileri besleme doğruyken integral sıfıra
        gittiği için kestirim de sıfıra gidiyordu -- yani "net kaldırma yok"
        diyordu. Doğru parçalanma: ileri besleme parametrelerin söylediği,
        integral ise **parametrelerin yanlış olduğu kadarı**. M5 hacimdeki
        %3 belirsizliğin B'de ±6.8 N ettiğini ölçtü; integralin yakınsadığı
        değer tam o hatadır (T28).
        """
        return self.config.vertical_feedforward + self.config.heave.ki * self.heave.integral

    @staticmethod
    def _attitude(
        loop: Pid,
        gains: PidGains,
        limit: float,
        setpoint: float,
        angle: float,
        rate: float | None,
        dt: float,
        freeze: bool,
        ch: dict,
        name: str,
    ) -> float:
        """`kp·e − kd·ω_ölçülen`; ölçülen hız yoksa filtreli türeve düşer.

        İntegral **yoktur**: roll ve pitch için referans 0'dır ve sabit bir
        moment bozucusu beklenmez (araç ağırlık merkezi altındaki kaldırma
        merkeziyle kendiliğinden doğrulur). `ki != 0` verilmesi sessizce yok
        sayılmaz, hata verir.
        """
        if gains.ki != 0.0:
            raise ValueError(
                f"{name} halkasında ki={gains.ki} verildi; yönelim halkaları "
                f"integral kullanmaz (referans 0 ve sabit bozucu yok). "
                f"Sapma varsa kaynağı ağırlık dağılımıdır, integral değil."
            )
        if rate is None:
            ch[f"ctrl.{name}_rate_fallback"] = 1.0
            return loop.step(setpoint, angle, dt, freeze)
        error = float(setpoint) - float(angle)
        out = gains.kp * error - gains.kd * float(rate)
        return float(np.clip(out, -limit, limit))

    def step(
        self,
        estimate: StateEstimate,
        reference: ControlReference,
        dt: float,
        freeze_axes=None,
    ) -> tuple[np.ndarray, dict]:
        """Bir kontrol periyodu.

        Args:
            estimate: Durum kestirimi.
            reference: Güdümün verdiği referanslar.
            dt: Kontrol periyodu (s).
            freeze_axes: (6,) bool -- dağıtımın karşılayamadığı eksenler.
                O eksenlerin integrali ilerletilmez. None = hiçbiri.

        Returns:
            (τ (6,), kanallar). Kanallar hangi halkanın ne yaptığını
            raporlar; hata ayıklamanın birincil aracı budur (SIM_SPEC 2.4'ün
            kuvvet dökümü ilkesinin kontrol tarafına uzantısı).
        """
        tau = np.zeros(6)
        ch: dict[str, float] = {}
        c = self.config
        frozen = (
            np.zeros(6, dtype=bool)
            if freeze_axes is None
            else np.asarray(freeze_axes, dtype=bool).reshape(6)
        )

        # --- dikey: Oto İrtifa (öncelikli) ya da derinlik tutma ---
        mode = reference.vertical_mode
        w_cmd = 0.0
        if mode == "altitude" and estimate.altitude is not None:
            error = float(reference.altitude) - estimate.altitude
            # İrtifa artmalıysa yukarı çıkmak gerekir: NED'de w negatif.
            w_cmd = float(
                np.clip(-c.altitude_kp * error, -c.altitude_rate_limit, c.altitude_rate_limit)
            )
        elif mode == "depth" and estimate.z is not None:
            error = float(reference.depth) - estimate.z
            w_cmd = float(np.clip(c.depth_kp * error, -c.depth_rate_limit, c.depth_rate_limit))
        elif mode != "idle":
            # Referans var ama ölçüm yok: halka susar ve bunu bildirir.
            ch["ctrl.vertical_blind"] = 1.0

        w_meas = 0.0 if estimate.v_b is None else float(estimate.v_b[2])
        tau[IDX_Z] = (
            self.heave.step(w_cmd, w_meas, dt, freeze=frozen[IDX_Z]) + c.vertical_feedforward
        )
        ch["ctrl.w_cmd"] = w_cmd
        ch["ctrl.w_meas"] = w_meas
        ch["ctrl.buoyancy_est"] = self.estimated_net_buoyancy
        ch["ctrl.tau_Z_ff"] = c.vertical_feedforward

        # --- kerteriz: Oto Kerteriz ---
        r_cmd = 0.0
        if reference.yaw is not None and estimate.yaw is not None:
            yaw_error = wrap_angle(float(reference.yaw) - estimate.yaw)
            r_cmd = float(np.clip(c.yaw_kp * yaw_error, -c.yaw_rate_limit, c.yaw_rate_limit))
            ch["ctrl.yaw_error"] = yaw_error
        r_meas = 0.0 if estimate.rates is None else float(estimate.rates[2])
        tau[IDX_N] = self.yaw_rate.step(r_cmd, r_meas, dt, freeze=frozen[IDX_N])
        ch["ctrl.r_cmd"] = r_cmd

        # --- ileri hız ---
        if reference.surge is not None and estimate.v_b is not None:
            tau[IDX_X] = self.surge.step(
                float(reference.surge), float(estimate.v_b[0]), dt, frozen[IDX_X]
            )
            ch["ctrl.u_meas"] = float(estimate.v_b[0])

        # --- roll/pitch sönümleme: ölçülen hızla ---
        if estimate.roll is not None:
            tau[IDX_K] = self._attitude(
                self.roll,
                c.roll,
                c.roll_limit,
                reference.roll,
                estimate.roll,
                None if estimate.rates is None else float(estimate.rates[0]),
                dt,
                frozen[IDX_K],
                ch,
                "roll",
            )
        if estimate.pitch is not None:
            tau[IDX_M] = self._attitude(
                self.pitch,
                c.pitch,
                c.pitch_limit,
                reference.pitch,
                estimate.pitch,
                None if estimate.rates is None else float(estimate.rates[1]),
                dt,
                frozen[IDX_M],
                ch,
                "pitch",
            )

        ch["ctrl.tau_X"] = tau[IDX_X]
        ch["ctrl.tau_Z"] = tau[IDX_Z]
        ch["ctrl.tau_K"] = tau[IDX_K]
        ch["ctrl.tau_M"] = tau[IDX_M]
        ch["ctrl.tau_N"] = tau[IDX_N]
        ch["ctrl.mode"] = {"idle": 0.0, "depth": 1.0, "altitude": 2.0}[mode]
        self._last = ch
        return tau, ch


def feedforward_vertical(vehicle, env, v_sub: float | None = None) -> float:
    """Net kaldırmayı dengeleyen sabit ileri besleme (N, gövde +Z yönünde).

    `W − B` pozitifse araç batar ve kontrolcünün yukarı (−Z) kuvvet
    uygulaması gerekir; bu fonksiyon doğrudan `τ_Z` bileşenine eklenecek
    değeri döner: `τ_Z_ff = −(W − B) = B − W`.

    **Uyarı.** Bu, parametrelerin doğru olduğunu varsayar. M5'in ölçtüğü
    duruma göre hacimdeki %3 belirsizlik B'de ±6.8 N demektir, yani bu ileri
    beslemenin kendisi ±6.8 N yanlış olabilir -- net kuvvet ≈ −2 N
    olduğundan **işareti bile** yanlış olabilir. O yüzden ileri besleme tek
    başına yetmez; `VehicleController`ın integral terimi kalan kısmı
    kapatmak zorundadır (T28).
    """
    w = vehicle.weight(env.g)
    b = vehicle.buoyancy(env.rho, env.g, v_sub)
    return float(b - w)


def tilt_from_euler(roll: float, pitch: float) -> float:
    """Dikeyden toplam sapma (rad) -- `cos(tilt) = cos φ·cos θ`."""
    return float(math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))))
