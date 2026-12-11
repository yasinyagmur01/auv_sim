"""Kestirim: veri yolundan durum kestirimi.

`DirectEstimator` (M8) füzyon yapmaz: her büyüklüğü onu doğrudan ölçen
kanaldan okur. İki işe yarar:

1. **Kontrolcüyü izole eder.** İdeal sensörlerle kullanıldığında kontrolcü
   mükemmel durumla sınanır -- ama yığın hâlâ yalnızca veri yolunu görür,
   yani T16 ihlal edilmez. Kontrol ile kestirim aynı anda devreye girerse
   bir salınımın hangisinden geldiği ayırt edilemez.
2. **Kestirimin ne eklediğini ölçülebilir kılar.** M9'un ESKF'si bu
   taban çizgisinin üstüne ne koyduğunu gösterir (T30).

Füzyon **yapmasa da** iki gerçek dönüşüm yapar, çünkü bunlar sensörün değil
kestirimcinin işidir:

* **Altimetre eğik mesafe ölçer**; dikey irtifa `h = r·cos(tilt)`.
  Yönelim bilgisi gerektirir, o yüzden sensör bunu yapamaz (karar 84).
* **DVL kol etkisi**: DVL gövde orijninde değilse `ω × r` çıkarılmalıdır.

Eksik ölçüm `None` kalır; son değer sessizce sürdürülmez (karar 85).
"""

from __future__ import annotations

import numpy as np

from uwsim.autonomy.control import StateEstimate, tilt_from_euler
from uwsim.core.bus import MeasurementBus


class DirectEstimator:
    """Ölçümleri doğrudan durum kestirimine eşler (füzyon yok).

    Args:
        depth_channel: Derinlik kanalı adı.
        ahrs_channel: AHRS kanal öneki (`<ön>.euler`, `<ön>.rate`).
        altimeter_channel: Altimetre kanalı.
        dvl_channel: DVL yer referanslı hız kanalı.
        gnss_channel: GNSS yatay konum kanalı.
        dvl_position: DVL'nin gövde çerçevesindeki konumu (kol etkisi için).
        max_age: Ölçümün en fazla bu kadar eski olmasına izin verilir (s).
        tilt_correct_altitude: Altimetre okumasını `cos(tilt)` ile dikeye
            çevir. `False` yapmak, eğik araçta irtifanın **fazla** okunması
            demektir ve T25'te bu fark görünür.
    """

    def __init__(
        self,
        depth_channel: str = "depth",
        ahrs_channel: str = "ahrs",
        altimeter_channel: str = "altimeter",
        dvl_channel: str = "dvl.ground",
        gnss_channel: str = "gnss",
        dvl_position=None,
        max_age: float = 0.5,
        tilt_correct_altitude: bool = True,
    ) -> None:
        self.depth_channel = depth_channel
        self.ahrs_channel = ahrs_channel
        self.altimeter_channel = altimeter_channel
        self.dvl_channel = dvl_channel
        self.gnss_channel = gnss_channel
        self.dvl_position = None if dvl_position is None else np.asarray(dvl_position, float)
        self.max_age = float(max_age)
        self.tilt_correct_altitude = bool(tilt_correct_altitude)

    def reset(self) -> None:
        """Durum taşımaz; arayüz uyumluluğu için."""

    def update(self, t: float, bus: MeasurementBus) -> StateEstimate:
        est = StateEstimate(t=float(t))
        age = self.max_age

        z = bus.value(self.depth_channel, max_age=age)
        if z is not None:
            est.z = float(z[0])

        euler = bus.value(f"{self.ahrs_channel}.euler", max_age=age)
        if euler is not None:
            est.roll, est.pitch, est.yaw = (float(v) for v in euler)

        rates = bus.value(f"{self.ahrs_channel}.rate", max_age=age)
        if rates is not None:
            est.rates = np.asarray(rates, dtype=float).copy()

        vel = bus.value(self.dvl_channel, max_age=age)
        if vel is not None:
            v_b = np.asarray(vel, dtype=float).copy()
            if self.dvl_position is not None and est.rates is not None:
                v_b = v_b - np.cross(est.rates, self.dvl_position)
            est.v_b = v_b

        rng = bus.value(self.altimeter_channel, max_age=age)
        if rng is not None:
            slant = float(rng[0])
            if self.tilt_correct_altitude and est.roll is not None and est.pitch is not None:
                est.altitude = slant * np.cos(tilt_from_euler(est.roll, est.pitch))
            else:
                est.altitude = slant

        pos = bus.value(self.gnss_channel, max_age=age)
        if pos is not None:
            est.p_xy = np.asarray(pos, dtype=float).copy()

        return est
