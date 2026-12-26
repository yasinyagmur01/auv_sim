"""Gerçek zamanlı kip ve köprü arayüzü.

Donanım yok, ama arayüz **şimdi** kapatılır. Bunun nedeni SIM_SPEC 0.8:
çekirdek ROS'a bağımlı kalmaz. Burada yalnızca ad eşlemesi ve zamanlama
var; hiçbir ROS ya da MAVLink paketi içe aktarılmaz ve bu dosya onlar
kurulu olmadan da çalışır. Gerçek köprü, bu eşlemeyi okuyan ayrı bir
pakettir.

**Neyi iddia etmiyoruz:** bu bir HIL (donanım-içinde-döngü) altyapısı
değildir. Gerçek saat kayması, veri yolu doygunluğu, yazılım
çökmesi/yeniden başlaması modellenmiyor (SIM_SPEC_2 §8.6). Burada
kapatılan şey yalnızca **arayüz sözleşmesi**: hangi kanal hangi topic
adına, hangi MAVLink mesajına karşılık gelir.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

#: ROS 2 topic eşlemesi. Kanal adı -> (topic, mesaj tipi).
#: Adlar REP-105 ve ArduSub'ın yerleşik adlarıyla uyumlu seçildi.
ROS2_TOPICS: dict[str, tuple[str, str]] = {
    "truth.p_n": ("/uwsim/truth/pose", "geometry_msgs/msg/PoseStamped"),
    "truth.nu": ("/uwsim/truth/twist", "geometry_msgs/msg/TwistStamped"),
    "imu.gyro": ("/uwsim/imu/data_raw", "sensor_msgs/msg/Imu"),
    "imu.accel": ("/uwsim/imu/data_raw", "sensor_msgs/msg/Imu"),
    "depth": ("/uwsim/depth", "sensor_msgs/msg/FluidPressure"),
    "dvl.ground": ("/uwsim/dvl/twist", "geometry_msgs/msg/TwistWithCovarianceStamped"),
    "altimeter": ("/uwsim/altimeter", "sensor_msgs/msg/Range"),
    "mag.field": ("/uwsim/mag", "sensor_msgs/msg/MagneticField"),
    "gnss": ("/uwsim/gps/fix", "sensor_msgs/msg/NavSatFix"),
    "akis.ground": ("/uwsim/flow/twist", "geometry_msgs/msg/TwistWithCovarianceStamped"),
    "buoy": ("/uwsim/buoy/fix", "sensor_msgs/msg/NavSatFix"),
    "nav.p_n": ("/uwsim/nav/pose", "geometry_msgs/msg/PoseWithCovarianceStamped"),
    "cmd.pwm": ("/uwsim/cmd/pwm", "mavros_msgs/msg/OverrideRCIn"),
    "mission.phase": ("/uwsim/mission/phase", "std_msgs/msg/String"),
}

#: ArduSub SITL MAVLink eşlemesi. Kanal adı -> (mesaj, alan).
MAVLINK_MESSAGES: dict[str, tuple[str, str]] = {
    "imu.gyro": ("HIL_SENSOR", "xgyro,ygyro,zgyro"),
    "imu.accel": ("HIL_SENSOR", "xacc,yacc,zacc"),
    "mag.field": ("HIL_SENSOR", "xmag,ymag,zmag"),
    "depth.pressure": ("HIL_SENSOR", "abs_pressure"),
    "gnss": ("HIL_GPS", "lat,lon,alt"),
    "truth.p_n": ("HIL_STATE_QUATERNION", "lat,lon,alt"),
    "truth.q": ("HIL_STATE_QUATERNION", "attitude_quaternion"),
    "cmd.pwm": ("RC_CHANNELS_OVERRIDE", "chan1_raw..chan8_raw"),
    # ArduSub'un DVL yolu **delta-konum**dur, hız değil: `VISION_POSITION_DELTA`
    # (ArduSub 4.1-beta ve sonrası; `ardusub.com/developers/dvl-integration.html`,
    # artık arşiv). Copter tarafında `VISION_SPEED_ESTIMATE` ve
    # `VISION_POSITION_ESTIMATE` var ve `VISO_TYPE 2` ile kullanılıyor, ama
    # ArduSub o yolu desteklemiyor -- köprüden `VISION_SPEED_ESTIMATE`
    # yollamak sessizce hiçbir şey yapmazdı. Hız yardımı (DVL ya da görsel)
    # bu yüzden delta-konuma çevrilerek gönderilir.
    # Gereken parametreler: `VISO_TYPE 1`, `AHRS_EKF_TYPE 3`, `EK3_ENABLE 1`,
    # `EK2_ENABLE 0`, `EK3_SRC1_POSXY 6`, `EK3_SRC1_VELXY 6` (6 = ExternalNav).
    # Doğrulama: QGC'de `EKF3 IMU0 FUSING ODOMETRY` görülmeden POSHOLD'a
    # geçilmez. Üreticinin kendi uyarısı: "DVL entegrasyonu BETA aşamasında".
    "dvl.ground": ("VISION_POSITION_DELTA", "position_delta,angle_delta,time_delta_usec"),
    "akis.ground": ("VISION_POSITION_DELTA", "position_delta,angle_delta,time_delta_usec"),
    # Şamandıranın fix'i araca **dışarıdan** gelen bir GPS'tir, aracın kendi
    # alıcısı değil: `GPS_INPUT` tam bu iş içindir (HIL_GPS ise HIL kipine
    # aittir ve gerçek uçuşta kullanılmaz). Saha tuzağı: UGPS2 + DVL
    # birlikteyken harici GPS EKF3'te kapatılmazsa `MAV_CMD_DP_SET_MODE
    # command failed` alınıyor (Blue Robotics forumu, kaynak 45).
    "buoy": ("GPS_INPUT", "lat,lon,hdop,horiz_accuracy"),
}

#: Simüle veri yasağı (şartname madde 7.3.1, 7.3.2.3). Köprüden çıkan
#: her mesaj bu etiketi taşır; `uwsim` yarışma yazılımına hiç
#: aktarılmaz.
SOURCE_TAG = "sim"


class BridgeMappingError(KeyError):
    """Köprü eşlemesinde olmayan bir kanal istendi."""


def ros2_topic(channel: str) -> tuple[str, str]:
    """Kanalın ROS 2 topic adı ve mesaj tipi.

    Bilinmeyen kanal **hata verir**: sessizce bir ad uydurmak, köprünün
    bir şeyi yayınladığı ama kimsenin dinlemediği bir duruma yol açar.
    """
    try:
        return ROS2_TOPICS[channel]
    except KeyError as exc:
        raise BridgeMappingError(
            f"kanal {channel!r} ROS 2 eşlemesinde yok. Eşlemeyi genişlet "
            f"(uwsim/io/bridge.py) ya da bu kanalı köprüden çıkarma."
        ) from exc


def mavlink_message(channel: str) -> tuple[str, str]:
    """Kanalın ArduSub MAVLink mesajı ve alan(lar)ı."""
    try:
        return MAVLINK_MESSAGES[channel]
    except KeyError as exc:
        raise BridgeMappingError(f"kanal {channel!r} MAVLink eşlemesinde yok.") from exc


def manifest(channels) -> list[dict[str, str]]:
    """Verilen kanallar için köprü bildirimi.

    Her satır `source: "sim"` taşır. Bu, şartnamenin simüle veri
    yasağına karşı tek savunma değil (asıl savunma `uwsim`i yarışma
    yazılımına hiç sokmamaktır) ama yanlışlıkla karışmayı
    **görünür** yapar.
    """
    out = []
    for channel in channels:
        row: dict[str, str] = {"channel": channel, "source": SOURCE_TAG}
        if channel in ROS2_TOPICS:
            row["ros2_topic"], row["ros2_type"] = ROS2_TOPICS[channel]
        if channel in MAVLINK_MESSAGES:
            row["mavlink_message"], row["mavlink_field"] = MAVLINK_MESSAGES[channel]
        out.append(row)
    return out


@dataclass
class RealTimeClock:
    """Duvar saatine senkron koşum kipi.

    `speed` çarpanı: 1.0 gerçek zaman, 2.0 iki kat hızlı, `inf` serbest
    koşu (senkron yok). Simülasyon duvar saatinden **geri kalırsa**
    bu gizlenmez: `overruns` sayılır ve `max_lag` raporlanır. Gerçek
    zamanlı olduğunu söyleyip sessizce yavaş koşan bir simülatör,
    zamanlamaya dayanan her sonucu bozar.
    """

    speed: float = 1.0
    #: Bu kadar geri kalma tolere edilir (s); üstü aşım sayılır.
    tolerance: float = 0.005
    t0_wall: float | None = None
    t0_sim: float = 0.0
    overruns: int = 0
    max_lag: float = 0.0
    total_sleep: float = 0.0
    samples: int = 0
    lags: list[float] = field(default_factory=list)

    def start(self, t_sim: float = 0.0) -> None:
        self.t0_wall = time.perf_counter()
        self.t0_sim = float(t_sim)
        self.overruns = 0
        self.max_lag = 0.0
        self.total_sleep = 0.0
        self.samples = 0
        self.lags.clear()

    def wait_until(self, t_sim: float) -> float:
        """`t_sim`e karşılık gelen duvar saatine kadar bekler.

        Returns:
            Geri kalma (s); pozitifse simülasyon geç kalmış.
        """
        if self.t0_wall is None:
            self.start(t_sim)
        if not self.speed or self.speed == float("inf"):
            return 0.0
        target = self.t0_wall + (float(t_sim) - self.t0_sim) / float(self.speed)
        now = time.perf_counter()
        lag = now - target
        self.samples += 1
        self.lags.append(lag)
        if lag > self.max_lag:
            self.max_lag = lag
        if lag > self.tolerance:
            self.overruns += 1
        elif lag < 0.0:
            time.sleep(-lag)
            self.total_sleep += -lag
        return lag

    def report(self) -> str:
        if not self.samples:
            return "gerçek zamanlı kip kullanılmadı"
        mean = sum(self.lags) / len(self.lags)
        return (
            f"gerçek zamanlı kip x{self.speed:g}: {self.samples} adım, "
            f"aşım {self.overruns} ({100.0 * self.overruns / self.samples:.1f}%), "
            f"en büyük gecikme {self.max_lag * 1e3:.1f} ms, "
            f"ortalama {mean * 1e3:+.1f} ms, uyku {self.total_sleep:.2f} s"
        )

    @property
    def feasible(self) -> bool:
        """Aşım yoksa bu hızda gerçek zamanlı koşu mümkün."""
        return self.overruns == 0
