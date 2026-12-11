"""ESKF'yi veri yoluna bağlayan seyir kestirimcisi (M9).

`EskfEstimator`, `DirectEstimator` ile **aynı arayüzü** sunar
(`update(t, bus) -> StateEstimate`), böylece M8'in bütün testleri
kestirimci değiştirilerek yeniden koşulabilir (T32). Kontrol katmanında
tek satır değişmez.

**Örnekleme oranı ve veri yolu.** Veri yolu her kanalın yalnızca **son**
ölçümünü tutar (karar 69). IMU kontrol periyodundan hızlıysa aradaki
örnekler kestirimciye ulaşmaz. Kestirimci bunu gizlemez:

* İlerletme aralığı, tüketilen son IMU örneğinin `t_sample`'ı ile yenisi
  arasındaki **gerçek** farktır; sabit bir `dt` varsayılmaz. Atlanan
  örnekler yüzünden aralık büyür ve kovaryans doğru biçimde daha çok
  büyür.
* Atlanan örnek sayısı `nav.imu_skipped` kanalıyla **raporlanır**. Sayı
  sıfırdan büyükse yüksek frekanslı hareket (coning/sculling) kayboluyor
  demektir; çözüm IMU hızını kontrol hızına indirmek ya da veri yoluna
  kuyruk eklemektir. İkincisi M6a sözleşmesini değiştirir, o yüzden
  şimdilik ölçülüp bildiriliyor.

**Manyetometre referans alanı.** Filtre `m_n`yi bilmek zorundadır;
ortamdan okunur. Yanlış bir referans alan, kerterizde sistematik hata
üretir -- manyetik sapmanın yanlış girilmesinin karşılığı.
"""

from __future__ import annotations

import numpy as np

from uwsim.autonomy.control import StateEstimate, tilt_from_euler
from uwsim.autonomy.eskf import Eskf, EskfConfig, NominalState
from uwsim.core.bus import MeasurementBus
from uwsim.core.frames import euler_from_quat
from uwsim.sensors.magnetometer import field_ned


class EskfEstimator:
    """IMU tabanlı ESKF kestirimcisi, `DirectEstimator` ile değiştirilebilir.

    Args:
        config: Filtre gürültü yoğunlukları. **Sensör beyanıyla tutarlı**
            olmalıdır; T29 bozulunca başarısız olmayı şart koşar.
        nominal0: Başlangıç nominal durumu (bilinen ilk konum/yönelim).
        imu_channel: IMU kanal öneki; `<ön>.gyro` ve `<ön>.accel` okunur.
        depth_channel, dvl_channel, mag_channel, gnss_channel: Düzeltme
            kanalları. None verilen kanal **kullanılmaz** -- T30'un
            "DVL açık / kapalı" karşılaştırması bununla kurulur.
        field_n: Manyetik referans alan (NED, nT ya da normalize); None
            ise Türkiye kıyısı varsayılanı.
        altimeter_channel: İrtifa, filtreye **girmez** (zemin yüksekliği
            durumun parçası değil); doğrudan kontrolcüye aktarılır.
    """

    def __init__(
        self,
        config: EskfConfig | None = None,
        nominal0: NominalState | None = None,
        imu_channel: str = "imu",
        depth_channel: str | None = "depth",
        dvl_channel: str | None = "dvl.ground",
        mag_channel: str | None = "mag.field",
        gnss_channel: str | None = "gnss",
        altimeter_channel: str | None = "altimeter",
        field_n=None,
        dvl_position=None,
        max_age: float = 0.5,
        tilt_correct_altitude: bool = True,
    ) -> None:
        self.config = config or EskfConfig()
        self.nominal0 = (nominal0 or NominalState()).copy()
        self.filter = Eskf(self.config, self.nominal0)
        self.imu_channel = imu_channel
        self.depth_channel = depth_channel
        self.dvl_channel = dvl_channel
        self.mag_channel = mag_channel
        self.gnss_channel = gnss_channel
        self.altimeter_channel = altimeter_channel
        self.field_n = np.asarray(field_ned() if field_n is None else field_n, dtype=float)
        self.dvl_position = None if dvl_position is None else np.asarray(dvl_position, float)
        self.max_age = float(max_age)
        self.tilt_correct_altitude = bool(tilt_correct_altitude)
        self._last_imu_t: float | None = None
        self._nominal_imu_dt: float | None = None
        self._consumed: dict[str, float] = {}
        self.imu_skipped = 0
        self.imu_used = 0

    def reset(self) -> None:
        self.filter.reset(self.nominal0)
        self._last_imu_t = None
        self._nominal_imu_dt = None
        self._consumed = {}
        self.imu_skipped = 0
        self.imu_used = 0

    def _fresh(self, bus: MeasurementBus, name: str | None):
        """Daha önce tüketilmemiş, geçerli ve taze bir ölçüm döner.

        Aynı ölçümü iki kez kullanmak kovaryansı sahte biçimde küçültür:
        filtre aynı bilgiyi iki bağımsız gözlem sanar ve NEES testi düşer.
        `t_sample` ile tekilleştirme bu yüzden zorunlu.
        """
        if name is None or name not in bus:
            return None
        m = bus[name]
        if not m.valid:
            return None
        if bus.now - m.t_sample > self.max_age:
            return None
        if self._consumed.get(name) == m.t_sample:
            return None
        self._consumed[name] = m.t_sample
        return m

    def update(self, t: float, bus: MeasurementBus) -> StateEstimate:
        gyro = self._fresh(bus, f"{self.imu_channel}.gyro")
        accel = self._fresh(bus, f"{self.imu_channel}.accel")
        if gyro is not None and accel is not None:
            if self._last_imu_t is None:
                self._last_imu_t = gyro.t_sample
            dt = gyro.t_sample - self._last_imu_t
            if dt > 0.0:
                self.filter.propagate(gyro.value, accel.value, dt)
                self.imu_used += 1
                if self._nominal_imu_dt is None:
                    self._nominal_imu_dt = dt
                elif dt > 1.5 * self._nominal_imu_dt:
                    # Aralık nominalden belirgin büyük: aradaki örnekler
                    # veri yolunda üzerine yazılmış. Sayılır, gizlenmez.
                    self.imu_skipped += int(round(dt / self._nominal_imu_dt)) - 1
            self._last_imu_t = gyro.t_sample

        depth = self._fresh(bus, self.depth_channel)
        if depth is not None:
            sigma = float(np.atleast_1d(depth.sigma)[0]) if depth.sigma is not None else 0.01
            self.filter.update_depth(float(np.atleast_1d(depth.value)[0]), max(sigma, 1e-6))

        dvl = self._fresh(bus, self.dvl_channel)
        if dvl is not None:
            v_b = np.asarray(dvl.value, dtype=float).copy()
            if self.dvl_position is not None and gyro is not None:
                omega = np.asarray(gyro.value, dtype=float) - self.filter.nominal.b_g
                v_b = v_b - np.cross(omega, self.dvl_position)
            sigma = dvl.sigma if dvl.sigma is not None else np.full(3, 0.02)
            self.filter.update_dvl(v_b, np.maximum(np.atleast_1d(sigma), 1e-6))

        mag = self._fresh(bus, self.mag_channel)
        if mag is not None:
            measured = np.asarray(mag.value, dtype=float)
            norm = float(np.linalg.norm(measured))
            if norm > 0.0:
                # Normalize etmeyi filtreye bırak (2 serbestlik dereceli
                # ölçüm olarak ele alıyor); burada yalnızca σ'yı aynı
                # ölçeğe indir: birim vektördeki açısal gürültü σ/|m|.
                sigma = mag.sigma if mag.sigma is not None else np.full(3, 0.01 * norm)
                self.filter.update_magnetometer(
                    measured,
                    self.field_n,
                    np.maximum(np.atleast_1d(sigma) / norm, 1e-9),
                )

        gnss = self._fresh(bus, self.gnss_channel)
        if gnss is not None:
            sigma = gnss.sigma if gnss.sigma is not None else np.full(2, 2.0)
            self.filter.update_gnss(gnss.value, np.maximum(np.atleast_1d(sigma), 1e-6))

        return self._estimate(t, bus)

    def _estimate(self, t: float, bus: MeasurementBus) -> StateEstimate:
        nominal = self.filter.nominal
        euler = euler_from_quat(nominal.q)
        est = StateEstimate(
            t=float(t),
            z=float(nominal.p_n[2]),
            roll=float(euler[0]),
            pitch=float(euler[1]),
            yaw=float(euler[2]),
            rates=None,
            v_b=nominal.v_b,
            p_xy=nominal.p_n[0:2].copy(),
        )

        gyro = bus.value(f"{self.imu_channel}.gyro", max_age=self.max_age)
        if gyro is not None:
            # Açısal hız **ölçümden** verilir (bias düzeltilerek), filtre
            # durumundan değil: jiro hızı doğrudan ölçer ve yönelim
            # halkaları onu kullanır (karar 108).
            est.rates = np.asarray(gyro, dtype=float) - nominal.b_g

        if self.altimeter_channel is not None:
            rng = bus.value(self.altimeter_channel, max_age=self.max_age)
            if rng is not None:
                slant = float(np.atleast_1d(rng)[0])
                est.altitude = (
                    slant * np.cos(tilt_from_euler(est.roll, est.pitch))
                    if self.tilt_correct_altitude
                    else slant
                )
        return est

    # --- raporlama ---------------------------------------------------------

    def channels(self) -> dict:
        """Kayda geçecek filtre kanalları.

        Kovaryans **raporlanmak zorundadır**: kestirimin kendisi kadar
        değerli olan, ne kadar güvenildiğidir. Görev kararı buna bakar.
        """
        sigma = self.filter.sigma()
        return {
            "nav.p_n": self.filter.nominal.p_n.copy(),
            "nav.v_n": self.filter.nominal.v_n.copy(),
            "nav.euler": euler_from_quat(self.filter.nominal.q),
            "nav.b_g": self.filter.nominal.b_g.copy(),
            "nav.b_a": self.filter.nominal.b_a.copy(),
            "nav.sigma_p": sigma[0:3],
            "nav.sigma_theta": sigma[3:6],
            "nav.sigma_v": sigma[6:9],
            "nav.sigma_bg": sigma[9:12],
            "nav.n_update": np.array([float(self.filter.n_update)]),
            "nav.imu_used": np.array([float(self.imu_used)]),
            "nav.t_valid": np.array(
                [np.nan if self._last_imu_t is None else float(self._last_imu_t)]
            ),
            "nav.imu_skipped": np.array([float(self.imu_skipped)]),
        }
