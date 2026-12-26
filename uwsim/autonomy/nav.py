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
from uwsim.autonomy.eskf import IDX_V, Eskf, EskfConfig, NominalState
from uwsim.core.bus import MeasurementBus
from uwsim.core.frames import euler_from_quat
from uwsim.sensors.magnetometer import field_ned

#: `nav.n_rejected` kanalının sütun sırası. Sabit tutulmak zorunda.
#: `model` sona eklendi: var olan sütun indeksleri kaymasın.
REJECT_CHANNELS = ("depth", "dvl", "mag", "gnss", "zupt", "model", "buoy")


#: İtki modelinin dikey hızda taşıdığı σ (m/s): fiilen bilgi yok.
MODEL_HEAVE_SIGMA = 10.0
#: Bu σ'nın (m) altındaki GPS ölçümü sabitlenmiş RTK sayılır; yakınsamamış
#: çözüm metre mertebesindedir.
RTK_SIGMA = 0.1


class ThrustVelocityModel:
    """İtkiden ve dönüş hızından aracın **suya göre** hızı (gövde ekseni).

    Hız kaynağı kesildiğinde elde kalan tek şey aracın kendi modelidir.
    İtki dağıtıcıdan, dönüş hızı `r` jiroskoptan bilinir:

        m_x·u̇ = τ_x + m_y·v·r − d(u)        d(u) = a·u + b·u|u|
        m_y·v̇ = τ_y − m_x·u·r − d(v)

    `u·r` terimi dönüşte dışa savrulmadır. Kararlı hâl modeli bunu ve
    ataleti bilmiyordu; hatası ileri 0,15, yanal 0,09 m/s'ydi, bu modelde
    0,035 ve 0,022 m/s (karar 421). Dikey eksen üretilmez (`MODEL_HEAVE_SIGMA`).

    **Bu bir ölçüm değil, bir varsayımdır.** Akıntıyı görmez, itki eğrisi
    ve sönüm katsayıları ölçülene kadar büyüklüğü güvenilmezdir
    (`docs/DONANIM_HAZIRLIK.md` A4, B3). `scale` bu yanlışı temsil eder:
    1,15 "araç gerçekte olduğundan %15 hızlı sanılıyor" demektir.
    """

    def __init__(self, vehicle, scale: float = 1.0):
        self.b_thr = np.asarray(vehicle.b_thr, dtype=float)[:2]
        self.mass = np.diag(np.asarray(vehicle.m_total, dtype=float))[:2]
        self.d_lin = np.asarray(vehicle.d_lin, dtype=float)[:2]
        self.d_quad = np.asarray(vehicle.d_quad, dtype=float)[:2]
        self.scale = float(scale)
        self.v = np.zeros(2)

    def step(self, f, yaw_rate: float, dt: float) -> np.ndarray:
        u, v = self.v
        mx, my = self.mass
        turn = float(yaw_rate) * np.array([my * v, -mx * u])
        drag = (self.d_lin + self.d_quad * np.abs(self.v)) * self.v
        force = self.b_thr @ np.asarray(f, dtype=float) + turn - drag
        # Uzun bir boşluktan sonra açık Euler adımı taşmasın.
        self.v = self.v + min(dt, 0.1) * force / self.mass
        return np.array([*(self.scale * self.v), 0.0])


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
        buoy_channel: Yüzey şamandırasından gelen yatay konum
            (`uwsim.sensors.buoy`). GNSS ile **aynı** ölçüm modeli
            (yatay konum), ayrı kanal: ikisi bağımsız kaynaklar ve
            reddedilen güncellemeler ayrı sayılmak zorunda. Asıl farkı
            zamanlaması: GNSS yüzeyde seyrek gelir ve TTFF bedeli puana
            yazılır, şamandıra su altında **sürekli** gelir ve
            sürüklenmeyi biriktirmeden sıfırlar. DVL'siz mimarinin
            Katman 1'i budur (`docs/ARASTIRMA_FAZ1.md` §8.8).
        field_n: Manyetik referans alan (NED, nT ya da normalize); None
            ise Türkiye kıyısı varsayılanı.
        extra_sigma: Kanal adı -> beyan edilmiş ama kompanze edilmeyen
            sistematik hata (karar 202). Ölçüm σ'sına kareler toplamıyla
            eklenir. Kanal adları `"depth"`, `"dvl"`, `"mag"`, `"gnss"`.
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
        buoy_channel: str | None = None,
        altimeter_channel: str | None = "altimeter",
        field_n=None,
        dvl_position=None,
        extra_sigma=None,
        max_age: float = 0.5,
        tilt_correct_altitude: bool = True,
        reacquire_gap: float = 1.0,
        reacquire_accel: float = 0.05,
        reacquire_rate: float = 0.2,
        max_inflation: float = 50.0,
        model_velocity=None,
        model_velocity_sigma=0.15,
    ) -> None:
        self.config = config or EskfConfig()
        self.nominal0 = (nominal0 or NominalState()).copy()
        self.filter = Eskf(self.config, self.nominal0)
        self.imu_channel = imu_channel
        self.depth_channel = depth_channel
        self.dvl_channel = dvl_channel
        self.mag_channel = mag_channel
        self.gnss_channel = gnss_channel
        self.buoy_channel = buoy_channel
        self.altimeter_channel = altimeter_channel
        self.field_n = np.asarray(field_ned() if field_n is None else field_n, dtype=float)
        self.dvl_position = None if dvl_position is None else np.asarray(dvl_position, float)
        # Kanal başına, beyan edilmiş ama **kompanze edilmeyen** sistematik
        # hata (karar 202). Ölçüm kovaryansına kareler toplamıyla girer:
        # `σ_eff = √(σ_beyaz² + σ_ek²)`.
        self.extra_sigma = {} if extra_sigma is None else dict(extra_sigma)
        self.max_age = float(max_age)
        self.tilt_correct_altitude = bool(tilt_correct_altitude)
        self._last_imu_t: float | None = None
        self._nominal_imu_dt: float | None = None
        self._consumed: dict[str, float] = {}
        self.imu_skipped = 0
        self.imu_used = 0
        # Yeniden-kilitlenme: kanal başına **kabul edilen** son
        # güncellemenin zamanı. Boşluk büyükse ölçüm uygulanmadan
        # önce ilgili blok şişirilir (bkz. `Eskf.inflate`).
        self.reacquire_gap = float(reacquire_gap)
        self.reacquire_accel = float(reacquire_accel)
        self.reacquire_rate = float(reacquire_rate)
        self.max_inflation = float(max_inflation)
        self.model_velocity = model_velocity
        self.model_velocity_sigma = float(model_velocity_sigma)
        self._last_accepted: dict[str, float] = {}
        self._last_altitude: tuple[float, float, float] | None = None
        self._last_model_t = 0.0
        self.n_inflated: dict[str, int] = {}
        self.n_model_used = 0

    def reset(self) -> None:
        self.filter.reset(self.nominal0)
        self._last_imu_t = None
        self._nominal_imu_dt = None
        self._consumed = {}
        self.imu_skipped = 0
        self.imu_used = 0
        self._last_accepted = {}
        self._last_altitude = None
        self._last_model_t = 0.0
        self.n_inflated = {}
        self.n_model_used = 0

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

    def _reacquire(self, t: float, channel: str, index, rate: float) -> None:
        """Uzun bir boşluktan sonra ilgili bloğu boşluk kadar şişirir.

        Boşluk, o kanalda **kabul edilen** son güncellemeden sayılır;
        reddedilenler sayılmaz, çünkü reddedilen bir güncelleme filtreye
        hiçbir bilgi vermemiştir ve kilitlenmeyi tam olarak o besler.
        """
        last = self._last_accepted.get(channel)
        if last is None:
            self._last_accepted[channel] = float(t)
            return
        gap = float(t) - last
        if gap <= self.reacquire_gap:
            return
        self.filter.inflate(index, min(rate * gap, self.max_inflation))
        self.n_inflated[channel] = self.n_inflated.get(channel, 0) + 1

    def _note(self, t: float, channel: str, report) -> None:
        if report is not None and getattr(report, "accepted", True):
            self._last_accepted[channel] = float(t)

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
            sigma = float(self._sigma("depth", sigma)[0])
            # Basınç sensörü mutlaktır ve hiç susmaz; kapıda kilitlenirse araç
            # yüzeydeyken kendini dipte sanır (karar 416).
            self._reacquire(t, "depth", [2], self.reacquire_rate)
            self._note(
                t,
                "depth",
                self.filter.update_depth(float(np.atleast_1d(depth.value)[0]), max(sigma, 1e-6)),
            )

        dvl = self._fresh(bus, self.dvl_channel)
        if dvl is not None:
            v_b = np.asarray(dvl.value, dtype=float).copy()
            if self.dvl_position is not None and gyro is not None:
                omega = np.asarray(gyro.value, dtype=float) - self.filter.nominal.b_g
                v_b = v_b - np.cross(omega, self.dvl_position)
            sigma = dvl.sigma if dvl.sigma is not None else np.full(3, 0.02)
            sigma = self._sigma("dvl", np.broadcast_to(np.atleast_1d(sigma), (3,)))
            self._reacquire(t, "dvl", IDX_V, self.reacquire_accel)
            self._note(t, "dvl", self.filter.update_dvl(v_b, np.maximum(sigma, 1e-6)))
        # Aracın kendi modelinden sözde-ölçüm. İki ayrı yol var ve
        # ayrımı akıntının durumda olup olmaması belirliyor:
        #
        # * **Akıntı durumda değilse** model yalnız birincil yardım
        #   sustuğunda devreye girer (`elif` davranışı). Gerekçe: akıntı
        #   yokmuş gibi davranan bir model ölçümü, ölçümle aynı anda
        #   verilirse aynı büyüklüğün iki bağımlı kestirimini bağımsız
        #   sanmak olur.
        # * **Akıntı durumdaysa ikisi aynı anda verilir.** Artık farklı
        #   büyüklükler ölçülüyor: yardım **yere** göre hızı, model
        #   **suya** göre hızı. Akıntı tam olarak ikisinin farkıdır ve
        #   DFKI (arXiv:1805.08011) de onu böyle kestiriyor: "ADCP
        #   yokken akıntı, model tabanlı hız ile DVL hızı farkından".
        #   Yalnız biri varken akıntı **gözlenemez**.
        estimates_current = bool(getattr(self.filter.config, "estimate_current", False))
        if self.model_velocity is not None and (dvl is None or estimates_current):
            period = max(float(t) - self._last_model_t, 1e-6)
            self._last_model_t = float(t)
            yaw_rate = 0.0 if gyro is None else float(gyro.value[2] - self.filter.nominal.b_g[2])
            predicted = self.model_velocity(yaw_rate, period)
            if predicted is not None:
                self._note(
                    t,
                    "model",
                    self.filter.update_water_velocity(
                        np.asarray(predicted, dtype=float),
                        # Dikey eksen bilgisiz bırakılır: orada itki hareketi
                        # değil net kaldırmayı dengeler, yani model duran
                        # araca hız atar. Dikeyi basınç sensörü zaten ölçer.
                        np.array([self.model_velocity_sigma] * 2 + [MODEL_HEAVE_SIGMA]),
                        name="model",
                    ),
                )
                self.n_model_used += 1

        mag = self._fresh(bus, self.mag_channel)
        if mag is not None:
            measured = np.asarray(mag.value, dtype=float)
            norm = float(np.linalg.norm(measured))
            if norm > 0.0:
                # Normalize etmeyi filtreye bırak (2 serbestlik dereceli
                # ölçüm olarak ele alıyor); burada yalnızca σ'yı aynı
                # ölçeğe indir: birim vektördeki açısal gürültü σ/|m|.
                sigma = mag.sigma if mag.sigma is not None else np.full(3, 0.01 * norm)
                sigma = self._sigma("mag", np.broadcast_to(np.atleast_1d(sigma), (3,)))
                if self.filter.config.estimate_mag_bias:
                    # 3 dof yolunda ölçüm normalize edilmiyor, σ da alan
                    # biriminde kalıyor (bkz. `_update_magnetometer_with_bias`).
                    scaled = np.maximum(np.atleast_1d(sigma), 1e-9)
                else:
                    scaled = np.maximum(np.atleast_1d(sigma) / norm, 1e-9)
                self.filter.update_magnetometer(measured, self.field_n, scaled)

        buoy = self._fresh(bus, self.buoy_channel)
        if buoy is not None:
            sigma = buoy.sigma if buoy.sigma is not None else np.full(2, 2.0)
            sigma = self._sigma("buoy", np.broadcast_to(np.atleast_1d(sigma), (2,)))
            # Ölçüm modeli GNSS'inkiyle birebir aynı (yatay konum), o
            # yüzden `update_gnss` yeniden kullanılıyor; ayrı bir `name`
            # verilmesinin tek nedeni reddedilen güncellemelerin ayrı
            # sayılması (karar 201'in aynı gerekçesi).
            self._reacquire(t, "buoy", [0, 1], self.reacquire_rate)
            self._note(
                t,
                "buoy",
                self.filter.update_gnss(buoy.value, np.maximum(sigma, 1e-6), name="buoy"),
            )

        gnss = self._fresh(bus, self.gnss_channel)
        if gnss is not None:
            sigma = gnss.sigma if gnss.sigma is not None else np.full(2, 2.0)
            sigma = self._sigma("gnss", np.broadcast_to(np.atleast_1d(sigma), (2,)))
            # GNSS yalnızca yüzeyde gelir; aradaki su altı bacağı
            # dakikalar sürer ve kapı tam o yüzden sıfırlama ölçümünü
            # atıyordu (ölçüldü: %83 red). Boşluk burada da şişirilir.
            self._reacquire(t, "gnss", [0, 1], self.reacquire_rate)
            sigma = np.maximum(sigma, 1e-6)
            report = self.filter.update_gnss(gnss.value, sigma)
            if not report.accepted and float(np.max(sigma)) <= RTK_SIGMA:
                # Sabitlenmiş RTK ile kestirim çelişiyorsa yanılan kestirimdir:
                # fark kadar belirsizlik açılır ve ölçüm yeniden verilir (karar 423).
                # shortcut: tek yanlış RTK çözümüne de inanılır; saha kaydı
                # yanlış sabitlenme gösterirse ardışık iki tutarlı fix istenmeli.
                self.filter.inflate([0, 1], float(np.linalg.norm(report.innovation)))
                report = self.filter.update_gnss(gnss.value, sigma)
            self._note(t, "gnss", report)

        return self._estimate(t, bus)

    def _sigma(self, channel: str, sigma) -> np.ndarray:
        """Beyaz gürültü σ'sına beyan edilmiş sistematik hatayı ekler.

        `σ_eff = √(σ_beyaz² + σ_ek²)`. Gerekçesi (karar 202): sensör
        dosyası 300 nT hard-iron beyan ederken filtreye "ölçüm 6.7 nT'ye
        kadar iyi" demek, beyan ile uygulanan arasında bir ayrışmadır --
        karar 128'deki birim tuzağıyla aynı aile. Sapma baskın olan bir
        artık NIS kapısını aşar, kapı reddeder, reddetme sürüklenmeyi
        büyütür ve filtre kilitlenir. Ölçüm: DVL'de red oranı %85,
        derinlikte %30, manyetometrede %26; 600 saniyelik görev 178.
        saniyede saha sınırı dışına çıkıp iptale gidiyordu.

        **Bu bir iyileştirme değil, dürüstlük düzeltmesidir ve tam çözüm
        de değildir:** sapmayı beyaz gürültü gibi saymak kısa vadede
        iyimser (sapma ilintili, gürültü değil), uzun vadede karamsar
        (sapma kestirilebilirdi). Doğru çözüm sapmaları duruma eklemek;
        o, filtreyi büyütür ve ayrı bir iştir (bkz. HANDOVER §6).
        """
        base = np.atleast_1d(np.asarray(sigma, dtype=float))
        extra = self.extra_sigma.get(channel)
        if extra is None:
            return base
        extra = np.atleast_1d(np.asarray(extra, dtype=float))
        if extra.size == 1:
            extra = np.full(base.shape, float(extra[0]))
        if extra.shape != base.shape:
            raise ValueError(f"{channel}: ek σ boyutu {extra.shape}, ölçüm σ'sı {base.shape}")
        return np.sqrt(base * base + extra * extra)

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
                self._last_altitude = (float(t), est.altitude, est.z)
            elif self._last_altitude is not None and t - self._last_altitude[0] <= self.max_age:
                # Tek kayıp yankı irtifa halkasını susturmasın: son okuma
                # derinlik farkıyla taşınır, `max_age` dolunca `None` olur.
                _, altitude, z = self._last_altitude
                est.altitude = altitude - (est.z - z)
        return est

    # --- raporlama ---------------------------------------------------------

    def channels(self) -> dict:
        """Kayda geçecek filtre kanalları.

        Kovaryans **raporlanmak zorundadır**: kestirimin kendisi kadar
        değerli olan, ne kadar güvenildiğidir. Görev kararı buna bakar.
        Aynı gerekçeyle kapıda **reddedilen** güncelleme sayısı da
        raporlanıyor (karar 201): bütün DVL güncellemelerini reddeden
        bir filtre, kanallarda DVL'si hiç olmayan bir filtreyle birebir
        aynı görünüyordu.
        """
        sigma = self.filter.sigma()
        return {
            "nav.p_n": self.filter.nominal.p_n.copy(),
            "nav.v_n": self.filter.nominal.v_n.copy(),
            "nav.euler": euler_from_quat(self.filter.nominal.q),
            "nav.b_g": self.filter.nominal.b_g.copy(),
            "nav.b_a": self.filter.nominal.b_a.copy(),
            "nav.b_m": self.filter.nominal.b_m.copy(),
            "nav.sigma_p": sigma[0:3],
            "nav.sigma_theta": sigma[3:6],
            "nav.sigma_v": sigma[6:9],
            "nav.sigma_bg": sigma[9:12],
            "nav.n_update": np.array([float(self.filter.n_update)]),
            # Kanal başına red sayısı: DVL, derinlik, manyetometre, GPS.
            # Sırayı sabit tutmak zorunlu, yoksa kayıt sütunları kayar.
            "nav.n_rejected": np.array(
                [float(self.filter.n_rejected.get(name, 0)) for name in REJECT_CHANNELS]
            ),
            "nav.imu_used": np.array([float(self.imu_used)]),
            "nav.t_valid": np.array(
                [np.nan if self._last_imu_t is None else float(self._last_imu_t)]
            ),
            "nav.imu_skipped": np.array([float(self.imu_skipped)]),
            # Kestirilen yatay akıntı. Raporlanmak zorunda: model tabanlı
            # ölü hesabın doğruluğu doğrudan buna bağlı ve yakınsayıp
            # yakınsamadığı ancak burada görülür. Akıntı durumda değilse
            # sıfır kalır -- "akıntı yok" değil, "kestirilmiyor" demek.
            "nav.current": np.asarray(self.filter.nominal.c_n, dtype=float).copy(),
        }


def eskf_config_from_sensors(spec, prefix: str = "sensors.imu", **overrides) -> EskfConfig:
    """Sensör beyanından **tutarlı** filtre konfigürasyonu türetir.

    T29'un sınadığı şey beyan ile filtrenin eşleşmesidir: değerler kasten
    bozulunca tutarlılık testi başarısız olmak zorunda. Bu yüzden
    konfigürasyonu elle yazmak yerine sensörün kendi dosyasından okumak
    doğru olan; iki yerde ayrı ayrı yazılan bir sayı, zamanla ayrışır ve
    ayrıştığı an filtre sessizce tutarsız olur.

    Başlangıç kovaryansı (`p0_*`) sensörden **okunamaz**: o, ilk konumun
    ne kadar iyi bilindiğine dair bir iddiadır ve koşuyu kuran kişiye
    aittir. Varsayılanlar `EskfConfig`ten gelir, `overrides` ile
    değiştirilir.

    Args:
        spec: `load_sensor_spec` ile okunmuş `ParamSpec`.
        prefix: IMU bloğunun önadı.
        overrides: Doğrudan `EskfConfig` alanları (`p0_position` vb.).

    Raises:
        ValueError: IMU bloğunda gürültü yoğunluğu beyan edilmemişse.
            Sıfır kabul etmek, filtreye "IMU kusursuz" demek olurdu.
    """
    from uwsim.sensors.config import _get  # yerel: döngüsel içe alma yok

    fields = {
        "gyro_density": f"{prefix}.gyro.noise_density",
        "accel_density": f"{prefix}.accel.noise_density",
        "gyro_bias_density": f"{prefix}.gyro.bias_density",
        "accel_bias_density": f"{prefix}.accel.bias_density",
    }
    values = {}
    for field, key in fields.items():
        value = _get(spec, key, None)
        if value is None or float(value) <= 0.0:
            raise ValueError(
                f"{key} beyan edilmemiş (ya da sıfır); filtre konfigürasyonu "
                f"sensör beyanından türetilemez. Sıfır kabul etmek filtreye "
                f"'IMU kusursuz' demek olurdu."
            )
        values[field] = float(value)
    values.update(overrides)
    return EskfConfig(**values)


def eskf_config_with_current(spec, prefix: str = "sensors.imu", **overrides) -> EskfConfig:
    """`eskf_config_from_sensors` + yatay akıntı durumu açık.

    Ayrı bir çağrı olmasının gerekçesi: akıntıyı duruma eklemek filtreyi
    15'ten 17 duruma çıkarır ve eski bütün ölçümler 15 durumlu yola ait.
    Varsayılanı değiştirmek, karşılaştırılabilirliği sessizce kırardı
    (karar 211'in `estimate_mag_bias` için verdiği kararın aynısı).

    Zaman sabitleri DFKI FlatFish'ten (arXiv:1805.08011): akıntı için
    ~1 saat, sapma için ~yarım saat. NPS SANS III de akıntı zaman
    sabitlerini "saatler mertebesinde" veriyor ve tezgâh denemesinde
    akıntının ~20 saniyede yakınsadığını bildiriyor.
    """
    overrides.setdefault("estimate_current", True)
    return eskf_config_from_sensors(spec, prefix, **overrides)
