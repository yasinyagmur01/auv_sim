"""Tam görev koşusu: tek çağrıda kurulum, koşu ve puan dökümü.

Bu modülün varlık gerekçesi, M10 bitince ortaya çıkan bir boşluktu:
görev yalnızca `tests/conftest_control.py`'deki bir pytest fixture'ının
içinden koşulabiliyordu. Test altyapısından çağrılabilen ama kullanıcının
çağıramadığı bir yetenek, pratikte olmayan bir yetenektir; M11'in
kampanyası da gerçek bir koşucu olmadan sentetik kalıyordu
(karar 179).

Buradaki kurulum **test yardımcısının kopyası değil**: sensörler ve
filtre konfigürasyonu konfigürasyon dosyalarından okunuyor
(`configs/sensors/example_suite.yaml`), elle yazılmıyor. Testler kendi
tutarlı takımını elle kuruyor çünkü T29 beyan ile gerçeğin eşleşmesini
sınarken ikisini de kendi elinde tutmak zorunda; üretim yolunda ise tek
kaynak dosyadır.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from uwsim.autonomy.allocation import ThrusterLimits
from uwsim.autonomy.control import ControllerConfig, VehicleController
from uwsim.autonomy.eskf import NominalState
from uwsim.autonomy.nav import EskfEstimator, ThrustVelocityModel, eskf_config_from_sensors
from uwsim.autonomy.stack import ControlAutonomy
from uwsim.core.scheduler import ClosedLoopResult, build_closed_loop, run_closed_loop
from uwsim.core.state import State
from uwsim.mission.autonomy import MissionGuidance, MissionProfile
from uwsim.mission.detection import DetectionModel
from uwsim.mission.field import FieldGeometry, load_field
from uwsim.mission.scoring import ScoreCard, score_run
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.thrusters import ThrusterBank
from uwsim.sensors.config import _get, load_sensors

#: Varsayılan konfigürasyonlar.
DEFAULT_VEHICLE = "configs/vehicles/example_auv.yaml"
DEFAULT_ENV = "configs/environments/sea.yaml"
DEFAULT_SENSORS = "configs/sensors/example_suite.yaml"
DEFAULT_FIELD = "configs/fields/teknofest_2027.yaml"


@dataclass(frozen=True)
class MissionSetup:
    """Bir görev koşusunun **tam** tarifi.

    Yalnızca yol ve sayı taşır, nesne taşımaz. Gerekçesi karar 163 ile
    aynı: süreç havuzuna gönderilebilir olmak zorunda, çünkü kampanya
    koşuları paralel yürüyor.

    Attributes:
        duration: Görev bütçesi (s). Şartname 10 dakika veriyor. Koşu,
            araç son yüzeye çıkışını yapınca daha erken biter
            (`MissionGuidance.finished`).
        control_hz: Kontrol periyodu. `1/control_hz`, `dt`'nin tam katı
            olmalı (`run_closed_loop` bunu denetliyor).
        seed: Sensör gürültüsü ve tespit vekilinin tohumu.
        overrides: `uwsim.core.parallel._apply_overrides` söz dizimiyle
            araç parametresi değişiklikleri (ör. `{"d_lin[2]": 90.0}`).
        field: Saha dosyası. Alan adı `dataclasses.field` işlevini sınıf
            gövdesinde gölgeliyor; bu yüzden varsayılanlar tam adla
            (`dataclasses.field(...)`) veriliyor. İlk yazımda bu
            gölgeleme sınıf kurulurken `TypeError` veriyordu.
        estimate_mag_bias: Manyetometre hard-iron sapmasını duruma ekler
            (karar 211). Açıkken `extra_sigma["mag"]` **düşürülür**:
            sapma artık kestiriliyor, ölçüm kovaryansına gömülmüyor.
        gnss: GPS düzeltmesi filtreye bağlanır mı. Varsayılan **hayır**:
            araç görevin tamamını su altında geçiriyor. Eski gerekçe
            "yüzeyde fix beklemek dalga modeli olmadığı için iyimser
            olurdu"ydu; dalga artık modellendi (karar 217-225) ve
            `env=configs/environments/sea_wave.yaml` ile açılıyor, yani
            gerekçe değişti: karar 214 **ölçtü** ki yüzeyde GPS en kötü
            yatay hatayı 0.578 m'den 1.572 m'ye çıkarıyor. Varsayılanı
            kapalı tutan şey artık bir eksiklik değil, bir ölçüm.
            Açmak **araca takılı GPS** seçeneğidir: görev planına iki
            konum durağı eklenir (`default_plan(gnss_stops=True)`).
    """

    vehicle: str = DEFAULT_VEHICLE
    env: str = DEFAULT_ENV
    sensors: str = DEFAULT_SENSORS
    field: str = DEFAULT_FIELD
    duration: float = 600.0
    dt: float = 0.005
    control_hz: float = 50.0
    seed: int = 1
    voltage: float = 16.0
    log_interval: float = 0.5
    z0: float = 0.0
    yaw0: float = 0.0
    gnss: bool = False
    estimate_mag_bias: bool = False
    #: Birincil hız yardımı kilidini kaybettiğinde aracın kendi
    #: modelinden sözde-hız ölçümü üretilsin mi. Varsayılan **hayır**:
    #: model suya göre hız verir ve akıntıda yanlıştır; açmak bir
    #: varsayımı ölçüm yerine koymaktır ve bilerek yapılmalı.
    model_velocity: bool = False
    model_velocity_sigma: float = 0.15
    #: Modelin hızı kaç kat yanlış bildiği (sönüm katsayısı hatası).
    model_speed_scale: float = 1.0
    #: Yüzey şamandırasının konum düzeltmesi filtreye bağlansın mı.
    #: Sensör dosyasında bir `buoy` bloğu **yoksa** bu bayrağın hiçbir
    #: etkisi olmaz: kanal zaten yoktur. Varsayılan **evet**, çünkü
    #: şamandıra bu mimarinin Katman 1'idir; kapatılabilir olmasının tek
    #: nedeni "şamandırasız ne olurdu" kıyasının koşulabilmesi.
    buoy: bool = True
    #: Yatay akıntıyı filtre durumuna ekler (+2 durum). Modele dayalı
    #: ölü hesap **suya göre** hız verir; akıntı durum değilse o ölçüm
    #: sistematik olarak yanlıştır (`Eskf.update_water_velocity`).
    #: Varsayılan kapalı: eski ölçümler 15 durumlu yola ait.
    estimate_current: bool = False
    #: Kameranın tespit modeli. Varsayılan, irtifayı görmeyen zamanlama
    #: vekilidir; `OpticalDetectionModel` verilirse tespit gerçek irtifa ve
    #: suyun bulanıklığına bağlanır. `None` = kamera yok.
    detection: Any = dataclasses.field(default_factory=DetectionModel)
    #: Objenin kare merkezine göre yeri (m).
    object_offset: tuple[float, float] = (0.0, 0.0)
    profile: MissionProfile = dataclasses.field(default_factory=MissionProfile)
    overrides: Mapping[str, float] = dataclasses.field(default_factory=dict)
    extra_sources: Sequence[Any] = ()


@dataclass
class MissionRun:
    """Bir koşunun sonucu: yörünge, güdüm ve puan dökümü."""

    result: ClosedLoopResult
    guidance: MissionGuidance
    card: ScoreCard
    setup: MissionSetup

    @property
    def phase(self):
        """Görevin bittiği faz."""
        return self.guidance.fsm.phase

    def summary(self) -> str:
        """İnsan okunur özet: faz geçmişi + puan dökümü."""
        return f"{self.guidance.summary()}\n\n{self.card.summary()}"


#: Karar 202'nin varsayımları -- **ölçüm, tahmin değil.** 150 saniyelik
#: bir görev koşusundan: eğim p95 4.51° (rms 1.48°, maks 6.21°), ivme
#: p95 0.299 m/s² (rms 0.185), itki |X| rms 13.1 N / |Z| rms 14.9 N.
#: p95 kullanılıyor çünkü σ, terimi **çoğu zaman** kapsamak zorunda;
#: rms'i kullanmak yarı zaman yetersiz kalırdı, maksimumu kullanmak her
#: zaman gereğinden karamsar olurdu.
TILT_P95 = math.radians(5.0)
ACCEL_P95 = 0.3
THRUST_RMS = 20.0
#: Ölçek hatasını m/s'ye çevirmek için tipik seyir hızı (m/s).
CRUISE_SPEED = 0.6


def extra_sigma_from_sensors(
    spec,
    *,
    rho: float,
    g: float,
    tilt: float = TILT_P95,
    accel: float = ACCEL_P95,
    thrust: float = THRUST_RMS,
    speed: float = CRUISE_SPEED,
) -> dict[str, float]:
    """Dosyada beyan edilmiş ama kompanze edilmeyen sapmaları σ'ya çevirir.

    Karar 202: sensör dosyası 390 nT hard-iron ve 50 Pa derinlik sapması
    beyan ederken filtreye "manyetometre 6.7 nT'ye kadar iyi" demek,
    beyan ile uygulanan arasında bir ayrışmadır. Sapma baskın bir artık
    NIS kapısını aşar, kapı reddeder, reddetme sürüklenmeyi büyütür ve
    filtre kilitlenir.

    Her kalem, hangi beyandan geldiği belli olacak şekilde ayrı ayrı
    hesaplanıp kareler toplamıyla birleştiriliyor:

    * **derinlik** -- `bias_pa/(ρg)` (kalibrasyon artığı) ve kol kolu
      `|r_xy|·sin(eğim)`. Kol kolu aslında **ölçülebilir** bir terimdir,
      rastgele değil; doğru çözüm yönelimi `H`'ye katmaktır (karar 203).
      Buraya konması geçici.
    * **DVL** -- `gecikme × ivme`. Ölçüm `t_sample`'ı taşıyor ama filtre
      onu geriye taşımıyor, güncel gibi kullanıyor.
    * **manyetometre** -- `‖hard_iron‖` ve `‖kuplaj‖ × itki`. Sonuç
      nanotesla cinsinden; `EskfEstimator` onu `|m|`'e bölüyor
      (karar 128'in birim muhafazası orada).
    * **GPS** -- `sigma_corr`: ilintili bileşen beyaz gürültüde yok.

    Returns:
        Kanal adı -> ek σ. Yalnızca sıfırdan büyük kalemler döner;
        beyan edilmemiş bir sapma için kanal **hiç** görünmez, çünkü
        sıfır eklemek de bir iddiadır.
    """
    from uwsim.sensors.config import _get

    out: dict[str, float] = {}

    bias_pa = float(_get(spec, "sensors.depth.bias_pa", 0.0) or 0.0)
    depth_r = np.atleast_1d(
        np.asarray(_get(spec, "sensors.depth.position", np.zeros(3)), dtype=float)
    ).reshape(3)
    terms = [bias_pa / (rho * g), float(np.hypot(depth_r[0], depth_r[1])) * math.sin(tilt)]
    value = math.sqrt(sum(x * x for x in terms))
    if value > 0.0:
        out["depth"] = value

    # Hız kanalı: DVL de olabilir, görsel yardım da. Kanal adı
    # `nav.py` içinde tarihsel olarak "dvl"dir ve `extra_sigma` anahtarı
    # da odur; burada okunan blok dosyadaki gerçek sensördür.
    from uwsim.sensors.config import velocity_channel

    found = velocity_channel(spec)
    if found is not None:
        _, prefix = found
        terms = [float(_get(spec, f"{prefix}.latency", 0.0) or 0.0) * accel]
        # Ölçek hatası hıza **orantılı** bir sistematiktir: seyir hızıyla
        # çarpılarak m/s'ye çevrilir. Kalibre edilmemiş düz pencere
        # kırılması tam olarak buraya düşer.
        terms.append(float(_get(spec, f"{prefix}.scale_error", 0.0) or 0.0) * speed)
        # İlintili sürüklenme beyaz değildir; σ'ya katmak tam çözüm
        # değil ama beyan edileni yok saymaktan iyidir (karar 202).
        terms.append(float(_get(spec, f"{prefix}.bias_sigma", 0.0) or 0.0))
        value = math.sqrt(sum(x * x for x in terms))
        if value > 0.0:
            out["dvl"] = value

    hard_iron = np.atleast_1d(
        np.asarray(_get(spec, "sensors.mag.hard_iron", np.zeros(3)), dtype=float)
    )
    coupling = np.atleast_1d(
        np.asarray(_get(spec, "sensors.mag.current_coupling", np.zeros(3)), dtype=float)
    )
    value = math.hypot(float(np.linalg.norm(hard_iron)), float(np.linalg.norm(coupling)) * thrust)
    if value > 0.0:
        out["mag"] = value

    sigma_corr = float(_get(spec, "sensors.gnss.sigma_corr", 0.0) or 0.0)
    if sigma_corr > 0.0:
        out["gnss"] = sigma_corr

    # Şamandıra: ilintili GPS hatası ve **ilintili azimut hatası**.
    # İkincisi bu mimarinin baskın kalemi: yatay hataya `r·σ_ψ` olarak
    # girer ve `r` kablo geometrisinden gelir. Sensörün kendi beyan
    # ettiği σ o anki ölçülen ofseti kullanıyor; buradaki ek, azimut
    # hatasının **ilintili** (beyaz değil) olmasının karşılığıdır.
    from uwsim.sensors.config import buoy_channel

    found = buoy_channel(spec)
    if found is not None:
        _, prefix = found
        segment = float(_get(spec, f"{prefix}.segment_length", 0.0) or 0.0)
        terms = [
            float(_get(spec, f"{prefix}.gps_sigma_corr", 0.0) or 0.0),
            # Azimut hatası ilintilidir: ortalama alarak sönmez. En kötü
            # hâl ofsetin geometrik üst sınırıdır (kablo tam gergin).
            segment * float(_get(spec, f"{prefix}.azimuth_sigma", 0.0) or 0.0),
        ]
        value = math.sqrt(sum(x * x for x in terms))
        if value > 0.0:
            out["buoy"] = value

    return out


def _vehicle_with_overrides(vehicle, overrides: Mapping[str, float]):
    if not overrides:
        return vehicle
    from uwsim.core.parallel import _apply_overrides

    return _apply_overrides(vehicle, dict(overrides))


def run_mission(setup: MissionSetup | None = None, **kwargs) -> MissionRun:
    """Tam görevi koşar ve puan dökümünü döndürür.

    Kurulum sırası önemlidir: sensörler dosyadan okunuyor, filtre
    konfigürasyonu **aynı** dosyadan türetiliyor (karar 199), görev
    güdümü sahayı okuyor, kontrolcü itici kümesinin gerçek sınırlarını
    alıyor. Hiçbir aşamada gerçek durum otonomiye geçmiyor (T16).
    """
    if setup is None:
        setup = MissionSetup(**kwargs)
    elif kwargs:
        setup = dataclasses.replace(setup, **kwargs)

    env = load_env(setup.env)
    vehicle = _vehicle_with_overrides(load_vehicle(setup.vehicle, env), setup.overrides)
    bank = ThrusterBank.from_vehicle(vehicle)

    sensors, sensor_spec = load_sensors(setup.sensors)
    geometry: FieldGeometry = load_field(setup.field)

    # DVL'nin **kol kolu** filtreye verilmek zorunda: sensör gövde
    # merkezinde değilse ölçtüğü hız `v_b + ω × r_dvl`. İlk yazımda bu
    # bağlanmamıştı; dosyada beyan edilen 0.15 m, 0.8 rad/s dönüşte
    # 0.12 m/s fark yapıyor ve ölçüm σ'sı 0.0098 m/s olduğu için bu
    # **12σ** demek: NIS kapısı (30) DVL güncellemelerinin **%64'ünü**
    # reddediyordu. Sonuç sessiz bir kilitlenme: reddetme -> hız
    # sürüklenmesi -> daha büyük artık -> daha çok reddetme (karar 200).
    # Hız kaynağı dosyadan belirlenir: DVL yoksa görsel yardım, o da
    # yoksa kanal None kalır ve filtre hız güncellemesi almaz. Çağıranın
    # kanal adını bilmesi gerekmez (karar 199'un aynı mantığı).
    from uwsim.sensors.config import buoy_channel as _buoy_channel
    from uwsim.sensors.config import velocity_channel as _velocity_channel

    _buoy = _buoy_channel(sensor_spec)
    buoy_ch = _buoy[0] if (_buoy is not None and setup.buoy) else None
    if _buoy is not None and buoy_ch is None:
        # Şamandıra kapalıyken sensörü örneklemeye devam etmek saf
        # israftı: her örnek bir kablo statiği çözümü (ikiye bölme ×
        # `solve_static`) koşturuyor ve profil, şamandırasız koşuların
        # **%30'unu** burada geçirdiğini gösterdi -- kimsenin okumadığı
        # bir kanal için. RNG akışı sensör adının hash'inden türediği
        # için (`sensors.base.sensor_rng`) bir sensörü listeden çıkarmak
        # diğerlerinin gürültüsünü kaydırmaz.
        sensors = [s for s in sensors if s.name != _buoy[0]]
    _found = _velocity_channel(sensor_spec)
    velocity_ch = None if _found is None else _found[0]
    dvl_position = None if _found is None else _get(sensor_spec, f"{_found[1]}.position", None)
    extra_sigma = extra_sigma_from_sensors(sensor_spec, rho=float(env.rho), g=float(env.g))
    if setup.estimate_mag_bias:
        # Sapma kestiriliyorsa onu bir de ölçüm kovaryansına gömmek çifte
        # sayma olur: filtre hem düzeltmeye çalışır hem de güvenmez.
        extra_sigma.pop("mag", None)
    estimator = EskfEstimator(
        config=eskf_config_from_sensors(
            sensor_spec,
            estimate_mag_bias=setup.estimate_mag_bias,
            estimate_current=setup.estimate_current,
        ),
        nominal0=NominalState(
            p_n=np.array([0.0, 0.0, float(setup.z0)]),
            q=np.array([np.cos(setup.yaw0 / 2.0), 0.0, 0.0, np.sin(setup.yaw0 / 2.0)], dtype=float),
        ),
        dvl_channel=velocity_ch,
        dvl_position=dvl_position,
        extra_sigma=extra_sigma,
        model_velocity_sigma=setup.model_velocity_sigma,
        gnss_channel="gnss" if setup.gnss else None,
        buoy_channel=buoy_ch,
    )
    guidance = MissionGuidance(
        geometry,
        setup.profile,
        detection=setup.detection,
        seed=setup.seed,
        object_offset=setup.object_offset,
        gnss=setup.gnss,
    )
    camera = guidance.camera()
    if camera is not None:
        sensors.append(camera)

    sim, hold = build_closed_loop(
        vehicle,
        env,
        thrusters=bank,
        voltage=setup.voltage,
        sources=tuple(setup.extra_sources) or None,
    )
    autonomy = ControlAutonomy(
        estimator,
        guidance,
        VehicleController(ControllerConfig()),
        bank.b_thr,
        ThrusterLimits.from_curve(bank.curve, setup.voltage, n=bank.n),
        curve=bank.curve,
        dt=1.0 / setup.control_hz,
        vehicle=vehicle,
        env=env,
        voltage=setup.voltage,
    )
    if setup.model_velocity:
        # Kestirimci dağıtıcıyı göremez; bağ bir geri çağrıyla kurulur.
        # Okunan `last_allocation` bir kontrol periyodu eskidir (ZOH ile
        # aynı mantık) ve bu doğru olandır: o anki itki daha komut
        # edilmedi bile.
        model = ThrustVelocityModel(vehicle, scale=setup.model_speed_scale)

        def _model_velocity(yaw_rate, dt, _autonomy=autonomy):
            alloc = _autonomy.last_allocation
            return None if alloc is None else model.step(alloc.f, yaw_rate, dt)

        estimator.model_velocity = _model_velocity

    state0 = State(
        p_n=np.array([0.0, 0.0, float(setup.z0)]),
        q=np.array([np.cos(setup.yaw0 / 2.0), 0.0, 0.0, np.sin(setup.yaw0 / 2.0)]),
        nu=np.zeros(6),
    )
    result = run_closed_loop(
        sim,
        hold,
        autonomy,
        sensors,
        duration=setup.duration,
        dt=setup.dt,
        control_hz=setup.control_hz,
        state0=state0,
        seed=setup.seed,
        log_interval=setup.log_interval,
        stop=lambda: guidance.finished,
    )
    card = score_run(result, guidance, duration=setup.duration)
    return MissionRun(result=result, guidance=guidance, card=card, setup=setup)


def mission_runner(setup: MissionSetup | None = None):
    """M11 kampanyasına verilecek koşucuyu üretir.

    `run_score_campaign(runner, trials)` imzası `runner(trial)` bekliyor
    (karar 179). Burada deneme, tohum ve parametre değişiklikleriyle
    `MissionSetup`e çevriliyor; kampanya modülü simülatörü görmemeye
    devam ediyor.
    """
    base = MissionSetup() if setup is None else setup

    def runner(trial):
        run = run_mission(
            dataclasses.replace(
                base,
                seed=int(getattr(trial, "seed", base.seed)),
                overrides={**dict(base.overrides), **dict(getattr(trial, "overrides", {}))},
            )
        )
        return run.card

    return runner
