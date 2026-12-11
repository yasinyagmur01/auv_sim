"""M8 kontrol testleri için paylaşılan kapalı döngü kurulumu.

Ayrı bir dosyada tutulur çünkü yalnızca kontrol/kestirim testleri kullanır
ve `conftest.py`yi bütün takıma yüklemek gerekmez.
"""

from __future__ import annotations

import numpy as np

from uwsim.autonomy.allocation import ThrusterLimits
from uwsim.autonomy.control import VehicleController
from uwsim.autonomy.estimator import DirectEstimator
from uwsim.autonomy.stack import ControlAutonomy
from uwsim.core.scheduler import build_closed_loop, run_closed_loop
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.thrusters import ThrusterBank
from uwsim.sensors.ahrs import Ahrs
from uwsim.sensors.altimeter import Altimeter
from uwsim.sensors.depth import DepthSensor
from uwsim.sensors.dvl import Dvl

#: Örnek araç; 8 itici, itki eğrisi ve ölü bant tabloda.
VEHICLE = "configs/vehicles/example_auv.yaml"

#: M8 koşularının adımı. 5 ms, 1 kHz'lik tam çözünürlüğün beşte biri;
#: kontrol bant genişliği ~6 rad/s olduğundan 200 Hz integrasyon fazlasıyla
#: yeterli ve testler beş kat hızlı koşuyor.
DT = 0.005
CONTROL_HZ = 50.0

ENV_TEMPLATE = """\
name: {name}
rho: {{value: {rho}, unit: kg/m^3, source: "test"}}
g:   {{value: 9.81, unit: m/s^2, source: "test"}}
current_n: {{value: {current}, unit: m/s, source: "test"}}
seabed: {{flat_depth: {{value: {depth}, unit: m, source: "test"}}}}
"""


def write_sea(tmp_path, name="sea", rho=1000.0, current=(0.0, 0.0, 0.0), depth=20.0):
    """Derin, isteğe göre akıntılı bir test ortamı yazar."""
    path = tmp_path / f"{name}.yaml"
    path.write_text(
        ENV_TEMPLATE.format(
            name=name, rho=rho, current=f"[{current[0]}, {current[1]}, {current[2]}]", depth=depth
        ),
        encoding="utf-8",
    )
    return path


def ideal_sensors(ahrs_hz=50.0, depth_hz=50.0, alt_hz=20.0, dvl_hz=20.0, max_range=50.0):
    """Gürültüsüz, gecikmesiz sensör takımı.

    M8 kontrolü kestirimden **izole** sınamak için gereklidir. "Kontrolcüye
    gerçek durumu ver" seçeneği T16'yı ihlal eder; ideal sensör aynı
    bilgiyi mimariyi bozmadan verir (bkz. `uwsim/sensors/ahrs.py`).
    """
    return [
        Ahrs(rate_hz=ahrs_hz),
        DepthSensor(name="depth", rate_hz=depth_hz),
        Altimeter(name="altimeter", rate_hz=alt_hz, max_range=max_range),
        Dvl(name="dvl", rate_hz=dvl_hz),
    ]


def build(env_path, vehicle=VEHICLE, volume_scale=1.0):
    """Ortam, araç ve itici kümesini yükler.

    `volume_scale` hacmi ölçekler: T28'in ±6.8 N kaldırma bandını kurmanın
    yolu budur (M5: hacimde %3 -> B'de ±6.8 N).
    """
    env = load_env(env_path)
    veh = load_vehicle(vehicle, env)
    if volume_scale != 1.0:
        import dataclasses

        veh = dataclasses.replace(veh, volume=veh.volume * float(volume_scale))
    return env, veh, ThrusterBank.from_vehicle(veh)


def closed_loop(
    env,
    veh,
    bank,
    guidance,
    *,
    duration,
    z0=5.0,
    yaw0=0.0,
    nu0=None,
    config=None,
    sensors=None,
    dt=DT,
    control_hz=CONTROL_HZ,
    seed=1,
    voltage=16.0,
    plant=(),
    log_interval=0.1,
    use_feedforward=True,
    assumed_vehicle=None,
    estimator=None,
    health=None,
):
    """Kontrol yığınıyla kapalı döngü koşusu.

    `assumed_vehicle`, ileri beslemenin hesaplandığı araçtır. `veh`ten
    farklı verilirse kontrolcü **yanlış parametrelerle** çalışır -- T28'in
    kurulumu tam budur.

    `plant` içinde `voltage_source` sunan bir öğe (batarya) varsa gerilim
    **hem simülatöre hem otonomiye** ondan bağlanır. İkisinden birini
    atlamak sessizce tutarsız bir koşu üretir: ilk yazımda simülatör 16 V
    sabitiyle itki üretirken batarya kendi başına boşalıyor, otonomi de
    16 V sanıyordu.
    """
    battery_source = None
    for item in plant:
        source = getattr(item, "voltage_source", None)
        if callable(source):
            if battery_source is not None:
                raise ValueError("birden çok gerilim kaynağı verildi")
            battery_source = source()

    sim, hold = build_closed_loop(
        veh, env, thrusters=bank, voltage=battery_source if battery_source else voltage
    )
    autonomy = ControlAutonomy(
        DirectEstimator() if estimator is None else estimator,
        guidance,
        VehicleController(config),
        bank.b_thr,
        ThrusterLimits.from_curve(bank.curve, voltage, n=bank.n),
        curve=bank.curve,
        dt=1.0 / control_hz,
        vehicle=veh if assumed_vehicle is None else assumed_vehicle,
        env=env,
        voltage=None if battery_source else voltage,
        voltage_source=battery_source,
        use_feedforward=use_feedforward,
    )
    q = np.array([np.cos(yaw0 / 2.0), 0.0, 0.0, np.sin(yaw0 / 2.0)])
    state0 = State(
        p_n=np.array([0.0, 0.0, float(z0)]),
        q=q,
        nu=np.zeros(6) if nu0 is None else np.asarray(nu0, dtype=float),
    )
    result = run_closed_loop(
        sim,
        hold,
        autonomy,
        ideal_sensors() if sensors is None else sensors,
        duration=duration,
        dt=dt,
        control_hz=control_hz,
        state0=state0,
        seed=seed,
        log_interval=log_interval,
        plant=plant,
        health=health,
    )
    return result, autonomy


def settling_time(t, signal, target, band):
    """`|sinyal − hedef| < band` olup bir daha çıkmadığı ilk an (s).

    "İlk kez banda girdiği an" **yanlış** ölçüttür: aşımla bir anlık geçiş
    de onu sağlar. Doğru tanım, bandın içinde **kaldığı** andır.
    """
    inside = np.abs(np.asarray(signal) - target) < band
    if not inside.all():
        last_out = np.flatnonzero(~inside)[-1]
        if last_out + 1 >= len(inside):
            return float("inf")
        return float(t[last_out + 1])
    return float(t[0])


def oscillation_amplitude(t, signal, since):
    """`since` saniyesinden sonraki tepe-tepe genliğin yarısı."""
    late = np.asarray(t) > since
    if not late.any():
        raise ValueError("pencere boş")
    seg = np.asarray(signal)[late]
    return float((seg.max() - seg.min()) / 2.0)
