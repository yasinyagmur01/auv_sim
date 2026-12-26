"""T47 -- hız yardımı sensörü (`VelocityAid`).

Sınanan şey, modelin DVL'den **ayrıldığı** yerler: irtifaya oranlı
gürültü, görüş penceresi, ilintili bias'ın oranla ölçeklenmemesi ve
ölçek hatasının sistematik olması. Beyaz gürültünün kendisi `base.py`
tarafından zaten sınanıyor; burada tekrarı değer katmaz.
"""

from __future__ import annotations

import numpy as np
import pytest

from uwsim.params.loader import load_env
from uwsim.sensors.velocity_aid import VelocityAid


class _Truth:
    """`sample` imzasının beklediği asgari gerçek durum."""

    def __init__(self, depth: float, v_b=(0.6, 0.0, 0.0), omega=(0.0, 0.0, 0.0)):
        self.p_n = np.array([0.0, 0.0, float(depth)])
        self.v_b = np.array(v_b, dtype=float)
        self.omega_b = np.array(omega, dtype=float)
        self.rotation = np.eye(3)


@pytest.fixture(scope="module")
def env():
    return load_env("configs/environments/sea.yaml")  # düz zemin, 20 m


def _mean_measurement(sensor, truth, env, n=4000, seed=3):
    rng = np.random.default_rng(seed)
    rows = []
    for k in range(n):
        for m in sensor.sample(0.001 * k, truth, None, env, rng):
            if m.name.endswith(".ground") and m.valid:
                rows.append(m.value)
    return np.asarray(rows)


def test_lock_window_is_visibility_not_acoustic_range(env):
    """Görüş penceresinin dışında kilit yok -- sessizce ölçüm üretmez.

    Bu, kamera tabanlı yardımın DVL'den ayrıldığı birinci yer: 20 m
    dipte 5 m derinlikte seyreden araç 15 m irtifadadır ve hiçbir
    kamera o irtifadan zemini göremez.
    """
    sensor = VelocityAid(max_altitude=4.0)
    rng = np.random.default_rng(0)

    yakin = {m.name: m for m in sensor.sample(0.0, _Truth(depth=17.0), None, env, rng)}
    uzak = {m.name: m for m in sensor.sample(0.1, _Truth(depth=5.0), None, env, rng)}

    assert yakin["vio.ground"].valid, "3 m irtifada kilit bekleniyordu"
    assert yakin["vio.lock"].value[0] == 1.0
    assert not uzak["vio.ground"].valid, "15 m irtifada kilit OLMAMALI"
    assert uzak["vio.lock"].value[0] == 0.0


def test_optical_flow_noise_grows_with_altitude(env):
    """`sigma_v_per_meter` irtifayla orantılı: akışın ayırt edici terimi.

    Hız = akış × irtifa olduğu için yükseldikçe aynı açısal hata daha
    büyük hız hatası demektir. Stereo VO'da bu terim sıfırdır ve fark
    tam olarak burada ölçülür.
    """
    sensor = VelocityAid(
        name="akis", sigma=np.zeros(3), sigma_per_meter=np.full(3, 0.02), max_altitude=12.0
    )
    alcak = _mean_measurement(sensor, _Truth(depth=18.0), env)  # irtifa 2 m
    sensor = VelocityAid(
        name="akis", sigma=np.zeros(3), sigma_per_meter=np.full(3, 0.02), max_altitude=12.0
    )
    yuksek = _mean_measurement(sensor, _Truth(depth=12.0), env)  # irtifa 8 m

    oran = yuksek.std(axis=0)[0] / alcak.std(axis=0)[0]
    assert oran == pytest.approx(4.0, rel=0.15), f"σ irtifayla orantılı olmalı, oran {oran:.2f}"


def test_scale_error_is_systematic_not_noise(env):
    """Ölçek hatası ortalamada kalır; gürültü gibi yıkanmaz.

    Kalibre edilmemiş düz pencere kırılmasının tehlikesi budur: uzun
    ortalama onu **yok etmez**, konum hatası hız × süre ile birikir.
    """
    sensor = VelocityAid(scale_error=0.33, sigma=np.zeros(3), max_altitude=12.0)
    rows = _mean_measurement(sensor, _Truth(depth=17.0, v_b=(0.6, 0.0, 0.0)), env)
    assert rows.mean(axis=0)[0] == pytest.approx(0.6 * 1.33, rel=1e-6)


def test_correlated_bias_is_bounded_not_a_random_walk(env):
    """Gauss-Markov bias kararlı hâlde `bias_sigma`da kalır.

    `σ·√Δt` yazmak rastgele yürüyüş olurdu ve sınırsız büyürdü; ayrım
    ölçülebilir olduğu için test ediliyor.
    """
    sensor = VelocityAid(
        sigma=np.zeros(3), bias_sigma=0.01, bias_tau=5.0, max_altitude=12.0, rate_hz=10.0
    )
    truth = _Truth(depth=17.0, v_b=(0.0, 0.0, 0.0))
    rng = np.random.default_rng(11)
    vals = []
    for k in range(20000):
        for m in sensor.sample(0.1 * k, truth, None, env, rng):
            if m.name.endswith(".ground") and m.valid:
                vals.append(m.value[0])
    arr = np.asarray(vals)
    assert arr.std() == pytest.approx(0.01, rel=0.2), (
        f"kararlı hâl σ'sı 0.01 olmalı, {arr.std():.4f}"
    )
    assert abs(arr[-5000:]).max() < 0.08, "sınırsız büyüme (rastgele yürüyüş) belirtisi"


def test_the_lever_arm_is_applied(env):
    """Sensör gövde merkezinde değilse ölçtüğü hız `v_b + ω × r`."""
    sensor = VelocityAid(sigma=np.zeros(3), position=np.array([0.0, 0.0, 0.2]), max_altitude=12.0)
    truth = _Truth(depth=17.0, v_b=(0.0, 0.0, 0.0), omega=(0.0, 0.0, 1.0))
    rng = np.random.default_rng(0)
    m = {x.name: x for x in sensor.sample(0.0, truth, None, env, rng)}["vio.ground"]
    assert np.allclose(m.value, np.cross([0.0, 0.0, 1.0], [0.0, 0.0, 0.2]))


def test_a_degenerate_configuration_is_refused():
    """Kurulamayan konfigürasyon sessizce kabul edilmez."""
    with pytest.raises(ValueError):
        VelocityAid(max_altitude=0.1, min_altitude=0.5)
    with pytest.raises(ValueError):
        VelocityAid(bias_sigma=0.01, bias_tau=0.0)
    with pytest.raises(ValueError):
        VelocityAid(dropout=1.5)
