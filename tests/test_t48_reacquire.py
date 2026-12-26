"""T48 -- yeniden-kilitlenme kovaryans şişmesi ve model tabanlı hız.

İkisi de **kilitlenmeye** (gate lock-out) karşı yazıldı: ölçüm uzun
süre gelmeyince gerçek hata, beyan edilen kovaryansın öngördüğünden
hızlı büyür; ölçüm döndüğünde NIS kapısı onu aykırı sanıp atar ve
sürüklenmeyi düzeltecek tek bilgi çöpe gider.

Ölçülen hâl (600 s görev, ZED 2i görsel odometri): hız kanalında
1472 red, GNSS'te güncellemelerin ~%83'ü. Kapıyı tamamen kapatmak
hatayı 7087 m'den 721 m'ye düşürüyordu -- yani teşhis doğruydu, ama
kapıyı kapatmak çözüm değil (gerçek aykırılar da girer).
"""

from __future__ import annotations

import numpy as np
import pytest

from uwsim.autonomy.eskf import IDX_V, Eskf, EskfConfig, NominalState
from uwsim.autonomy.nav import EskfEstimator, ThrustVelocityModel
from uwsim.params.loader import load_env, load_vehicle


@pytest.fixture(scope="module")
def vehicle():
    env = load_env("configs/environments/sea.yaml")
    return load_vehicle("configs/vehicles/example_auv.yaml", env)


# --- kovaryans şişmesi ----------------------------------------------------


def test_inflate_adds_variance_and_keeps_symmetry():
    f = Eskf(EskfConfig(), NominalState())
    before = np.diag(f.p)[IDX_V].copy()
    f.inflate(IDX_V, 0.5)
    after = np.diag(f.p)[IDX_V]
    assert np.allclose(after - before, 0.25)
    assert np.allclose(f.p, f.p.T), "simetri korunmalı"


def test_inflate_ignores_nonpositive_sigma():
    f = Eskf(EskfConfig(), NominalState())
    p0 = f.p.copy()
    f.inflate(IDX_V, 0.0)
    f.inflate(IDX_V, -1.0)
    assert np.array_equal(f.p, p0)


def test_a_measurement_rejected_before_inflation_is_accepted_after():
    """Testin asıl noktası: şişme **kapıyı geçirir**, ölçüm değişmeden.

    Aynı artık, aynı σ. Tek fark filtrenin kendi belirsizliğini doğru
    beyan etmesi. Önce reddedilip sonra kabul edilmiyorsa mekanizma
    hiçbir işe yaramıyor demektir.
    """
    sigma = np.full(3, 0.02)
    v_b = np.array([1.5, 0.0, 0.0])  # 20 s boşluktan sonra tipik sapma

    dar = Eskf(EskfConfig(), NominalState())
    assert not dar.update_dvl(v_b, sigma).accepted, "şişmeden önce kabul edilmemeliydi"

    genis = Eskf(EskfConfig(), NominalState())
    genis.inflate(IDX_V, 0.05 * 20.0)  # reacquire_accel × boşluk
    assert genis.update_dvl(v_b, sigma).accepted, "şişmeden sonra kabul edilmeliydi"


def test_inflation_only_fires_after_the_gap_and_is_capped():
    est = EskfEstimator(reacquire_gap=1.0, reacquire_accel=0.05, max_inflation=1.0)
    est._last_accepted["dvl"] = 0.0

    before = np.diag(est.filter.p)[IDX_V].copy()
    est._reacquire(0.5, "dvl", IDX_V, est.reacquire_accel)  # boşluk < eşik
    assert np.allclose(np.diag(est.filter.p)[IDX_V], before), "eşik altında şişmemeli"
    assert "dvl" not in est.n_inflated

    est._reacquire(1000.0, "dvl", IDX_V, est.reacquire_accel)  # boşluk çok büyük
    grown = np.diag(est.filter.p)[IDX_V] - before
    assert np.allclose(grown, est.max_inflation**2), "üst sınır uygulanmalı"
    assert est.n_inflated["dvl"] == 1


def test_the_gap_is_measured_from_the_last_accepted_update():
    """Reddedilen güncelleme boşluğu sıfırlamaz.

    Sıfırlasaydı kilitlenme kendi kendini beslerdi: her red "ölçüm
    geldi" sayılır, boşluk hiç büyümez, şişme hiç tetiklenmez ve filtre
    sonsuza kadar reddetmeye devam ederdi.
    """
    est = EskfEstimator()

    class _Red:
        accepted = False

    class _Kabul:
        accepted = True

    est._note(10.0, "dvl", _Red())
    assert "dvl" not in est._last_accepted
    est._note(12.0, "dvl", _Kabul())
    assert est._last_accepted["dvl"] == 12.0


def test_rejections_of_the_model_channel_are_counted_separately():
    """Model sözde-ölçümü `dvl` sayacına karışmaz (karar 201)."""
    f = Eskf(EskfConfig(), NominalState())
    f.update_dvl(np.array([9.0, 0.0, 0.0]), np.full(3, 0.001), name="model")
    assert f.n_rejected.get("model", 0) == 1
    assert f.n_rejected.get("dvl", 0) == 0


# --- model tabanlı hız ----------------------------------------------------


def _settle(vehicle, f, yaw_rate=0.0, seconds=60.0):
    model = ThrustVelocityModel(vehicle)
    for _ in range(int(seconds / 0.02)):
        v = model.step(f, yaw_rate, 0.02)
    return v


def test_the_thrust_model_settles_on_the_closed_form(vehicle):
    """Düz seyirde kararlı hız `τ = a·u + b·u|u|` çözümüdür, işareti itkininkidir."""
    f = np.zeros(vehicle.n_thrusters)
    f[:4] = 10.0  # dört yatay itici
    v = _settle(vehicle, f)
    drag = np.asarray(vehicle.d_lin)[0] * v[0] + np.asarray(vehicle.d_quad)[0] * v[0] * abs(v[0])
    assert drag == pytest.approx((np.asarray(vehicle.b_thr) @ f)[0], rel=1e-6)
    assert _settle(vehicle, -f)[0] == pytest.approx(-v[0], rel=1e-6)
    assert np.allclose(_settle(vehicle, np.zeros(vehicle.n_thrusters)), 0.0)


def test_the_thrust_model_knows_inertia_and_the_outward_slip(vehicle):
    f = np.zeros(vehicle.n_thrusters)
    f[:4] = 10.0
    early, late = _settle(vehicle, f, seconds=0.2), _settle(vehicle, f)
    assert 0.0 < early[0] < 0.5 * late[0], "araç anında hızlanmış sayılıyor"
    # Sancağa (r > 0) dönen araç iskeleye (v < 0) kayar.
    assert _settle(vehicle, f, yaw_rate=0.3)[1] < -0.05
    assert _settle(vehicle, f, yaw_rate=-0.3)[1] > 0.05


def test_the_model_is_used_only_when_the_primary_aid_is_silent():
    """Ölçüm varken model **eklenmez**.

    Eklemek, aynı büyüklüğün birbirine bağımlı iki kestirimini bağımsız
    gözlem saymak olurdu; kovaryans sahte biçimde küçülür ve NEES düşer.
    """
    est = EskfEstimator(dvl_channel=None, model_velocity=lambda *_: np.array([0.5, 0.0, 0.0]))
    assert est.n_model_used == 0

    from uwsim.core.bus import MeasurementBus

    bus = MeasurementBus()
    bus.set_time(0.0)
    est.update(0.0, bus)
    assert est.n_model_used == 1, "birincil yardım yokken model devreye girmeliydi"
