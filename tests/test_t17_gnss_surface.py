"""T17 -- GNSS yüzey kapısı ve fix süresi.

Görevin omurgası: araç su altında konumunu bilemez, yüzeye çıkınca GPS
hatayı sıfırlar. Bu dosya üç şeyi sınar:

1. **Yüzey kapısı yönelime bağlıdır.** Fix, anten konumuna göre belirlenir
   (`z_anten = (p_n + R(q)·r_gps)[2] < 0`), aracın referans noktasına göre
   değil. Araç yatıkken anten suya girebilir.
2. **TTFF bedavaya gelmez.** Yüzeye çıkıştan `ttff` saniye geçmeden fix
   yoktur ve suya girince sayaç sıfırlanır: her yüzeye çıkış bedeli
   yeniden öder. `SP = GP × (kalan/600)` olduğu için bu doğrudan puandır.
3. **Hata ilintilidir.** Gauss-Markov bileşeninin örneklem sapması
   `σ_corr`'a yakınsar ve ardışık örnekler **bağımsız değildir** (ilinti
   katsayısı `exp(−Δt/τ)`). Beyaz varsayımı kestirimciyi iyimser yapar;
   T29 bunu yakalar.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.autonomy.base import BusProbe
from uwsim.core.scheduler import HealthPolicy, TruthView, build_closed_loop, run_closed_loop
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.sensors.base import sensor_rng
from uwsim.sensors.gnss import Gnss


@pytest.fixture
def setup(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.0232), env)
    return vehicle, env


def _truth(state: State) -> TruthView:
    return TruthView(state, 0.0, lambda t, st: (np.zeros(6), np.zeros(6)))


def _sample(gnss: Gnss, state: State, t: float, vehicle, env, rng):
    out = {m.name: m for m in gnss.sample(t, _truth(state), vehicle, env, rng)}
    return out[gnss.name], out[f"{gnss.name}.fix"]


def test_no_fix_while_submerged(setup):
    vehicle, env = setup
    gnss = Gnss(rate_hz=1.0, ttff=0.0, sigma_white=0.5)
    rng = sensor_rng(1, "gnss")

    pos, fix = _sample(gnss, State.rest(depth=3.0), 0.0, vehicle, env, rng)
    assert not pos.valid
    assert fix.value[0] == 0.0


def test_the_gate_uses_the_antenna_not_the_reference_point(setup):
    """Anten gövde üstünde: araç z=+0.1'de iken anten su üstünde olabilir."""
    vehicle, env = setup
    gnss = Gnss(rate_hz=1.0, ttff=0.0, position=[0.0, 0.0, -0.15])
    rng = sensor_rng(2, "gnss")

    # Referans noktası suyun 10 cm altında, anten 5 cm üstünde.
    assert gnss.antenna_depth(_truth(State.rest(depth=0.10))) == pytest.approx(-0.05)
    _, fix = _sample(gnss, State.rest(depth=0.10), 0.0, vehicle, env, rng)
    assert fix.value[0] == 1.0

    # 20 cm derinde anten de su altında.
    gnss.reset()
    assert gnss.antenna_depth(_truth(State.rest(depth=0.20))) == pytest.approx(0.05)
    _, fix = _sample(gnss, State.rest(depth=0.20), 0.0, vehicle, env, rng)
    assert fix.value[0] == 0.0


def test_the_antenna_gate_depends_on_attitude(setup):
    """Araç 90° yana yatınca gövde üstündeki anten suya girer."""
    vehicle, env = setup
    gnss = Gnss(rate_hz=1.0, ttff=0.0, position=[0.0, 0.0, -0.15])

    upright = _truth(State.rest(depth=0.10))
    rolled = _truth(State.from_euler([0.0, 0.0, 0.10], math.pi / 2.0, 0.0, 0.0))
    assert gnss.antenna_depth(upright) < 0.0  # su üstünde
    assert gnss.antenna_depth(rolled) == pytest.approx(0.10)  # anten yana döndü, suda


def test_the_first_fix_arrives_exactly_ttff_after_surfacing(setup):
    vehicle, env = setup
    ttff = 5.0
    gnss = Gnss(rate_hz=1.0, ttff=ttff, warm_ttff=ttff, warm_hold=0.0)
    rng = sensor_rng(3, "gnss")
    surface = State.rest(depth=-0.05)

    fixes = []
    for k in range(12):
        _, fix = _sample(gnss, surface, float(k), vehicle, env, rng)
        fixes.append(fix.value[0])

    # t=0'da yüzeye çıkıldı; ilk fix t=5'te.
    assert fixes[:5] == [0.0] * 5
    assert fixes[5:] == [1.0] * 7


def test_submerging_resets_the_fix_timer(setup):
    """Her yüzeye çıkış TTFF bedelini yeniden öder."""
    vehicle, env = setup
    gnss = Gnss(rate_hz=1.0, ttff=3.0, warm_ttff=3.0, warm_hold=0.0)
    rng = sensor_rng(4, "gnss")
    surface, under = State.rest(depth=-0.05), State.rest(depth=2.0)

    seq = [surface] * 4 + [under] * 2 + [surface] * 4
    fixes = [_sample(gnss, s, float(k), vehicle, env, rng)[1].value[0] for k, s in enumerate(seq)]

    assert fixes[0:3] == [0.0, 0.0, 0.0]  # TTFF bekleniyor
    assert fixes[3] == 1.0  # t=3'te fix
    assert fixes[4:6] == [0.0, 0.0]  # suya girdi
    assert fixes[6:9] == [0.0, 0.0, 0.0]  # sayaç sıfırlandı, yeniden bekliyor
    assert fixes[9] == 1.0  # t=9 = 6 + 3


def test_warm_start_is_faster_after_a_short_dive(setup):
    """Kısa bir dalıştan sonra sıcak fix süresi geçerlidir."""
    vehicle, env = setup
    gnss = Gnss(rate_hz=1.0, ttff=30.0, warm_ttff=2.0, warm_hold=10.0)
    rng = sensor_rng(5, "gnss")
    surface, under = State.rest(depth=-0.05), State.rest(depth=2.0)

    # 0-2 s yüzeyde (soğuk bekliyor), 3-5 s dalgın (3 s < warm_hold),
    # 6+ s yüzeyde -> sıcak fix 2 s sonra.
    seq = [surface] * 3 + [under] * 3 + [surface] * 5
    fixes = [_sample(gnss, s, float(k), vehicle, env, rng)[1].value[0] for k, s in enumerate(seq)]

    assert sum(fixes[0:6]) == 0.0
    assert fixes[6:8] == [0.0, 0.0]
    assert fixes[8] == 1.0  # t=8 = 6 + warm_ttff


def test_the_correlated_error_is_not_white(setup):
    """Gauss-Markov bileşeni: sapma σ_corr'a yakınsar, ilinti exp(−Δt/τ)."""
    vehicle, env = setup
    sigma_corr, tau, rate = 2.0, 50.0, 1.0
    gnss = Gnss(rate_hz=rate, ttff=0.0, sigma_corr=sigma_corr, tau_corr=tau)
    rng = sensor_rng(6, "gnss")
    surface = State.rest(depth=-0.05)

    n = 40_000
    errors = np.empty(n)
    for k in range(n):
        pos, _ = _sample(gnss, surface, float(k) / rate, vehicle, env, rng)
        errors[k] = pos.value[0]  # gerçek x = 0 olduğu için ölçüm = hata

    rel = 1.0 / math.sqrt(2.0 * (n - 1))
    assert float(np.std(errors, ddof=1)) == pytest.approx(sigma_corr, rel=20 * rel)

    expected_rho = math.exp(-(1.0 / rate) / tau)
    rho = float(np.corrcoef(errors[:-1], errors[1:])[0, 1])
    assert rho == pytest.approx(expected_rho, abs=0.02)
    assert rho > 0.9, "ilintili hata beyaz çıktı: Gauss-Markov uygulanmıyor"


@pytest.mark.slow
def test_rising_vehicle_fix(tmp_path):
    """Uçtan uca: araç yüzeye çıkınca GNSS fix verir, önce vermez."""
    env = load_env(write_env(tmp_path, rho=1000.0))
    vehicle = load_vehicle(write_vehicle(tmp_path, volume=0.030), env)

    gnss = Gnss(rate_hz=2.0, ttff=1.0, warm_ttff=1.0, sigma_white=0.5, position=[0, 0, -0.1])
    sim, hold = build_closed_loop(vehicle, env)
    probe = BusProbe("gnss.fix", n=sim.n_thrusters)

    result = run_closed_loop(
        sim,
        hold,
        probe,
        [gnss],
        duration=10.0,
        dt=1e-3,
        control_hz=50.0,
        state0=State.rest(depth=2.0),
        seed=9,
        log_interval=0.1,
        health=HealthPolicy(surface_breach="ignore"),
    )

    flags = probe.values()[:, 0]
    assert flags[0] == 0.0, "başlangıçta dalgınken fix olmamalı"
    assert flags[-1] == 1.0, "yüzeye çıktıktan sonra fix olmalı"
    first_fix = probe.first_time_where(lambda v: v[0] == 1.0)
    assert first_fix is not None and first_fix > 1.0
    assert result.sim.p_n[-1, 2] < 0.0  # gerçekten yüzeye çıkmış
