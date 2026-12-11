"""SIM_SPEC 11'in tasarım şartı: kuvvet kaynakları takılıp çıkarılabilmeli.

SIM_SPEC 11 der ki: *"`simulator.py` bu genişlemelere izin verecek şekilde
tasarlanmalı: kuvvet kaynakları bir listeye eklenen bileşenler olmalı
(`ForceSource` arayüzü)."*

Bu dosya o şartı iddia etmek yerine **kanıtlar**: `uwsim` içinde hiçbir
satır değiştirmeden yeni bir kuvvet kaynağı tanımlanır, simülatöre takılır
ve kuvvet dökümünde, CSV'de, meta veride ve enerji denetiminde doğru
görünür. Bu aynı zamanda kapsam dışı bırakılan kablo modeli (`τ_ext`,
SIM_SPEC 11) için şablondur.
"""

from __future__ import annotations

import json
from dataclasses import dataclass

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.core.simulator import Simulator, default_sources
from uwsim.core.state import State
from uwsim.io.logger import read_csv, write_run
from uwsim.params.loader import load_env, load_vehicle
from uwsim.verify.energy import power_by_source


@dataclass(frozen=True)
class ConstantTether:
    """Kapsam dışı kablo modelinin yerine basit bir dış kuvvet (`τ_ext`).

    Gövde çerçevesinde sabit bir kuvvet ve bağlantı noktasından doğan
    moment uygular. Gerçek kablo modeli (topaklanmış kütle zinciri)
    SIM_SPEC 11'de kapsam dışıdır; buradaki amaç arayüzün çalıştığını
    göstermek.
    """

    force_b: np.ndarray
    attach_b: np.ndarray
    name: str = "tether"

    def wrench(self, t: float, state: State, vehicle, env) -> np.ndarray:
        return np.concatenate([self.force_b, np.cross(self.attach_b, self.force_b)])


@pytest.fixture
def setup(tmp_path):
    env = load_env(write_env(tmp_path, rho=1000.0))
    return load_vehicle(write_vehicle(tmp_path, volume=0.023446483180428136), env), env


@pytest.fixture
def tether():
    return ConstantTether(force_b=np.array([-3.0, 1.5, 0.0]), attach_b=np.array([-0.25, 0.0, -0.1]))


def test_a_new_force_source_needs_no_change_to_uwsim(setup, tether):
    vehicle, env = setup
    sim = Simulator(vehicle, env, sources=(*default_sources(), tether))
    assert "tether" in [s.name for s in sim.sources]

    wrenches = sim.wrenches(0.0, State.rest(depth=5.0))
    np.testing.assert_allclose(wrenches["tether"][0:3], tether.force_b)
    np.testing.assert_allclose(wrenches["tether"][3:6], np.cross(tether.attach_b, tether.force_b))


def test_the_new_source_actually_changes_the_trajectory(setup, tether):
    vehicle, env = setup
    plain = Simulator(vehicle, env).run(10.0, 1e-3, State.rest(depth=5.0), log_interval=1.0)
    pulled = Simulator(vehicle, env, sources=(*default_sources(), tether)).run(
        10.0, 1e-3, State.rest(depth=5.0), log_interval=1.0
    )
    assert np.linalg.norm(pulled.p_n[-1] - plain.p_n[-1]) > 0.1


def test_the_new_source_appears_in_the_breakdown_and_sums_to_total(setup, tether):
    vehicle, env = setup
    result = Simulator(vehicle, env, sources=(*default_sources(), tether)).run(
        5.0, 1e-3, State.rest(depth=5.0), log_interval=0.5
    )
    total = sum(result.forces.values())
    np.testing.assert_allclose(total, result.total, rtol=1e-12, atol=1e-12)
    assert "tether" in result.forces


def test_the_new_source_appears_in_the_csv_and_metadata(tmp_path, setup, tether):
    vehicle, env = setup
    result = Simulator(vehicle, env, sources=(*default_sources(), tether)).run(
        2.0, 1e-3, State.rest(depth=5.0), log_interval=0.5
    )
    csv_path, meta_path = write_run(tmp_path / "tether.csv", result, vehicle, env)

    header, data = read_csv(csv_path)
    for i, axis in enumerate("XYZKMN"):
        np.testing.assert_array_equal(
            data[:, header.index(f"tau_tether_{axis}")], result.forces["tether"][:, i]
        )
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    assert "tether" in meta["force_sources"]
    assert meta["source"] == "sim"


def test_the_new_source_appears_in_the_power_audit(setup, tether):
    vehicle, env = setup
    result = Simulator(vehicle, env, sources=(*default_sources(), tether)).run(
        5.0, 1e-3, State.rest(depth=5.0), log_interval=0.1
    )
    power = power_by_source(result)
    assert "tether" in power
    others = sum(v for k, v in power.items() if k != "TOTAL")
    np.testing.assert_allclose(others, power["TOTAL"], rtol=1e-12, atol=1e-12)


def test_sources_can_be_removed_too(setup):
    """Kaynak listesi hem eklemeye hem çıkarmaya açık olmalı."""
    vehicle, env = setup
    sim = Simulator(vehicle, env, sources=())
    assert sim.sources == ()
    result = sim.run(1.0, 1e-3, State.rest(depth=5.0), log_interval=0.5)
    np.testing.assert_allclose(result.total, 0.0, atol=0.0)
    np.testing.assert_allclose(result.nu_dot, 0.0, atol=0.0)


def test_duplicate_source_names_are_rejected(setup, tether):
    """Aynı adı taşıyan iki kaynak reddedilmeli.

    Kuvvet dökümü ada göre anahtarlanır; iki kaynak aynı adı taşısa toplam
    kuvvet yine doğru olurdu ama döküm birini yutar ve hata ayıklamanın
    birincil aracı sessizce yanıltıcı hâle gelirdi. `Simulator` bunu
    kurulurken engeller.
    """
    vehicle, env = setup
    with pytest.raises(ValueError, match="tekil olmalı"):
        Simulator(vehicle, env, sources=(tether, tether))


def test_a_source_name_clashing_with_a_builtin_is_rejected(setup):
    """Yerleşik bir kaynağın adını kullanmak da aynı nedenle engellenir."""
    vehicle, env = setup

    @dataclass(frozen=True)
    class Impostor:
        name: str = "damping"

        def wrench(self, t, state, vehicle, env):
            return np.zeros(6)

    with pytest.raises(ValueError, match="tekil olmalı"):
        Simulator(vehicle, env, sources=(*default_sources(), Impostor()))
