"""Doğrulama koşularında kullanılan temsili senaryolar.

Hepsi gönderilen konfigürasyonlardan kurulur, böylece rapor ile testler
aynı kurulumu paylaşır ve biri değişince öteki de değişir.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from uwsim.core.simulator import Simulator
from uwsim.core.state import State
from uwsim.params.loader import load_env, load_vehicle
from uwsim.physics.thrusters import NEUTRAL_PWM, ThrusterBank

REPO_ROOT = Path(__file__).resolve().parents[2]
VEHICLE = REPO_ROOT / "configs" / "vehicles" / "example_auv.yaml"
POOL = REPO_ROOT / "configs" / "environments" / "pool.yaml"
HARBOR = REPO_ROOT / "configs" / "environments" / "harbor.yaml"


@dataclass(frozen=True)
class Scenario:
    """Adlandırılmış doğrulama senaryosu.

    Attributes:
        name: Senaryo adı.
        description: Neyi zorladığı.
        sim: Hazır `Simulator`.
        state0: Başlangıç durumu.
        duration: Referans karşılaştırması için süre (s).
    """

    name: str
    description: str
    sim: Simulator
    state0: State
    duration: float


def _tumbling_state(depth: float = 5.0) -> State:
    """Altı serbestliğin hepsinin uyandığı genel başlangıç."""
    return State.from_euler(
        [0.0, 0.0, depth],
        0.25,
        0.15,
        0.40,
        nu=np.array([0.8, -0.2, 0.3, 0.1, -0.15, 0.2]),
    )


def all_scenarios() -> tuple[Scenario, ...]:
    """Doğrulama için temsili senaryo kümesi."""
    pool = load_env(POOL)
    harbor = load_env(HARBOR)
    vehicle_pool = load_vehicle(VEHICLE, pool)
    vehicle_harbor = load_vehicle(VEHICLE, harbor)

    bank = ThrusterBank.from_vehicle(vehicle_pool)
    forward = np.array([1700.0] * 4 + [NEUTRAL_PWM] * 4)

    return (
        Scenario(
            name="6dof_havuz",
            description="Tam 6-DOF, akıntısız havuz; altı serbestlik de uyanık.",
            sim=Simulator(vehicle_pool, pool),
            state0=_tumbling_state(),
            duration=2.0,
        ),
        Scenario(
            name="6dof_akinti",
            description="Tam 6-DOF, limanda akıntı (ν_r ve −M_A·a_c terimleri aktif).",
            sim=Simulator(vehicle_harbor, harbor),
            state0=_tumbling_state(),
            duration=2.0,
        ),
        Scenario(
            name="dikey_1dof",
            description="Yalnızca heave; M1 rejimi, kuvvet maskesiyle kısıtlı çözüm.",
            sim=Simulator(vehicle_pool, pool, dof_mask=np.array([0, 0, 1, 0, 0, 0], dtype=bool)),
            state0=State.rest(depth=5.0),
            duration=4.0,
        ),
        Scenario(
            name="iticili",
            description="8 itici, sabit ileri komut; durum vektörü itki bloğunu da taşır.",
            sim=Simulator(vehicle_pool, pool, thrusters=bank, command=forward, voltage=16.0),
            state0=State.rest(depth=5.0, n_thrusters=bank.n),
            duration=2.0,
        ),
    )
