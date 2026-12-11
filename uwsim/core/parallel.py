"""Paralel koşu: tohum başına süreç, **bit düzeyinde** sıralıyla aynı.

Determinizm kuralı (SIM_SPEC 2.3) paralelleştirmeyle pazarlık edilemez.
Bunu sağlayan tasarım kararı: işçi süreçlere **durum nesnesi değil,
tarif** gönderilir. Her işçi konfigürasyonu kendisi yükler, RNG'sini
kendi tohumundan türetir ve hiçbir şey paylaşmaz. Böylece

* sonuç işçi sayısından, işçi sırasından ve platformdan bağımsızdır,
* Windows'un `spawn` başlatma yöntemi (fork yok) bir sorun değil,
  gereklilik olur: paylaşılan durum zaten yasak.

`workers=1` yolu ile `workers=N` yolu **aynı** `run_one` çağrısını
yapar; aradaki tek fark çağrının hangi süreçte olduğudur. T43 bunu
bit düzeyinde karşılaştırır.
"""

from __future__ import annotations

import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from typing import Any

import numpy as np


@dataclass(frozen=True)
class RunSpec:
    """Bir koşunun tam tarifi: yalnızca yollar ve sayılar, nesne yok.

    Nesne göndermemenin nedeni sadece pickle kolaylığı değil: tarif
    bütünüyle veriyse, koşu başka bir makinede ve başka bir zamanda
    birebir tekrar edilebilir. `config_hash` ile birlikte bu, sonucun
    kaynağını belgeler.

    Args:
        vehicle: Araç YAML yolu.
        env: Ortam YAML yolu.
        seed: Tohum; bütün rastgelelik bundan türetilir.
        duration: Koşu süresi (s).
        dt: İntegrasyon adımı (s).
        state0: Başlangıç durumu vektörü (13+n) ya da `None`.
        command: Sabit itici komutu (PWM) ya da `None`.
        voltage: Sabit gerilim (V) ya da `None`.
        overrides: Araç/ortam parametre üzerine yazmaları (M5'in
            `sampling.py` çıktısı buraya girer).
        log_interval: Kayıt aralığı (s).
    """

    vehicle: str
    env: str
    seed: int
    duration: float = 10.0
    dt: float = 0.005
    state0: tuple[float, ...] | None = None
    command: tuple[float, ...] | None = None
    voltage: float | None = None
    overrides: tuple[tuple[str, float], ...] = ()
    log_interval: float | None = None
    label: str = ""


def run_one(spec: RunSpec) -> dict[str, Any]:
    """Tek koşu; modül düzeyinde olmak zorunda (pickle edilebilirlik).

    Döndürülen sözlük yalnızca dizi ve skaler içerir, böylece süreçler
    arası taşınması ucuz ve kayıpsızdır.
    """
    from uwsim.core.simulator import Simulator
    from uwsim.core.state import State
    from uwsim.params.loader import load_env, load_vehicle
    from uwsim.physics.thrusters import ThrusterBank

    env = load_env(spec.env)
    vehicle = load_vehicle(spec.vehicle, env)
    if spec.overrides:
        vehicle = _apply_overrides(vehicle, dict(spec.overrides))
    bank = ThrusterBank.from_vehicle(vehicle)

    state0 = None if spec.state0 is None else State.from_vector(np.array(spec.state0, dtype=float))
    sim = Simulator(
        vehicle,
        env,
        thrusters=bank,
        command=None if spec.command is None else np.array(spec.command, dtype=float),
        voltage=spec.voltage,
    )
    result = sim.run(
        duration=spec.duration,
        dt=spec.dt,
        state0=state0,
        log_interval=spec.log_interval,
    )
    return {
        "seed": spec.seed,
        "label": spec.label,
        "t": np.asarray(result.t, dtype=float),
        "x": np.asarray(result.states, dtype=float),
        "nu_dot": np.asarray(result.nu_dot, dtype=float),
    }


def _apply_overrides(vehicle, overrides: dict[str, float]):
    """Üzerine yazmaları araç parametrelerine uygular.

    Yalnızca skaler alanlar ve `d_lin`/`d_quad` bileşenleri desteklenir
    (`d_lin[2]` gibi). Tanınmayan bir anahtar **hata verir**: sessizce
    yok saymak, kampanyanın aslında hiçbir şeyi değiştirmediğini
    saklardı.
    """
    import dataclasses

    changes: dict[str, Any] = {}
    arrays: dict[str, np.ndarray] = {}
    for key, value in overrides.items():
        if "[" in key and key.endswith("]"):
            name, _, rest = key.partition("[")
            index = int(rest[:-1])
            if not hasattr(vehicle, name):
                raise KeyError(f"araçta böyle bir alan yok: {name!r}")
            if name not in arrays:
                arrays[name] = np.array(getattr(vehicle, name), dtype=float)
            arrays[name][index] = float(value)
            continue
        if not hasattr(vehicle, key):
            raise KeyError(f"araçta böyle bir alan yok: {key!r}")
        changes[key] = float(value)
    changes.update(arrays)
    return dataclasses.replace(vehicle, **changes)


def run_many(
    specs,
    workers: int | None = 1,
    chunksize: int = 1,
) -> list[dict[str, Any]]:
    """Koşuları sırayla ya da süreç havuzunda koşar.

    Args:
        specs: `RunSpec` dizisi.
        workers: `None` ya da 1 ise sıralı; `>1` ise o kadar süreç;
            `0` ise `os.cpu_count()`.
        chunksize: Havuzun parça boyutu.

    Returns:
        Sonuçlar **girdi sırasıyla**. Havuz tamamlanma sırasıyla döner;
        sıraya geri koymak bit düzeyinde eşitliğin parçasıdır (aynı
        sonuç kümesi, aynı sırada).
    """
    specs = list(specs)
    if not specs:
        return []
    if workers in (None, 1):
        return [run_one(spec) for spec in specs]
    count = os.cpu_count() or 1 if workers == 0 else int(workers)
    with ProcessPoolExecutor(max_workers=count) as pool:
        return list(pool.map(run_one, specs, chunksize=chunksize))


def results_identical(a: dict[str, Any], b: dict[str, Any]) -> bool:
    """İki sonucun **bit düzeyinde** aynı olup olmadığı.

    `np.array_equal` kullanılır, `allclose` değil: determinizm kuralı
    yaklaşık eşitlik değil, birebir eşitlik ister. NaN varsa ikisinde de
    aynı yerde olmak zorunda.
    """
    if a["seed"] != b["seed"]:
        return False
    for key in ("t", "x", "nu_dot"):
        if not np.array_equal(a[key], b[key], equal_nan=True):
            return False
    return True


@dataclass
class CampaignResult:
    """Bir kampanyanın çıktısı: koşular ve kaynağı."""

    runs: list[dict[str, Any]] = field(default_factory=list)
    workers: int = 1

    def final_states(self) -> np.ndarray:
        """Her koşunun son durumu; `(N, 13+n)`."""
        return np.array([run["x"][-1] for run in self.runs], dtype=float)

    def seeds(self) -> tuple[int, ...]:
        return tuple(run["seed"] for run in self.runs)
