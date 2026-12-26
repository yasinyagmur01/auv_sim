"""Görsel DVL kampanyası: kamera GERÇEKTEN kilitlenince DVL'siz görev yürüyor mu.

`tools.faz1_kampanya` bu soruyu cevaplamıyor: oradaki bütün kipler 5 m
derinlikte, 20 m dipte uçuyor, yani irtifa 15 m ve akış kilidi (2 m) hiç
kurulmuyor. `samandira` ile `samandira_akissiz` bu yüzden birebir aynı.

Üç şey bilerek zorlaştırıldı:

* seyir ve arama **irtifayla** sürülüyor (kilit için zorunlu),
* kilit kaybı örnek başına değil **patlamalı** (iki durumlu Markov):
  %70 bağımsız kayıp 20 Hz'te zararsızdır, 20 s'lik kör uçuş değildir,
* itkiden türeyen hız `MODEL_SCALE` ile bozuluyor: filtre plantla aynı
  katsayıları kullanırsa sonuç ters suçtur.

shortcut: patlamalı kayıp ve model hatası çocuk süreçte yama ile
giriliyor; `VelocityAid` ve `MissionSetup` bu alanları kazanınca yama
kaldırılmalı.

`_gps` kiplerinde GPS yalnız filtreye **bağlıdır**: durum makinesi yüzeyde fix
beklemediği için ilk 300 s'de tek fix gelmiyor, sonuç fiilen ölü hesaptır.

    python -m tools.gorsel_dvl_kampanya --seeds 10 --workers 18 --json runs/gorsel_dvl/kampanya.json
"""

from __future__ import annotations

import argparse
import json
import statistics
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

from tools.faz1_kampanya import make_config

SENSORS = "configs/sensors/auv_2027_akis.yaml"
BOTTOM = 8.0
ALTITUDE = 1.2
CURRENT = [0.10, 0.10, 0.0]
MODEL_SCALE = 1.15
MEAN_OUTAGE = 20.0

#: ad -> (kör süre oranı, model açık mı, GPS açık mı, sensör değişiklikleri)
CASES: dict[str, tuple[float, bool, bool, dict]] = {
    "kamerasiz_model_gps": (1.0, True, True, {}),
    "kamera_tam_gpssiz": (0.0, True, False, {}),
    "kamera_tam_gps": (0.0, True, True, {}),
    "kor30_gps": (0.3, True, True, {}),
    "kor60_gps": (0.6, True, True, {}),
    "kor60_gps_modelsiz": (0.6, False, True, {}),
    "kor80_gps": (0.8, True, True, {}),
    "olcek_7_5_gps": (0.3, True, True, {"sensors.akis.scale_error": 0.075}),
    "olcek_33_gps": (0.3, True, True, {"sensors.akis.scale_error": 0.33}),
}


def outage_step(blind: bool, dt: float, fraction: float, rng, mean: float = MEAN_OUTAGE) -> bool:
    """İki durumlu Markov: kör kalma ortalaması `mean` s, uzun dönem oranı `fraction`."""
    if fraction <= 0.0 or fraction >= 1.0:
        return fraction >= 1.0
    tau = mean if blind else mean * (1.0 - fraction) / fraction
    return blind ^ bool(rng.random() < 1.0 - np.exp(-dt / tau))


def _worker(job) -> dict:
    name, sensors, env, field, seed, duration = job
    import uwsim.mission.run as run_mod
    from uwsim.core.bus import Measurement
    from uwsim.mission.autonomy import MissionProfile
    from uwsim.sensors.velocity_aid import VelocityAid

    fraction, model, gps, _ = CASES[name]
    outage_rng = np.random.default_rng(10_000 + seed)
    state = {"blind": fraction > 0.0, "t": 0.0, "n": 0, "lock": 0}
    original_sample = getattr(VelocityAid, "_ham_sample", VelocityAid.sample)
    VelocityAid._ham_sample = original_sample

    def sample(self, t, truth, vehicle, env_, rng):
        out = original_sample(self, t, truth, vehicle, env_, rng)
        state["blind"] = outage_step(state["blind"], max(0.0, t - state["t"]), fraction, outage_rng)
        state["t"] = t
        if state["blind"]:
            zero = np.zeros(3)
            out[0] = Measurement(f"{self.name}.ground", t, zero, valid=False, sigma=zero)
            out[1] = Measurement(f"{self.name}.lock", t, [0.0], sigma=[0.0])
        state["n"] += 1
        state["lock"] += int(out[0].valid)
        return out

    original_model = getattr(run_mod, "_ham_model", run_mod.velocity_from_thrust)
    run_mod._ham_model = original_model
    VelocityAid.sample = sample
    run_mod.velocity_from_thrust = lambda v, f: MODEL_SCALE * original_model(v, f)

    run = run_mod.run_mission(
        run_mod.MissionSetup(
            sensors=sensors,
            env=env,
            field=field,
            seed=seed,
            duration=duration,
            gnss=gps,
            buoy=False,
            model_velocity=model,
            estimate_current=model,
            profile=MissionProfile(cruise_altitude=ALTITUDE, search_altitude=ALTITUDE),
        )
    )
    truth_ch, nav_ch = run.result.channels["truth.p_n"], run.result.channels["nav.p_n"]
    truth = np.asarray(truth_ch.values, dtype=float)
    error = np.hypot(*(truth - np.asarray(nav_ch.at(truth_ch.t), dtype=float))[:, :2].T)
    return {
        "name": name,
        "seed": seed,
        "gp": float(run.card.gp),
        "aborted": bool(run.card.aborted),
        "earned": {k: bool(v) for k, v in run.card.earned.items()},
        "err_median": float(np.median(error)),
        "err_p95": float(np.percentile(error, 95)),
        "err_final": float(error[-1]),
        "lock": state["lock"] / max(1, state["n"]),
        "path": float(np.hypot(*np.diff(truth[:, :2], axis=0).T).sum()),
        "surfacings": int(run.card.surfacings),
        "surface_seconds": float(run.card.surface_seconds),
    }


def _variant(directory: Path, source: str, edit) -> str:
    tree = yaml.safe_load(Path(source).read_text(encoding="utf-8"))
    edit(tree)
    path = directory / Path(source).name
    path.write_text(yaml.safe_dump(tree, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return str(path)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--duration", type=float, default=600.0)
    parser.add_argument("--workers", type=int, default=18)
    parser.add_argument("--cases", nargs="*", default=list(CASES), choices=list(CASES))
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()

    directory = Path(tempfile.mkdtemp(prefix="gorsel_dvl_"))

    def edit_env(tree):
        tree["current_n"]["value"] = CURRENT
        tree["seabed"]["flat_depth"]["value"] = BOTTOM

    env = _variant(directory, "configs/environments/sea.yaml", edit_env)
    field = _variant(
        directory,
        "configs/fields/teknofest_2027.yaml",
        lambda tree: tree.__setitem__("bottom_depth", BOTTOM),
    )
    jobs = []
    for name in args.cases:
        sensors = make_config(directory, name, CASES[name][3], base=SENSORS)
        jobs += [(name, sensors, env, field, s, args.duration) for s in range(1, args.seeds + 1)]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        rows = list(pool.map(_worker, jobs))

    print(
        f"{'kip':22s} {'GP':>5s} {'kilit':>6s} {'medyan':>8s} {'p95':>8s} {'son':>8s} {'iptal':>6s}"
    )
    for name in args.cases:
        r = [x for x in rows if x["name"] == name]
        med = lambda key, r=r: statistics.median(x[key] for x in r)  # noqa: E731
        print(
            f"{name:22s} {statistics.fmean(x['gp'] for x in r):5.1f} {med('lock'):6.2f} "
            f"{med('err_median'):8.2f} {med('err_p95'):8.2f} {med('err_final'):8.2f} "
            f"{sum(x['aborted'] for x in r):3d}/{len(r)}"
        )
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
