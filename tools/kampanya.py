"""Tam görev kampanyası: hangi mimari kaç puan alıyor.

`faz1_kampanya`, `gorsel_dvl_kampanya` ve `optics_campaign` eski ölçümleri
yeniden üretmek için duruyor; yeni ölçüm buradan yapılır. Farkları:

* **Her koşu bittiği anda diske yazılır** (`--out`, satır başına bir JSON).
  Yarıda kesilen kampanya aynı komutla kaldığı yerden sürer.
* Bütün kipler aynı, zorlaştırılmış dünyada koşar: 8 m dip, 0,14 m/s
  akıntı, %15 yanlış itki modeli, patlamalı kamera kaybı ve karenin
  içinde **rastgele** yerde duran obje.

    python -m tools.kampanya --seeds 8 --out runs/kampanya/deneme.jsonl
    python -m tools.kampanya --ozet runs/kampanya/deneme.jsonl

Dip derinliği, akıntı ve model hatası ölçülene kadar **varsayımdır**.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import yaml

from tools.faz1_kampanya import _set
from tools.gorsel_dvl_kampanya import outage_step

SENSORS_BUOY = "configs/sensors/auv_2027_samandira.yaml"
SENSORS_CAMERA = "configs/sensors/auv_2027_akis.yaml"
CONFIG_DIR = Path("runs/kampanya/konfig")
KEYS = ("kare1_yuzey", "kare2_yuzey", "tespit_gosterim", "tespit_dogru_kare", "varis")
RAW_COMPASS = [1970.0, 1970.0, 1300.0]

#: Her kipin üzerine yazdığı ortak dünya.
WORLD = {
    "bottom": 8.0,
    "current": 0.14,  # m/s, kuzeydoğuya
    "model_scale": 1.15,
    "blind": 0.3,  # kameranın kör olduğu sürenin payı
    "cruise": 1.2,  # seyir irtifası (m)
    "search": 1.2,  # arama irtifası (m)
    "lanes": 4.0,
    "ntu": None,  # verilirse optik tespit modeli, bu bulanıklıkta
    "sensors": SENSORS_BUOY,
    "gnss": False,
    "set": {},  # sensör dosyasında değişen alanlar
}

#: Kip adı -> dünyadan farkı.
CASES: dict[str, dict] = {
    "samandira": {},
    "samandira_kamerasiz": {"blind": 1.0},
    "samandira_acisiz": {
        "set": {
            "sensors.buoy.azimuth_sigma": math.radians(30.0),
            "sensors.buoy.offset_fraction": 0.05,
        }
    },
    "samandira_ham_pusula": {"set": {"sensors.mag.hard_iron": RAW_COMPASS}},
    "gps_arac": {"sensors": SENSORS_CAMERA, "gnss": True},
    "gps_arac_kor60": {"sensors": SENSORS_CAMERA, "gnss": True, "blind": 0.6},
    "gps_arac_kamerasiz": {"sensors": SENSORS_CAMERA, "gnss": True, "blind": 1.0},
    "gps_arac_ham_pusula": {
        "sensors": SENSORS_CAMERA,
        "gnss": True,
        "set": {"sensors.mag.hard_iron": RAW_COMPASS},
    },
    "kamera_yalniz": {"sensors": SENSORS_CAMERA},
    # Tespit gerçekten kameradan. İrtifa suya göre: bulanıkta alçak, berrakta
    # yüksek ve seyrek halka. 0,45 m'nin altında hız kamerası kör kalır (karar 424).
    "optik_6ntu": {"ntu": 6.0, "search": 0.5, "lanes": 0.57},
    "optik_1ntu": {"ntu": 1.0, "search": 0.8, "lanes": 1.0},
    "optik_6ntu_yuksek": {"ntu": 6.0},
}

#: Tarama: `samandira` ve `gps_arac` üzerinde tek değişken.
SWEEPS: dict[str, list[dict]] = {
    "akinti": [{"current": v} for v in (0.0, 0.3, 0.5)],
    "model": [{"model_scale": v} for v in (0.7, 1.0, 1.4)],
    "dip": [{"bottom": v} for v in (5.0, 11.0)],
}
for _base in ("samandira", "gps_arac"):
    for _points in SWEEPS.values():
        for _point in _points:
            ((_key, _value),) = _point.items()
            CASES[f"{_base}__{_key}_{_value:g}"] = {**CASES[_base], **_point}


def _variant(name: str, source: str, edit) -> str:
    tree = yaml.safe_load(Path(source).read_text(encoding="utf-8"))
    edit(tree)
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    path = CONFIG_DIR / f"{name}__{Path(source).name}"
    path.write_text(yaml.safe_dump(tree, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return path.as_posix()


def configs(name: str) -> dict:
    """Kipin dünyası + üretilen sensör, ortam ve saha dosyaları."""
    world = {**WORLD, **CASES[name]}

    def sensors(tree):
        for dotted, value in world["set"].items():
            _set(tree, dotted, value, name)

    def env(tree):
        side = world["current"] / math.sqrt(2.0)
        _set(tree, "current_n", [side, side, 0.0], name)
        _set(tree, "seabed.flat_depth", world["bottom"], name)

    return {
        "sensors": _variant(name, world.pop("sensors"), sensors),
        "env": _variant(name, "configs/environments/sea.yaml", env),
        "field": _variant(
            name,
            "configs/fields/teknofest_2027.yaml",
            lambda tree: tree.update(bottom_depth=world["bottom"]),
        ),
        **{k: v for k, v in world.items() if k not in ("set", "bottom", "current")},
    }


def fly(world: dict, seed: int, duration: float = 600.0):
    """Tek görev koşar; `(MissionRun, kamera kilit oranı)`.

    shortcut: patlamalı kayıp bu süreçte yama ile girilir; `VelocityAid`
    bu alanı kazanınca yama kalkmalı.
    """
    import numpy as np

    import uwsim.mission.run as run_mod
    from uwsim.core.bus import Measurement
    from uwsim.mission.autonomy import MissionProfile
    from uwsim.mission.detection import DetectionModel
    from uwsim.perception.optics import CameraSpec, LightSpec, OpticalDetectionModel, WaterSpec
    from uwsim.sensors.velocity_aid import VelocityAid

    rng_out = np.random.default_rng(10_000 + seed)
    state = {"blind": world["blind"] > 0.0, "t": 0.0, "n": 0, "lock": 0}
    sample = VelocityAid.sample

    def patchy(self, t, truth, vehicle, env, rng):
        out = sample(self, t, truth, vehicle, env, rng)
        state["blind"] = outage_step(state["blind"], t - state["t"], world["blind"], rng_out)
        state["t"] = t
        if state["blind"]:
            zero = np.zeros(3)
            out[0] = Measurement(f"{self.name}.ground", t, zero, valid=False, sigma=zero)
            out[1] = Measurement(f"{self.name}.lock", t, [0.0], sigma=[0.0])
        state["n"] += 1
        state["lock"] += int(out[0].valid)
        return out

    detection = DetectionModel()
    if world["ntu"] is not None:
        detection = OpticalDetectionModel(
            water=WaterSpec(turbidity_ntu=world["ntu"]),
            camera=CameraSpec(altitude=world["search"], tilt=math.radians(20.0)),
            light=LightSpec(separation=0.25),
        )
    # Obje kenara yarım metreden yakın durmaz: ölçüsü duyurulmadı.
    offset = np.random.default_rng(20_000 + seed).uniform(-1.5, 1.5, 2)
    VelocityAid.sample = patchy
    try:
        run = run_mod.run_mission(
            run_mod.MissionSetup(
                sensors=world["sensors"],
                env=world["env"],
                field=world["field"],
                seed=seed,
                duration=duration,
                gnss=world["gnss"],
                model_velocity=True,
                model_speed_scale=world["model_scale"],
                estimate_current=True,
                detection=detection,
                object_offset=(float(offset[0]), float(offset[1])),
                profile=MissionProfile(
                    cruise_altitude=world["cruise"],
                    search_altitude=world["search"],
                    lane_spacing=world["lanes"],
                ),
            )
        )
    finally:
        VelocityAid.sample = sample
    return run, state["lock"] / max(1, state["n"])


def _row(run, name: str, seed: int, lock: float) -> dict:
    import numpy as np

    channels, card = run.result.channels, run.card
    truth_ch = channels["truth.p_n"]
    truth, t = np.asarray(truth_ch.values), np.asarray(truth_ch.t)
    error = np.hypot(*(truth - channels["nav.p_n"].at(t))[:, :2].T)

    def miss(phase: str, target) -> float | None:
        """Çıkış anında hedefe gerçek uzaklık (m); faza girilmediyse yok."""
        start = next((r.t for r in run.guidance.fsm.history if str(r.to) == phase), None)
        if start is None:
            return None
        up = np.flatnonzero((t >= start) & (truth[:, 2] <= 0.35))
        return None if up.size == 0 else float(np.hypot(*(truth[up[0], :2] - target)))

    field = run.guidance.field_geometry
    return {
        "case": name,
        "seed": seed,
        "source": "sim",
        "gp": float(card.gp),
        "sp": float(card.sp),
        "earned": {k: bool(v) for k, v in card.earned.items()},
        "abort": card.abort_reason,
        "t_finish": card.t_finish,
        "surfacings": card.surfacings,
        "surface_seconds": round(card.surface_seconds, 1),
        "budget_exceeded": bool(card.surface_budget_exceeded),
        "lock": round(lock, 3),
        "err_median": float(np.median(error)),
        "err_p95": float(np.percentile(error, 95)),
        "miss_kare1": miss("yuzey_1", field.square("kare1").center),
        "miss_kare2": miss("yuzey_2", field.square("kare2").center),
        "miss_varis": miss("varis_yuzeyi", np.asarray(field.arrival)[:2]),
        "found_t": run.guidance.object_found_t,
        "min_altitude": float(field.bottom_depth - truth[:, 2].max()),
    }


def _worker(job: tuple[str, dict, int, float]) -> dict:
    name, world, seed, duration = job
    began = time.perf_counter()
    run, lock = fly(world, seed, duration)
    return {**_row(run, name, seed, lock), "wall": round(time.perf_counter() - began, 1)}


def load(path: Path) -> list[dict]:
    """Kayıtlı satırlar; yarım yazılmış son satır (kesinti) atlanır."""
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines() if path.exists() else []:
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return rows


def summary(rows: list[dict]) -> str:
    """Kip başına tek satır; GP yanında ortalamanın standart hatası."""
    lines = [
        f"{'kip':32s} {'n':>3s} {'GP':>5s} {'±':>4s} {'SP':>5s} {'100':>4s} {'kare1':>6s} "
        f"{'kare2':>6s} {'tespit':>6s} {'işaret':>6s} {'varış':>6s} {'p95 m':>6s} {'bütçe!':>6s}"
    ]
    for name in dict.fromkeys(r["case"] for r in rows):
        group = [r for r in rows if r["case"] == name]
        n = len(group)
        gp = [r["gp"] for r in group]
        rate = {k: f"%{100 * sum(r['earned'][k] for r in group) / n:.0f}" for k in KEYS}
        lines.append(
            f"{name:32s} {n:3d} {statistics.fmean(gp):5.1f} "
            f"{(statistics.stdev(gp) / math.sqrt(n) if n > 1 else 0.0):4.1f} "
            f"{statistics.fmean(r['sp'] for r in group):5.1f} "
            f"{sum(g == 100.0 for g in gp):4d} {rate['kare1_yuzey']:>6s} {rate['kare2_yuzey']:>6s} "
            f"{rate['tespit_gosterim']:>6s} {rate['tespit_dogru_kare']:>6s} {rate['varis']:>6s} "
            f"{statistics.median(r['err_p95'] for r in group):6.2f} "
            f"{sum(r['budget_exceeded'] for r in group):6d}"
        )
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cases", nargs="*", default=list(CASES), choices=list(CASES))
    parser.add_argument("--seeds", type=int, default=8)
    parser.add_argument("--duration", type=float, default=600.0)
    parser.add_argument("--workers", type=int, default=8, help="16 GB RAM için üst sınır 8")
    parser.add_argument("--out", type=Path, default=Path("runs/kampanya/kampanya.jsonl"))
    parser.add_argument("--ozet", type=Path, help="koşmadan, kayıtlı dosyayı özetle")
    args = parser.parse_args(argv)
    if args.ozet:
        print(summary(load(args.ozet)))
        return 0

    done = {(r["case"], r["seed"]) for r in load(args.out)}
    worlds = {name: configs(name) for name in args.cases}
    # Tohum dışta: kampanya erken durursa her kipten eşit sayıda koşu kalır.
    jobs = [
        (name, worlds[name], seed, args.duration)
        for seed in range(1, args.seeds + 1)
        for name in args.cases
        if (name, seed) not in done
    ]
    print(f"{len(jobs)} koşu ({len(done)} tanesi hazır) -> {args.out}", flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    began, failed = time.perf_counter(), 0
    with (
        ProcessPoolExecutor(max_workers=args.workers) as pool,
        args.out.open("a", encoding="utf-8") as sink,
    ):
        futures = {pool.submit(_worker, job): job for job in jobs}
        for k, future in enumerate(as_completed(futures), 1):
            name, _, seed, _ = futures[future]
            try:
                sink.write(json.dumps(future.result(), ensure_ascii=False) + "\n")
                sink.flush()
            except Exception as exc:  # noqa: BLE001 - tek koşu bütün geceyi düşürmesin
                failed += 1
                print(f"HATA {name} tohum {seed}: {exc!r}", flush=True)
            if k % 25 == 0 or k == len(jobs):
                minutes = (time.perf_counter() - began) / 60.0
                left = minutes / k * (len(jobs) - k)
                print(f"{k}/{len(jobs)}  {minutes:.0f} dk, kalan ~{left:.0f} dk", flush=True)
    print(summary(load(args.out)))
    return 1 if failed else 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
