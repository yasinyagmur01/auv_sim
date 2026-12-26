"""Faz 1 kampanyası: DVL'siz mimari 4 m varış yarıçapını tutturuyor mu.

**Cevaplanan tek soru budur.** `docs/ARASTIRMA_FAZ1.md` §8.8 bir olasılık
sütunu veriyor ("~0,9 @ 50 m") ve o sütunun kendisi "mühendislik
yargısıdır, ölçülmüş değer değil" diye işaretli. Bu betik onu ölçüyor.

Çalıştırma::

    python -m tools.faz1_kampanya --seeds 50 --cases taban samandira
    python -m tools.faz1_kampanya --sweep azimut --seeds 20

Bir koşu tek çekirdekte ~2 dakika sürdüğü için süreç havuzu kullanılır.

**Duyarlılık taramaları sensör dosyasındaki alanları değiştiriyor**, araç
parametrelerini değil, o yüzden `MissionSetup.overrides` (yalnız araç)
yetmiyor. Betik taban YAML'ı okuyup değişiklikleri uygulanmış **türev
dosyalar** üretiyor; çocuk süreç yalnız bir yol alıyor. Dosyalar
deterministik üretildiği için betiği yeniden koşmak aynı dosyaları
üretir: ölçüm yeniden yapılabilir kalır.

shortcut: türev YAML'lar geçici dizine yazılıyor (`--config-dir` ile
değiştirilebilir). `MissionSetup`e bir `sensor_overrides` alanı eklenirse
bu dosya üretimi tamamen kalkar; o alan eklenene kadar en az müdahale
budur.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import statistics
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import yaml

#: Şartnamenin varış yarıçapı (Madde 7.2.1). `uwsim.mission.scoring`
#: ile aynı sayı olmak zorunda; oradan okunuyor ki ayrışmasın.
from uwsim.mission.scoring import ARRIVAL_RADIUS

BASE_SENSORS = "configs/sensors/auv_2027_samandira.yaml"
BASE_ENV = "configs/environments/sea.yaml"


# --------------------------------------------------------------------- #
# türev konfigürasyon üretimi
# --------------------------------------------------------------------- #
def _set(tree: dict, dotted: str, value: float, source: str) -> None:
    """`sensors.buoy.azimuth_sigma` gibi bir yola değer yazar.

    Hedef bir parametre bloğu olmak zorunda (`value`/`unit`/`source`):
    yoksa yazmak yerine **hata** verilir, çünkü sessizce yeni bir alan
    uydurmak yükleyicinin denetiminden kaçardı.
    """
    node = tree
    parts = dotted.split(".")
    for part in parts[:-1]:
        if part not in node:
            raise KeyError(f"{dotted}: {part} yok")
        node = node[part]
    leaf = parts[-1]
    if leaf not in node or not isinstance(node[leaf], dict) or "value" not in node[leaf]:
        raise KeyError(f"{dotted}: parametre bloğu değil")
    node[leaf]["value"] = value
    node[leaf]["source"] = f"{source} (tools.faz1_kampanya taramasi)"


def make_config(directory: Path, name: str, changes: dict[str, float], base=BASE_SENSORS) -> str:
    """Taban sensör dosyasından türev üretir ve yolunu döner."""
    raw = yaml.safe_load(Path(base).read_text(encoding="utf-8"))
    tree = copy.deepcopy(raw)
    tree["name"] = f"{raw['name']}__{name}"
    for dotted, value in changes.items():
        _set(tree, dotted, value, f"tarama {name}: {dotted} = {value}")
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{Path(base).stem}__{name}.yaml"
    path.write_text(yaml.safe_dump(tree, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return str(path)


# --------------------------------------------------------------------- #
# koşu kipleri
# --------------------------------------------------------------------- #
#: Kip adı -> (`MissionSetup` alanları, sensör dosyası değişiklikleri).
#: Her kip bir **mimari sorusuna** karşılık gelir, parametre süslemesine
#: değil.
CASES: dict[str, tuple[dict, dict]] = {
    # Aday A (§8.8): şamandıra yok, model tabanlı ölü hesap yok.
    # Ölçülen başlangıç noktası: DVL'siz tam koşu.
    "taban": ({"buoy": False, "model_velocity": False, "estimate_current": False}, {}),
    # Aday A + model: itkiden hız, akıntı durumu yok.
    "model": ({"buoy": False, "model_velocity": True, "estimate_current": False}, {}),
    # Aday A + model + akıntı durumu (akıntı hâlâ gözlenemez: yere göre
    # kaynak yok). Araştırmanın gözlenebilirlik iddiasının görev ölçeğinde
    # sınanması.
    "model_akinti": ({"buoy": False, "model_velocity": True, "estimate_current": True}, {}),
    # Aday D/E: şamandıra + model + akıntı + optik akış. Önerilen yol.
    "samandira": ({"buoy": True, "model_velocity": True, "estimate_current": True}, {}),
    # Şamandıra var ama optik akış yok (görüş sıfır): akışın payı.
    "samandira_akissiz": (
        {"buoy": True, "model_velocity": True, "estimate_current": True},
        {"sensors.akis.dropout": 1.0},
    ),
    # Şamandıra + akış, ama kablo açısı ÖLÇÜLMÜYOR (Aday B): azimut
    # aracın kendi rotası varsayımına kalıyor -> 30° azimut hatası.
    "samandira_acisiz": (
        {"buoy": True, "model_velocity": True, "estimate_current": True},
        {"sensors.buoy.azimuth_sigma": math.radians(30.0), "sensors.buoy.offset_fraction": 0.05},
    ),
    # Kerteriz kalibre EDİLMEMİŞ (MAGYC öncesi, 6,21°): eşdeğer enine
    # hard-iron 2785 nT (uwsim.verify.report.heading_bias_sweep).
    "samandira_kerteriz_ham": (
        {"buoy": True, "model_velocity": True, "estimate_current": True},
        {"sensors.mag.hard_iron": [1970.0, 1970.0, 1300.0]},
    ),
}


def _worker(job: tuple[str, str, str, int, float, str]) -> dict:
    """Tek koşu; çocuk süreçte. Yalnız yol ve sayı alır (karar 163)."""
    name, sensors, env, seed, duration, setup_json = job
    import numpy as np

    from uwsim.mission.run import MissionSetup, run_mission
    from uwsim.mission.scoring import SCORE_ITEMS

    fields = json.loads(setup_json)
    run = run_mission(
        MissionSetup(sensors=sensors, env=env, seed=seed, duration=duration, **fields)
    )
    card, result = run.card, run.result

    # `result.channels` `Channel` nesneleri tutar: her birinin kendi zaman
    # dizisi var. İkisini aynı uzunlukta saymak yanlış olurdu -- `at()`
    # ile sıfır mertebeden tutma kullanılıyor (interpolasyon yok: ayrık
    # bir sinyali interpole etmek ölçülmemiş ara değer uydurmaktır).
    truth_ch = result.channels["truth.p_n"]
    nav_ch = result.channels["nav.p_n"]
    t = truth_ch.t
    truth = np.asarray(truth_ch.values, dtype=float)
    nav = np.asarray(nav_ch.at(t), dtype=float)
    horizontal = np.hypot(*(truth[:, 0:2] - nav[:, 0:2]).T)
    current_ch = result.channels.get("nav.current")
    current = (
        np.zeros((t.size, 2)) if current_ch is None else np.asarray(current_ch.at(t), dtype=float)
    )

    # Varışa gerçek uzaklık: puanlayıcının baktığı büyüklük. **Kalkış
    # noktası varış noktasıdır** (saha dosyasında ikisi de (0,0)), yani
    # bütün koşunun en küçüğüne bakmak her koşuyu sıfır gösterirdi --
    # ilk ölçümde tam bu oldu. Doğru büyüklük, araç 4 m'lik yarıçaptan
    # **çıktıktan sonra** ona en çok yaklaştığı mesafedir; puanlayıcı da
    # tam bunu arıyor (`scoring.py`: `left = flatnonzero(~inside)`).
    arrival = np.asarray(run.guidance.field_geometry.arrival, dtype=float)
    distance = np.hypot(truth[:, 0] - arrival[0], truth[:, 1] - arrival[1])
    left = np.flatnonzero(distance > ARRIVAL_RADIUS)
    after = distance[left[0] :] if left.size else distance[-1:]

    return {
        "name": name,
        "seed": seed,
        "gp": float(card.gp),
        "sp": float(card.sp),
        "aborted": bool(card.aborted),
        "abort_reason": card.abort_reason,
        "phase": str(run.phase),
        "earned": {item.key: bool(card.earned.get(item.key, False)) for item in SCORE_ITEMS},
        # Kestirim hatası: filtrenin konumu ile gerçeğin farkı.
        "nav_error_final": float(horizontal[-1]),
        "nav_error_p95": float(np.percentile(horizontal, 95)),
        "nav_error_max": float(horizontal.max()),
        # Yarıçaptan çıktıktan sonra varışa en çok yaklaşılan mesafe:
        # araç 4 m'lik yarıçaba **geri** girebildi mi.
        "arrival_min": float(after.min()),
        "arrival_final": float(distance[-1]),
        "inside_arrival": bool(after.min() <= ARRIVAL_RADIUS),
        "left_arrival": bool(left.size > 0),
        "current_final": [float(current[-1, 0]), float(current[-1, 1])],
        "surfacings": int(card.surfacings),
        "surface_seconds": float(card.surface_seconds),
        "t_finish": None if card.t_finish is None else float(card.t_finish),
    }


def _summary(name: str, rows: list[dict]) -> dict:
    n = len(rows)
    gp = [r["gp"] for r in rows]
    sp = [r["sp"] for r in rows]
    err = [r["nav_error_final"] for r in rows]
    arr = [r["arrival_min"] for r in rows]
    inside = [r["inside_arrival"] for r in rows]
    return {
        "name": name,
        "seeds": n,
        "gp_mean": statistics.fmean(gp),
        "gp_sd": statistics.pstdev(gp) if n > 1 else 0.0,
        "gp_min": min(gp),
        "gp_max": max(gp),
        "sp_mean": statistics.fmean(sp),
        "sp_max": max(sp),
        "nav_error_median": statistics.median(err),
        "nav_error_p90": sorted(err)[min(n - 1, int(0.9 * n))],
        "arrival_median": statistics.median(arr),
        "arrival_best": min(arr),
        "inside_rate": sum(inside) / n,
        "abort_rate": sum(r["aborted"] for r in rows) / n,
        "rows": rows,
    }


def run_case(
    name: str, seeds: int, duration: float, workers: int, directory: Path, env: str = BASE_ENV
) -> dict:
    fields, changes = CASES[name]
    sensors = make_config(directory, name, changes) if changes else BASE_SENSORS
    jobs = [
        (name, sensors, env, seed, duration, json.dumps(fields)) for seed in range(1, seeds + 1)
    ]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = list(pool.map(_worker, jobs))
    return _summary(name, rows)


# --------------------------------------------------------------------- #
# duyarlılık taramaları
# --------------------------------------------------------------------- #
#: Tarama adı -> (sensör/ortam alanı, değerler, etiket biçimi).
#: Araştırmanın istediği beş eksen: azimut hatası, kablo boyu, başlık
#: hatası, akıntı, görüş mesafesi.
SWEEPS: dict[str, dict] = {
    "azimut": {
        "field": "sensors.buoy.azimuth_sigma",
        "values": [math.radians(d) for d in (0.0, 2.0, 5.0, 10.0, 20.0, 30.0, 45.0)],
        "labels": ["0°", "2°", "5°", "10°", "20°", "30°", "45°"],
    },
    "kablo": {
        "field": "sensors.buoy.segment_length",
        "values": [8.0, 12.0, 20.0, 50.0, 100.0],
        "labels": ["8 m", "12 m", "20 m", "50 m", "100 m"],
    },
    "kerteriz": {
        # Eşdeğer enine hard-iron: 0,57° / 2,66° / 6,21° (ve iki ara nokta).
        "field": "sensors.mag.hard_iron",
        "values": [
            [180.0, 180.0, 120.0],
            [420.0, 420.0, 280.0],
            [840.0, 840.0, 560.0],
            [1970.0, 1970.0, 1300.0],
        ],
        "labels": ["0,57°", "1,3°", "2,7°", "6,2°"],
    },
    "gorus": {
        "field": "sensors.akis.max_altitude",
        "values": [0.5, 1.0, 2.0, 4.0],
        "labels": ["0,5 m", "1,0 m", "2,0 m", "4,0 m"],
    },
}

#: Akıntı taraması ortam dosyasındadır, sensör dosyasında değil.
CURRENT_SWEEP = [0.0, 0.1, 0.2, 0.3, 0.5]


def _env_with_current(directory: Path, speed: float) -> str:
    raw = yaml.safe_load(Path(BASE_ENV).read_text(encoding="utf-8"))
    raw["name"] = f"{raw['name']}__akinti_{speed:g}"
    raw["current_n"]["value"] = [float(speed), 0.0, 0.0]
    raw["current_n"]["source"] = f"tools.faz1_kampanya akinti taramasi: {speed:g} m/s"
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"sea__akinti_{speed:g}.yaml"
    path.write_text(yaml.safe_dump(raw, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return str(path)


def run_sweep(sweep: str, seeds: int, duration: float, workers: int, directory: Path) -> list[dict]:
    fields, _ = CASES["samandira"]
    out = []
    if sweep == "akinti":
        points = [
            (f"{v:g} m/s", BASE_SENSORS, _env_with_current(directory, v)) for v in CURRENT_SWEEP
        ]
    else:
        spec = SWEEPS[sweep]
        points = [
            (
                label,
                make_config(directory, f"{sweep}_{k}", {spec["field"]: value}),
                BASE_ENV,
            )
            for k, (label, value) in enumerate(zip(spec["labels"], spec["values"], strict=True))
        ]

    for label, sensors, env in points:
        jobs = [
            (label, sensors, env, seed, duration, json.dumps(fields))
            for seed in range(1, seeds + 1)
        ]
        with ProcessPoolExecutor(max_workers=workers) as pool:
            rows = list(pool.map(_worker, jobs))
        out.append(_summary(label, rows))
        last = out[-1]
        print(
            f"  {label:>8}  GP {last['gp_mean']:5.1f}+/-{last['gp_sd']:4.1f}"
            f"  SP {last['sp_mean']:5.2f}"
            f"  varis<=4m {last['inside_rate'] * 100:3.0f}%"
            f"  kestirim hatasi med {last['nav_error_median']:6.2f} m",
            flush=True,
        )
    return out


# --------------------------------------------------------------------- #
# şamandıra hata bütçesi (görev koşusu gerektirmez, saniyeler sürer)
# --------------------------------------------------------------------- #
def _budget_point(segment, depth, azimuth_deg, angle_deg, fraction, speed, n=1500, seed=5):
    """Tek geometri için şamandıra ölçümünün yatay hata istatistiği."""
    import numpy as np

    from uwsim.params.loader import load_env
    from uwsim.sensors.buoy import BuoyPosition

    class _Truth:
        def __init__(self, d, v):
            self.p_n = np.array([0.0, 0.0, float(d)])
            self.v_b = np.array([float(v), 0.0, 0.0])
            self.rotation = np.eye(3)
            self.omega_b = np.zeros(3)

    env = load_env(BASE_ENV)
    sensor = BuoyPosition(
        segment_length=segment,
        angle_sigma=math.radians(angle_deg),
        offset_fraction=fraction,
        azimuth_sigma=math.radians(azimuth_deg),
        # Taramada kararlı hâl σ'sı aranıyor, tek bir gerçekleşme değil:
        # τ kısa tutulup örnekler bağımsızlaştırılıyor.
        azimuth_tau=1.0,
        gps_sigma_white=0.02,
        gps_sigma_corr=0.02,
        rate_hz=1.0,
    )
    truth = _Truth(depth, speed)
    rng = np.random.default_rng(seed)
    offset = sensor.true_offset(truth, env)
    errors = np.asarray(
        [
            float(np.linalg.norm(m.value - truth.p_n[0:2]))
            for k in range(n)
            for m in sensor.sample(float(k) * 5.0, truth, None, env, rng)
            if m.name == "buoy" and m.valid
        ]
    )
    return {
        "segment": segment,
        "depth": depth,
        "speed": speed,
        "azimuth_deg": azimuth_deg,
        "angle_deg": angle_deg,
        "offset": float(offset),
        "alpha_deg": math.degrees(math.atan2(offset, depth)),
        "rms": float(np.sqrt(np.mean(errors**2))),
        "p95": float(np.percentile(errors, 95)),
    }


def run_budget(depth: float = 5.0, speed: float = 0.6) -> list[dict]:
    """Şamandıra hata bütçesi tabloları. Görev koşmaz; saniyeler sürer."""
    rows = []
    print(f"## hata butcesi -- bolum boyu x azimut (derinlik {depth:g} m, {speed:g} m/s)")
    print(f"{'bolum':>7} {'ofset':>7} {'alfa':>6} {'azimut':>7} {'rms':>7} {'p95':>7}  4 m?")
    for segment in (8.0, 12.0, 20.0, 50.0, 100.0):
        for azimuth in (0.0, 5.0, 10.0, 30.0):
            row = _budget_point(segment, depth, azimuth, 1.0, 0.02, speed)
            rows.append(row)
            print(
                f"{segment:7.0f} {row['offset']:7.2f} {row['alpha_deg']:6.1f}"
                f" {azimuth:7.0f} {row['rms']:7.2f} {row['p95']:7.2f}"
                f"  {'EVET' if row['p95'] <= ARRIVAL_RADIUS else 'hayir'}"
            )

    print("\n## derinliğin etkisi (bölüm 12 m, azimut 10°) -- alfa düştükçe hata düşer")
    print(f"{'derinlik':>9} {'ofset':>7} {'alfa':>6} {'rms':>7}")
    for d in (2.0, 3.0, 5.0, 8.0, 10.0, 11.0):
        row = _budget_point(12.0, d, 10.0, 1.0, 0.02, speed)
        rows.append(row)
        print(f"{d:9.1f} {row['offset']:7.2f} {row['alpha_deg']:6.1f} {row['rms']:7.2f}")

    print(f"\n## aci sensorunun payi (bolum 12 m, derinlik {depth:g} m, azimut 0 derece)")
    print(f"{'aci sd (d)':>10} {'sec2a':>7} {'rms':>7}")
    for angle in (0.0, 0.5, 1.0, 2.0, 5.0):
        row = _budget_point(12.0, depth, 0.0, angle, 0.02, speed)
        rows.append(row)
        sec2 = 1.0 / math.cos(math.radians(row["alpha_deg"])) ** 2
        print(f"{angle:10.1f} {sec2:7.1f} {row['rms']:7.2f}")
    return rows


def _print_case(out: dict, wall: float) -> None:
    print(f"## {out['name']}  ({wall:.0f} s duvar saati, {out['seeds']} tohum)")
    print(
        f"  GP ort {out['gp_mean']:.1f} +/- {out['gp_sd']:.1f}"
        f"  [{out['gp_min']:.0f}, {out['gp_max']:.0f}]"
        f"   SP ort {out['sp_mean']:.2f} (maks {out['sp_max']:.2f})"
    )
    print(
        f"  varis yaricapi ({ARRIVAL_RADIUS:.0f} m) tutturma orani: "
        f"{out['inside_rate'] * 100:.0f}%   iptal {out['abort_rate'] * 100:.0f}%"
    )
    print(
        f"  varisa en yakin: medyan {out['arrival_median']:.2f} m, "
        f"en iyi {out['arrival_best']:.2f} m"
    )
    print(
        f"  kestirim hatasi (gercek-nav, yatay): medyan {out['nav_error_median']:.2f} m, "
        f"p90 {out['nav_error_p90']:.2f} m"
    )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=50)
    parser.add_argument("--duration", type=float, default=600.0)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument("--cases", nargs="*", default=[])
    parser.add_argument("--sweep", nargs="*", default=[])
    parser.add_argument("--env", default=BASE_ENV)
    parser.add_argument("--config-dir", default=None)
    parser.add_argument(
        "--butce", action="store_true", help="Samandira hata butcesi (gorev kosmaz)"
    )
    parser.add_argument("--json", default=None, help="Ham satirlari bu dosyaya yaz")
    args = parser.parse_args(argv)

    directory = Path(args.config_dir or Path(tempfile.gettempdir()) / "faz1_kampanya")
    cases = args.cases or (["taban", "samandira"] if not (args.sweep or args.butce) else [])
    results: dict[str, object] = {}

    print(
        f"# Faz 1 kampanyasi (source: sim), {args.seeds} tohum, "
        f"{args.duration:.0f} s, turev konfigurasyonlar: {directory}\n",
        flush=True,
    )
    for name in cases:
        t0 = time.perf_counter()
        out = run_case(name, args.seeds, args.duration, args.workers, directory, args.env)
        _print_case(out, time.perf_counter() - t0)
        print(flush=True)
        results[name] = out

    if args.butce:
        results["butce"] = run_budget()
        print(flush=True)

    for sweep in args.sweep:
        print(f"## duyarlilik: {sweep}", flush=True)
        t0 = time.perf_counter()
        rows = run_sweep(sweep, args.seeds, args.duration, args.workers, directory)
        print(f"  ({time.perf_counter() - t0:.0f} s duvar saati)\n", flush=True)
        results[f"sweep_{sweep}"] = rows

    if args.json:
        Path(args.json).write_text(json.dumps(results, indent=1, default=str), encoding="utf-8")
        print(f"ham sonuclar: {args.json}")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
