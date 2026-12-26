"""Tespit olasılığı modeliyle tam görev kampanyası.

30 puanlık tespit kaleminin **gerçekte** kaç puan getirdiğini ölçer.
Eski zamanlama vekilinde tespit bir zamanlamaydı ve puan tohuma göre
değişmiyordu; olasılık modelinde değişiyor, yani tespit puanı artık bir
**dağılımdır**.

Çalıştırma::

    python -m tools.optics_campaign --seeds 50 --cases vekil optik_0.4m_20deg

Bir koşu tek çekirdekte ~2 dakika sürdüğü için süreç havuzu kullanılır.
Yama (`_patch`) **çocuk süreçte** uygulanır; ana süreçteki bir yama
havuza geçmezdi.

shortcut: `uwsim.mission.run.DetectionModel` geçici olarak
değiştiriliyor. `run_mission` modeli doğrudan kuruyor ve `MissionSetup`
bir `detection` alanı taşımıyor (o dosya Faz 2 boyunca başka bir ajanın
elindeydi). Doğru düzeltme `MissionSetup.detection` alanı; o eklenince
buradaki `_patch` ve `_worker` sadeleşir.
"""

from __future__ import annotations

import argparse
import math
import statistics
import time
from concurrent.futures import ProcessPoolExecutor

from uwsim.mission.scoring import SCORE_ITEMS


def _factory(name: str):
    """Kip adından tespit modeli üreticisi. Çocuk süreçte çağrılır."""
    from uwsim.mission.detection import DetectionModel
    from uwsim.perception.optics import (
        CameraSpec,
        LightSpec,
        OpticalDetectionModel,
        WaterSpec,
    )

    def optical(altitude: float, tilt_deg: float, ntu: float):
        return lambda: OpticalDetectionModel(
            water=WaterSpec(turbidity_ntu=ntu),
            camera=CameraSpec(altitude=altitude, tilt=math.radians(tilt_deg)),
            light=LightSpec(separation=0.25),
        )

    cases = {
        # Eski davranış: zamanlama vekili (karar 149-152). Kıyas tabanı.
        "vekil": DetectionModel,
        # Mevcut görev profilinin ima ettiği irtifa (search_depth 4 m,
        # bottom_depth 20 m -> 16 m). 1.5 m zaten iyimser bir vekil.
        "optik_1.5m_0deg": optical(1.5, 0.0, 6.0),
        # Fiziksel olarak tespitin mümkün olduğu en yüksek irtifa.
        "optik_0.5m_0deg": optical(0.5, 0.0, 6.0),
        # Önerilen yerleşim: 0.4 m irtifa, 20° eğim.
        "optik_0.4m_20deg": optical(0.4, 20.0, 6.0),
        # İyi gün (1 NTU) -- üst sınır.
        "optik_0.4m_20deg_1ntu": optical(0.4, 20.0, 1.0),
    }
    if name not in cases:
        raise ValueError(f"bilinmeyen kip: {name!r}")
    return cases[name]


CASE_NAMES = (
    "vekil",
    "optik_1.5m_0deg",
    "optik_0.5m_0deg",
    "optik_0.4m_20deg",
    "optik_0.4m_20deg_1ntu",
)


def _worker(args: tuple[str, int, float]) -> tuple[float, float, dict[str, bool]]:
    """Tek koşu. Çocuk süreçte, yamayı kendisi uygular."""
    name, seed, duration = args
    import uwsim.mission.run as run_mod
    from uwsim.mission.run import MissionSetup, run_mission

    factory = _factory(name)
    run_mod.DetectionModel = lambda *a, **k: factory()
    run = run_mission(MissionSetup(duration=duration, seed=seed))
    card = run.card
    return (
        card.gp,
        card.sp,
        {item.key: bool(card.earned.get(item.key, False)) for item in SCORE_ITEMS},
    )


def run_case(name: str, seeds: int, duration: float, workers: int) -> dict[str, object]:
    jobs = [(name, seed, duration) for seed in range(1, seeds + 1)]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        results = list(pool.map(_worker, jobs))
    gp = [r[0] for r in results]
    sp = [r[1] for r in results]
    earned = {item.key: sum(r[2][item.key] for r in results) for item in SCORE_ITEMS}
    detection_points = (
        earned["tespit_gosterim"] * 15.0 + earned["tespit_dogru_kare"] * 15.0
    ) / seeds
    return {
        "name": name,
        "seeds": seeds,
        "gp_mean": statistics.fmean(gp),
        "gp_sd": statistics.pstdev(gp) if seeds > 1 else 0.0,
        "gp_min": min(gp),
        "gp_max": max(gp),
        "sp_mean": statistics.fmean(sp),
        "detection_points": detection_points,
        "earned": earned,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=50)
    parser.add_argument("--duration", type=float, default=600.0)
    parser.add_argument("--workers", type=int, default=10)
    parser.add_argument("--cases", nargs="*", default=list(CASE_NAMES))
    args = parser.parse_args()

    print(
        f"# Tespit kampanyasi (source: sim), {args.seeds} tohum, {args.duration:.0f} s\n",
        flush=True,
    )
    for name in args.cases:
        t0 = time.perf_counter()
        out = run_case(name, args.seeds, args.duration, args.workers)
        dt = time.perf_counter() - t0
        print(f"## {name}  ({dt:.0f} s duvar saati)")
        print(
            f"  GP ort {out['gp_mean']:.1f} +/- {out['gp_sd']:.1f}"
            f"  [{out['gp_min']:.0f}, {out['gp_max']:.0f}]"
            f"   SP ort {out['sp_mean']:.2f}"
        )
        print(f"  tespit kalemi (30 puanin kaci): {out['detection_points']:.1f}")
        for key, hits in out["earned"].items():
            pct = 100.0 * hits / out["seeds"]
            print(f"    {key:22s} {hits:3d}/{out['seeds']}  ({pct:.0f}%)")
        print(flush=True)


if __name__ == "__main__":
    main()
