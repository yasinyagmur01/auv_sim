"""Görev koşar ve görsel ikizi tek HTML dosyası olarak yazar.

    python -m tools.gorsel_ikiz --kip samandira gps_arac --seed 1 2 --ac

Çıkan dosya internetsiz, çift tıklamayla açılır; ekip üyesine olduğu gibi
gönderilebilir. Bir koşu ~2 dakika sürer; koşular paraleldir.
Kiplerin listesi `tools/kampanya.py` içindeki `CASES`tir.
Ekran kodu değişirse: `cd viewer; npm install; npm run build`.
"""

from __future__ import annotations

import argparse
import webbrowser
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path


def _worker(job: tuple[str, dict, int]) -> dict:
    name, world, seed = job
    from tools.kampanya import fly
    from uwsim.io.replay import replay_from_run

    return replay_from_run(fly(world, seed)[0], f"{name}, tohum {seed}")


def main(argv=None) -> int:
    from tools.kampanya import CASES, configs

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kip", nargs="+", default=["samandira"], choices=list(CASES))
    parser.add_argument("--seed", type=int, nargs="+", default=[1])
    parser.add_argument("--out", default="runs/ikiz/ikiz.html")
    parser.add_argument("--ac", action="store_true", help="bitince tarayıcıda aç")
    args = parser.parse_args(argv)

    from uwsim.io.replay import write_viewer

    jobs = [(name, configs(name), seed) for name in args.kip for seed in args.seed]
    with ProcessPoolExecutor(max_workers=min(8, len(jobs))) as pool:
        path = write_viewer(list(pool.map(_worker, jobs)), args.out)
    print(f"{path} ({path.stat().st_size / 1e6:.1f} MB)")
    if args.ac:
        webbrowser.open(Path(path).resolve().as_uri())
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
