"""M4 örnek senaryosu: 8 iticili örnek araç, sabit komutlarla 30 s koşu.

SIM_SPEC Bölüm 10, M4: "Örnek senaryo: 8 iticili örnek araç, sabit komutlarla
30 s koşu ve grafik betiği (konum, hız, kuvvet dökümü)."

Senaryo iki kez koşulur:

1. **Örnek araç olduğu gibi.** Bu kurulumda araç ileri giderken pitch'te
   kararsızlaşır. Nedeni fizikseldir: C_A'dan çıkan Munk momenti
   `M = (A_w − A_u)·u·w` pitch'i artırır ve örnek dosyadaki dönme sönümü
   (`roll_pitch_yaw: [0.5, 0.6, 0.6]`, "örnek" değerler) bunu bastırmaya
   yetmez. Bu, platformun ne için var olduğunu gösteren somut bir çıktıdır:
   parametre seçimi havuza girmeden önce burada görülür.
2. **Dönme sönümü artırılmış hâl.** Aynı komutla kararlı ileri seyir.

Kullanım:
    python examples/example_scenario.py            # runs/ altına CSV + PNG
    python examples/example_scenario.py --no-plot  # yalnızca CSV
"""

from __future__ import annotations

import argparse
import copy
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from uwsim.core.simulator import Simulator  # noqa: E402
from uwsim.core.state import State  # noqa: E402
from uwsim.io.logger import write_run  # noqa: E402
from uwsim.params.loader import build_vehicle, load_env, load_vehicle_spec  # noqa: E402
from uwsim.physics.thrusters import NEUTRAL_PWM, ThrusterBank  # noqa: E402

VEHICLE = REPO_ROOT / "configs" / "vehicles" / "example_auv.yaml"
ENVIRONMENT = REPO_ROOT / "configs" / "environments" / "pool.yaml"
OUT_DIR = REPO_ROOT / "runs"

DURATION = 30.0
DT = 1e-3
LOG_INTERVAL = 0.02
START_DEPTH = 5.0
VOLTAGE = 16.0
#: 4 yatay vektörel itici ileri, 4 dikey itici nötr.
COMMAND = np.array([1700.0] * 4 + [NEUTRAL_PWM] * 4)


def _spec_with_rotational_damping(value: float):
    """Örnek araç dosyasının dönme sönümü artırılmış bir kopyasını kurar."""
    spec = load_vehicle_spec(VEHICLE)
    raw = copy.deepcopy(dict(spec.raw))
    raw["damping"]["quadratic"]["roll_pitch_yaw"]["value"] = [value, value, value]
    raw["damping"]["linear_diag"]["value"] = [4.0, 6.0, 8.0, 2.0, 2.0, 2.0]
    raw["name"] = f"{raw.get('name', 'example_auv')}_damped"
    path = OUT_DIR / "example_auv_damped.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    import yaml

    path.write_text(yaml.safe_dump(raw, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return load_vehicle_spec(path)


def run_case(spec, env, label: str):
    """Tek bir koşu: sonucu döner ve CSV + meta veri yazar."""
    vehicle = build_vehicle(spec, env)
    bank = ThrusterBank.from_vehicle(vehicle)
    sim = Simulator(vehicle, env, thrusters=bank, command=COMMAND, voltage=VOLTAGE)
    result = sim.run(
        duration=DURATION, dt=DT, state0=State.rest(depth=START_DEPTH), log_interval=LOG_INTERVAL
    )
    csv_path, meta_path = write_run(OUT_DIR / f"{label}.csv", result, vehicle, env)
    return vehicle, result, csv_path, meta_path


def pitch_degrees(result) -> np.ndarray:
    from uwsim.core.frames import euler_from_quat

    return np.degrees([euler_from_quat(q)[1] for q in result.q])


def summarise(label: str, vehicle, result) -> None:
    pitch = pitch_degrees(result)
    print(f"\n--- {label} ({vehicle.name}) ---")
    print(f"  dönme kuadratik sönümü : {vehicle.d_quad[3:6]}")
    print(f"  dönme lineer sönümü    : {vehicle.d_lin[3:6]}")
    print(f"  kat edilen yol         : {np.linalg.norm(result.p_n[-1] - result.p_n[0]):.3f} m")
    print(f"  son ileri hız u        : {result.nu[-1, 0]:+.4f} m/s")
    print(f"  son derinlik           : {result.p_n[-1, 2]:+.4f} m")
    print(f"  pitch aralığı          : {pitch.min():+.2f}° .. {pitch.max():+.2f}°")
    print(f"  son itkiler            : {np.round(result.f_thr[-1], 2)} N")


def plot(cases) -> Path | None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib yok, grafik atlandı")
        return None

    fig, axes = plt.subplots(4, len(cases), figsize=(7.0 * len(cases), 11.0), squeeze=False)
    for col, (label, _vehicle, result) in enumerate(cases):
        t = result.t

        ax = axes[0][col]
        ax.plot(t, result.p_n[:, 0], label="x (Kuzey)")
        ax.plot(t, result.p_n[:, 1], label="y (Doğu)")
        ax.plot(t, result.p_n[:, 2], label="z (derinlik)")
        ax.set_title(f"{label}\nkonum (NED)")
        ax.set_ylabel("m")

        ax = axes[1][col]
        for i, name in enumerate(("u", "v", "w")):
            ax.plot(t, result.nu[:, i], label=name)
        ax.set_title("öteleme hızı (gövde)")
        ax.set_ylabel("m/s")

        ax = axes[2][col]
        ax.plot(t, pitch_degrees(result), label="pitch θ")
        ax.plot(t, np.degrees(result.nu[:, 4]), label="q (°/s)", alpha=0.6)
        ax.set_title("pitch ve pitch hızı")
        ax.set_ylabel("°, °/s")

        ax = axes[3][col]
        for name in sorted(result.forces):
            ax.plot(t, result.forces[name][:, 4], label=name)
        ax.plot(t, result.total[:, 4], "k--", label="TOPLAM", linewidth=1.2)
        ax.set_title("kuvvet dökümü — pitch momenti M")
        ax.set_ylabel("N·m")
        ax.set_xlabel("t (s)")

    for row in axes:
        for ax in row:
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8, loc="best")

    fig.suptitle(
        "uwsim M4 örnek senaryosu — 8 iticili örnek araç, sabit ileri komut (source: sim)",
        fontsize=12,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    out = OUT_DIR / "example_scenario.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--no-plot", action="store_true", help="grafik üretme")
    args = ap.parse_args(argv)

    env = load_env(ENVIRONMENT)
    cases = []
    for label, spec in (
        ("ornek_arac", load_vehicle_spec(VEHICLE)),
        ("donme_sonumu_artirilmis", _spec_with_rotational_damping(8.0)),
    ):
        vehicle, result, csv_path, meta_path = run_case(spec, env, label)
        summarise(label, vehicle, result)
        print(f"  yazıldı                : {csv_path}")
        print(f"  yazıldı                : {meta_path}")
        cases.append((label, vehicle, result))

    if not args.no_plot:
        png = plot(cases)
        if png:
            print(f"\ngrafik: {png}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
