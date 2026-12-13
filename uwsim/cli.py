"""Komut satırı arayüzü.

`--check` konfigürasyonu yükler, doğrular ve türetilmiş parametreleri raporlar.
Aksi hâlde simülasyon koşulur ve `--out` ile verilen CSV + `.meta.json`
dosyaları yazılır.

    python -m uwsim.cli --vehicle configs/vehicles/example_auv.yaml \
                        --env configs/environments/pool.yaml --check

    python -m uwsim.cli --vehicle configs/vehicles/example_auv.yaml \
                        --env configs/environments/pool.yaml \
                        --duration 30 --depth 10 --out runs/heave.csv

M1 kapsamı: 1-DOF dikey model (`--dof heave`). Tam 6-DOF M2'de varsayılan olacak.
"""

from __future__ import annotations

import argparse
import logging
import sys

import numpy as np

from uwsim import SOURCE_TAG, __version__
from uwsim.core.simulator import ALL_DOF, HEAVE_ONLY, SURGE_ONLY, Simulator
from uwsim.core.state import State
from uwsim.environment.environment import build_env
from uwsim.environment.waves import wave_from_env
from uwsim.io.logger import write_run
from uwsim.params.loader import build_vehicle, load_env_spec, load_vehicle_spec
from uwsim.params.sampling import make_rng, sample_spec
from uwsim.physics.thrusters import NEUTRAL_PWM, ThrusterBank

DOF_MASKS = {"heave": HEAVE_ONLY, "surge": SURGE_ONLY, "all": ALL_DOF}


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="uwsim", description="Su altı aracı simülasyon platformu")
    p.add_argument("--vehicle", required=True, help="araç YAML yolu")
    p.add_argument("--env", required=True, help="ortam YAML yolu")
    p.add_argument("--duration", type=float, default=10.0, help="koşu süresi (s)")
    p.add_argument("--dt", type=float, default=1e-3, help="integrasyon adımı (s)")
    p.add_argument("--log-interval", type=float, default=0.02, help="kayıt aralığı (s)")
    p.add_argument("--depth", type=float, default=0.0, help="başlangıç derinliği (m, NED +z)")
    p.add_argument(
        "--dof",
        choices=sorted(DOF_MASKS),
        default="heave",
        help="integre edilecek serbestlikler (M1: heave)",
    )
    p.add_argument("--out", help="çıktı CSV yolu; yanına .meta.json yazılır")
    p.add_argument(
        "--pwm",
        help=(
            "itici PWM komutu: tek değer (hepsine) ya da virgülle ayrılmış "
            f"itici sayısı kadar değer. Varsayılan nötr ({NEUTRAL_PWM:g})."
        ),
    )
    p.add_argument("--voltage", type=float, help="batarya gerilimi (V); yoksa eğrinin en üstü")
    p.add_argument("--no-thrusters", action="store_true", help="itici modelini devre dışı bırak")
    p.add_argument("--seed", type=int, default=None, help="Monte Carlo seed'i; yoksa nominal")
    p.add_argument("--check", action="store_true", help="yalnızca yükle, doğrula ve raporla")
    p.add_argument("--verbose", "-v", action="store_true", help="INFO seviyesinde log")
    p.add_argument("--version", action="version", version=f"uwsim {__version__}")
    return p


def _report(vehicle, env, seed) -> None:
    np.set_printoptions(precision=4, suppress=True)
    w = vehicle.weight(env.g)
    b = vehicle.buoyancy(env.rho, env.g)
    print(f"# uwsim {__version__}  (source: {SOURCE_TAG})")
    print(f"seed            : {seed if seed is not None else 'nominal (örneklenmedi)'}")
    print(f"ortam           : {env.name}  hash={env.config_hash[:12]}")
    print(f"  rho           : {env.rho:.3f} kg/m^3")
    print(f"  g             : {env.g:.4f} m/s^2")
    print(f"  akıntı (NED)  : {env.current_n}")
    print(f"  zemin derinl. : {env.flat_depth if env.flat_depth is not None else 'tanımsız'}")
    wave_field = wave_from_env(env)
    if wave_field is not None:
        d = wave_field.describe()
        print(
            f"  dalga         : {d.get('kind', '?')}  Hs={d['hs']:.3f} m  "
            f"T={d['period_range'][0]:.2f}-{d['period_range'][1]:.2f} s  "
            f"yön={d['direction_deg']} deg  n={d['n_components']}"
        )
    print(f"araç            : {vehicle.name}  hash={vehicle.config_hash[:12]}")
    print(f"  kütle         : {vehicle.mass:.4f} kg")
    print(f"  hacim         : {vehicle.volume:.6f} m^3")
    print(f"  r_g           : {vehicle.r_g}")
    print(f"  r_b           : {vehicle.r_b}")
    print(f"  W             : {w:.4f} N")
    print(f"  B (tam batık) : {b:.4f} N")
    print(f"  net yüzerlik  : {b - w:+.4f} N  ({'pozitif' if b > w else 'negatif'})")
    print(f"  d_lin         : {vehicle.d_lin}")
    print(f"  d_quad        : {vehicle.d_quad}   (rho_ref={vehicle.rho_ref:.1f})")
    print(f"  ek kütle köş. : {vehicle.added_mass_diag}")
    print(f"  M köşegeni    : {np.diag(vehicle.m_total)}")
    print(f"  M özdeğerleri : {np.linalg.eigvalsh(vehicle.m_total)}")
    print(f"  itici sayısı  : {vehicle.n_thrusters}")
    print(f"  B_thr (6x{vehicle.n_thrusters}):")
    for row, label in zip(vehicle.b_thr, ["X", "Y", "Z", "K", "M", "N"], strict=True):
        print(f"    {label}: {row}")


def _parse_pwm(text: str | None, n: int):
    """`--pwm` argümanını itici sayısına uygun diziye çevirir."""
    if n == 0 or text is None:
        return None
    values = [float(v) for v in str(text).replace(";", ",").split(",") if v.strip()]
    if len(values) == 1:
        return np.full(n, values[0])
    if len(values) != n:
        raise SystemExit(f"--pwm {len(values)} değer aldı, {n} itici var")
    return np.asarray(values, dtype=float)


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    for stream in (sys.stdout, sys.stderr):  # Windows'ta Türkçe karakterler için
        if hasattr(stream, "reconfigure"):
            try:
                stream.reconfigure(encoding="utf-8")
            except (OSError, ValueError):  # pragma: no cover
                pass
    logging.basicConfig(
        level=logging.INFO if args.verbose else logging.WARNING,
        format="%(levelname)s %(name)s: %(message)s",
    )

    env_spec = load_env_spec(args.env)
    veh_spec = load_vehicle_spec(args.vehicle)

    if args.seed is None:
        env = build_env(env_spec)
        vehicle = build_vehicle(veh_spec, env)
    else:
        rng = make_rng(args.seed)
        env = build_env(env_spec, sample_spec(env_spec, rng))
        vehicle = build_vehicle(veh_spec, env, sample_spec(veh_spec, rng))

    _report(vehicle, env, args.seed)
    if args.check:
        return 0

    if args.dof != "all":
        print(f"\nserbestlik kipi : {args.dof} (yalnızca bu serbestlikler integre edilir)")

    bank = None
    if not args.no_thrusters and vehicle.n_thrusters and vehicle.thruster_model is not None:
        bank = ThrusterBank.from_vehicle(vehicle)
    command = _parse_pwm(args.pwm, 0 if bank is None else bank.n)

    sim = Simulator(
        vehicle,
        env,
        dof_mask=DOF_MASKS[args.dof],
        thrusters=bank,
        command=command,
        voltage=args.voltage,
    )
    if bank is not None:
        print(f"itici kümesi    : {bank.n} itici, T = {bank.time_constant[0]:g} s")
        print(f"  komut (PWM)   : {command}")
        print(f"  gerilim       : {sim.voltage_at(0.0):g} V")
        print(f"  hedef itki    : {np.round(sim.commanded_thrust(0.0, State.rest()), 3)} N")

    result = sim.run(
        duration=args.duration,
        dt=args.dt,
        state0=State.rest(depth=args.depth),
        log_interval=args.log_interval,
    )

    nu = result.nu[-1]
    p_n = result.p_n[-1]
    print(f"koşu            : {args.duration:g} s @ dt={args.dt:g} s, {len(result.t)} kayıt")
    print(f"  son konum     : {p_n}  (derinlik {p_n[2]:+.4f} m)")
    print(f"  son hız       : {nu}")
    if result.f_thr.shape[1]:
        print(f"  son itkiler   : {np.round(result.f_thr[-1], 3)} N")
    print("  son kuvvetler :")
    for name in sorted(result.forces):
        print(f"    {name:<12}: {result.forces[name][-1]}")
    print(f"    {'TOPLAM':<12}: {result.total[-1]}")

    if args.out:
        csv_path, meta_path = write_run(args.out, result, vehicle, env, seed=args.seed)
        print(f"\nyazıldı: {csv_path}")
        print(f"yazıldı: {meta_path}")
    else:
        print("\nNOT: --out verilmedi, dosya yazılmadı.", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
