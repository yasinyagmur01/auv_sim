"""M1 — CLI bir CSV ve meta veri dosyası üretir (SIM_SPEC Bölüm 10, M1 kabulü).

Ayrıca çıktının determinizmi (T12'nin M1 öncüsü) ve `source: sim` etiketinin
her iki dosyada da bulunması burada doğrulanır (Şartname Madde 7.3.2.3).
"""

from __future__ import annotations

import json

import numpy as np
import pytest

from tests.conftest import write_env, write_vehicle
from uwsim.cli import main
from uwsim.core.simulator import HEAVE_ONLY, Simulator, default_sources
from uwsim.core.state import State
from uwsim.io.logger import build_metadata, read_csv, write_run
from uwsim.params.loader import load_env, load_vehicle


@pytest.fixture
def run_bits(tmp_path):
    env = load_env(write_env(tmp_path))
    vehicle = load_vehicle(write_vehicle(tmp_path), env)
    sim = Simulator(vehicle, env, dof_mask=HEAVE_ONLY)
    result = sim.run(duration=2.0, dt=1e-3, state0=State.rest(depth=10.0), log_interval=0.05)
    return vehicle, env, result


# --- dosya üretimi ------------------------------------------------------------


def test_write_run_creates_csv_and_metadata(tmp_path, run_bits):
    vehicle, env, result = run_bits
    csv_path, meta_path = write_run(tmp_path / "out" / "run.csv", result, vehicle, env, seed=3)
    assert csv_path.is_file() and meta_path.is_file()
    assert meta_path.name == "run.csv.meta.json"


def test_both_files_carry_source_sim(tmp_path, run_bits):
    """Şartname Madde 7.3.2.3 gereği çıktı simülasyon olarak etiketlenmeli."""
    vehicle, env, result = run_bits
    csv_path, meta_path = write_run(tmp_path / "run.csv", result, vehicle, env)
    assert csv_path.read_text(encoding="utf-8").splitlines()[0] == "# source: sim"
    assert json.loads(meta_path.read_text(encoding="utf-8"))["source"] == "sim"


def test_metadata_records_config_hashes_and_seed(tmp_path, run_bits):
    vehicle, env, result = run_bits
    _, meta_path = write_run(tmp_path / "run.csv", result, vehicle, env, seed=11)
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    assert meta["vehicle"]["config_hash"] == vehicle.config_hash
    assert meta["environment"]["config_hash"] == env.config_hash
    assert meta["run"]["seed"] == 11
    assert meta["run"]["integrator"] == "rk4"
    assert meta["run"]["dof_mask"] == [False, False, True, False, False, False]
    # Kaynak listesi kodla birlikte değişir; ama M3'ün beş fizik terimi
    # sessizce düşerse bu test yakalamalı, o yüzden ikisi birlikte kontrol
    # edilir: hem varsayılanla tutarlılık, hem beklenen terimlerin varlığı.
    assert meta["force_sources"] == sorted(s.name for s in default_sources())
    assert set(meta["force_sources"]) >= {
        "coriolis_added",
        "coriolis_rb",
        "current_accel",
        "damping",
        "hydrostatic",
    }


def test_csv_roundtrip_matches_result(tmp_path, run_bits):
    vehicle, env, result = run_bits
    csv_path, _ = write_run(tmp_path / "run.csv", result, vehicle, env)
    header, data = read_csv(csv_path)

    assert data.shape == (len(result.t), len(header))
    np.testing.assert_array_equal(data[:, header.index("t")], result.t)
    np.testing.assert_array_equal(data[:, header.index("z")], result.p_n[:, 2])
    np.testing.assert_array_equal(data[:, header.index("w")], result.nu[:, 2])
    np.testing.assert_array_equal(data[:, header.index("dw")], result.nu_dot[:, 2])


def test_csv_force_breakdown_columns_sum_to_total(tmp_path, run_bits):
    """Kuvvet dökümünün ana işlevi: terimler toplam kuvveti vermeli."""
    vehicle, env, result = run_bits
    csv_path, _ = write_run(tmp_path / "run.csv", result, vehicle, env)
    header, data = read_csv(csv_path)

    names = ("coriolis_added", "coriolis_rb", "damping", "hydrostatic")
    for axis in ("X", "Y", "Z", "K", "M", "N"):
        parts = sum(data[:, header.index(f"tau_{name}_{axis}")] for name in names)
        np.testing.assert_allclose(parts, data[:, header.index(f"tau_total_{axis}")], atol=1e-12)


# --- determinizm --------------------------------------------------------------


def test_two_identical_runs_produce_byte_identical_files(tmp_path):
    """Aynı konfigürasyon + aynı seed -> dosyalar bit bit aynı (T12 öncüsü)."""
    env_path, veh_path = write_env(tmp_path), write_vehicle(tmp_path)
    outs = []
    for i in (1, 2):
        env = load_env(env_path)
        vehicle = load_vehicle(veh_path, env)
        result = Simulator(vehicle, env, dof_mask=HEAVE_ONLY).run(
            duration=2.0, dt=1e-3, state0=State.rest(depth=10.0), log_interval=0.05
        )
        outs.append(write_run(tmp_path / f"run{i}.csv", result, vehicle, env, seed=5))

    assert outs[0][0].read_bytes() == outs[1][0].read_bytes()
    assert outs[0][1].read_bytes() == outs[1][1].read_bytes()


def test_metadata_has_no_wall_clock_so_runs_stay_comparable(tmp_path, run_bits):
    vehicle, env, result = run_bits
    meta = build_metadata(result, vehicle, env)
    blob = json.dumps(meta).lower()
    for word in ("timestamp", "created", "datetime", "generated_at"):
        assert word not in blob, f"meta veride duvar saati alanı var: {word}"
    assert len(meta["run_id"]) == 16


def test_run_id_changes_with_configuration(tmp_path, run_bits):
    vehicle, env, result = run_bits
    a = build_metadata(result, vehicle, env, seed=1)["run_id"]
    b = build_metadata(result, vehicle, env, seed=2)["run_id"]
    assert a != b


# --- CLI ----------------------------------------------------------------------


def test_cli_check_returns_zero(tmp_path, capsys):
    code = main(
        [
            "--vehicle",
            str(write_vehicle(tmp_path)),
            "--env",
            str(write_env(tmp_path)),
            "--check",
        ]
    )
    assert code == 0
    out = capsys.readouterr().out
    assert "source: sim" in out
    assert "net yüzerlik" in out


def test_cli_run_writes_csv_and_metadata(tmp_path, capsys):
    out_csv = tmp_path / "runs" / "heave.csv"
    code = main(
        [
            "--vehicle",
            str(write_vehicle(tmp_path)),
            "--env",
            str(write_env(tmp_path)),
            "--duration",
            "2",
            "--depth",
            "10",
            "--log-interval",
            "0.05",
            "--out",
            str(out_csv),
        ]
    )
    assert code == 0
    assert out_csv.is_file()
    meta = json.loads((tmp_path / "runs" / "heave.csv.meta.json").read_text(encoding="utf-8"))
    assert meta["source"] == "sim"
    assert meta["run"]["duration"] == pytest.approx(2.0)

    header, data = read_csv(out_csv)
    assert data[-1, header.index("z")] < 10.0, "pozitif yüzer araç yükselmeli"
    capsys.readouterr()


def test_cli_rejects_unknown_dof(tmp_path):
    with pytest.raises(SystemExit):
        main(
            [
                "--vehicle",
                str(write_vehicle(tmp_path)),
                "--env",
                str(write_env(tmp_path)),
                "--dof",
                "yaw",
            ]
        )
