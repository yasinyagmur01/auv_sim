"""T52: patlamalı kilit kaybı istenen oranı ve süreyi üretiyor mu; kampanya güvenilir mi."""

import numpy as np
import pytest
import yaml

from tools import kampanya
from tools.gorsel_dvl_kampanya import outage_step


@pytest.mark.parametrize("fraction", [0.3, 0.8])
def test_outage_fraction_and_length(fraction):
    rng, dt, blind = np.random.default_rng(1), 0.05, False
    trace = []
    for _ in range(1_000_000):
        blind = outage_step(blind, dt, fraction, rng)
        trace.append(blind)
    trace = np.asarray(trace)
    starts = np.count_nonzero(np.diff(trace.astype(int)) == 1)
    assert trace.mean() == pytest.approx(fraction, abs=0.05)
    assert trace.sum() * dt / starts == pytest.approx(20.0, rel=0.1)


@pytest.mark.parametrize("fraction, expected", [(0.0, False), (1.0, True)])
def test_outage_limits(fraction, expected):
    assert outage_step(not expected, 0.05, fraction, np.random.default_rng(1)) is expected


def test_every_campaign_case_builds_its_world(tmp_path, monkeypatch):
    monkeypatch.setattr(kampanya, "CONFIG_DIR", tmp_path)
    for name in kampanya.CASES:
        world = kampanya.configs(name)
        env = yaml.safe_load(open(world["env"], encoding="utf-8"))
        field = yaml.safe_load(open(world["field"], encoding="utf-8"))
        assert env["seabed"]["flat_depth"]["value"] == field["bottom_depth"]
    fast = yaml.safe_load(open(kampanya.configs("samandira__current_0.5")["env"], encoding="utf-8"))
    assert np.hypot(*fast["current_n"]["value"][:2]) == pytest.approx(0.5)


def test_a_cut_campaign_resumes_without_repeating(tmp_path):
    """Kesinti yarım satır bırakır; o koşu yeniden yapılır, bitenler korunur."""
    out = tmp_path / "k.jsonl"
    args = ["--cases", "samandira", "--seeds", "2", "--duration", "1", "--workers", "2"]
    assert kampanya.main([*args, "--out", str(out)]) == 0
    first, second = out.read_text(encoding="utf-8").splitlines()
    out.write_text(first + "\n" + second[:40] + "\n", encoding="utf-8")
    assert kampanya.main([*args, "--out", str(out)]) == 0
    rows = kampanya.load(out)
    assert sorted(r["seed"] for r in rows) == [1, 2]
    assert out.read_text(encoding="utf-8").startswith(first)
