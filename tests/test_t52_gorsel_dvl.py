"""T52: patlamalı kilit kaybı istenen oranı ve süreyi üretiyor mu."""

import numpy as np
import pytest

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
