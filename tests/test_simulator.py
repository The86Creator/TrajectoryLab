"""End-to-end simulator smoke tests."""

from pathlib import Path

import numpy as np
import pytest

from core.simulator import build_simulator


ROOT = Path(__file__).resolve().parents[1]


def test_short_simulation_runs(tmp_path: Path):
    out = tmp_path / "hop.csv"
    sim = build_simulator(
        ROOT / "configs" / "suborbital_hop.yaml",
        output=out,
    )
    # Shorten for unit test speed
    sim.config.max_time_s = 20.0
    sim.config.dt = 0.1
    sim.config.log_every = 5
    path = sim.run()
    assert path.exists()
    text = path.read_text(encoding="utf-8")
    header = text.splitlines()[0]
    assert "time_s" in header
    assert "altitude_m" in header
    assert "ground_range_m" in header
    assert len(text.splitlines()) > 5
