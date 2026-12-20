"""Opt-in --retime-segments: which segments the retiming factor stretches (default: dig only)."""

import json
import sys

import pytest

import tools.j1_retime as R
from dx300sim.j1_cycle_env import CycleEnv


def _base():
    return CycleEnv(R.retime_config()).ref


def _durations(ref):
    return {s["name"]: s["T"] for s in ref.segments}


def _main(monkeypatch, capsys, *args):
    """Run the CLI with the simulation replaced: returns (segment durations used, printed row)."""
    used = {}

    def fake(cfg, ref, **kw):
        used.update(_durations(ref))
        return {}

    monkeypatch.setattr(R, "simulate_cycle", fake)
    monkeypatch.setattr(sys, "argv", ["j1_retime", "--factors", "1.1", *args])
    R.main()
    return used, json.loads(capsys.readouterr().out.splitlines()[-1])


def test_default_retimes_dig_only_and_adds_no_key(monkeypatch, capsys):
    used, row = _main(monkeypatch, capsys)
    base = _durations(_base())
    assert used["dig"] == pytest.approx(1.1 * base["dig"])
    assert used["lift_swing"] == base["lift_swing"]
    assert "retime_segments" not in row


def test_listed_segments_are_stretched_and_recorded(monkeypatch, capsys):
    used, row = _main(monkeypatch, capsys, "--retime-segments", "dig", "lift_swing")
    base = _durations(_base())
    for name in base:
        factor = 1.1 if name in ("dig", "lift_swing") else 1.0
        assert used[name] == pytest.approx(factor * base[name]), name
    assert row["retime_segments"] == ["dig", "lift_swing"]


def test_unknown_segment_name_is_rejected():
    with pytest.raises(ValueError, match="lift_swnig"):
        R.RetimedReference(_base(), factor=1.1, segments=("lift_swnig",))


def test_segments_with_uniform_mode_are_rejected(monkeypatch, capsys):
    with pytest.raises(SystemExit):
        _main(monkeypatch, capsys, "--mode", "uniform", "--retime-segments", "lift_swing")
