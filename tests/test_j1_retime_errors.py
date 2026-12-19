"""main() records a failing factor as an error row and keeps running the other factors."""

import json
import sys

import pytest

import tools.j1_retime as R


def test_failing_factor_recorded_and_other_factors_run(tmp_path, monkeypatch, capsys):
    calls = []

    def fake_simulate(cfg, ref, **kw):
        calls.append(ref.segments[0]["T"])
        if len(calls) == 1:
            raise RuntimeError("Required step size is less than spacing between numbers")
        return dict(payload_kg=1.0)

    monkeypatch.setattr(R, "simulate_cycle", fake_simulate)
    out = tmp_path / "rows.jsonl"
    monkeypatch.setattr(sys, "argv", ["j1_retime", "--factors", "1.0", "1.35", "--out", str(out)])
    with pytest.raises(SystemExit) as exit_info:
        R.main()
    assert exit_info.value.code == 1
    rows = [json.loads(line) for line in out.read_text().splitlines()]
    assert len(rows) == 2
    assert rows[0]["factor"] == 1.0
    assert rows[0]["error"].startswith("RuntimeError: Required step size")
    assert "Traceback (most recent call last)" in rows[0]["error_tb"]
    assert "fake_simulate" in rows[0]["error_tb"]
    assert rows[1]["factor"] == 1.35
    assert rows[1]["payload_kg"] == 1.0
    assert "error" not in rows[1]
