"""tools/j1_freeze_summary: measured payload, short-of-target is not an error, error rows are shown."""

import csv
import json
import subprocess
from pathlib import Path

import pytest

from tools import j1_freeze_summary as S


def rec(payload, reached, predicted, gross=400.0, **extra):
    base = dict(
        factor=1.12, payload_kg=payload, target_payload_kg=620.0, target_reached=reached,
        predicted_reached=predicted, strict_error=None, cycle_s=14.0, gross_kJ=gross, negative_kJ=60.0,
        residual_J=-12.0, post_stop_soil_kJ=-14.2,
        share=dict(max_overshoot_pct=0.0, per_segment={"dig": dict(min_scale=1.0), "lift_swing": dict(min_scale=1.0)}),
        segments={"dig": dict(peak_lpm=480.0), "lift_swing": dict(peak_lpm=470.0)},
        actuator_work_kJ=dict(boom=200.0, arm=100.0, bucket=60.0, swing=40.0),
    )
    return base | extra


def write(folder, name, record=None, log="started"):
    (folder / f"{name}.log").write_text(log + "\n")
    if record is not None:
        (folder / f"{name}.jsonl").write_text(json.dumps(record) + "\n")


def test_short_of_target_is_an_ok_row_with_measured_kj_per_t(tmp_path):
    write(tmp_path, "sand_f1.12", rec(618.17, False, True))
    (soil, factor, r, tail), = [c for c in S.load(tmp_path) if c[:2] == ("sand", 1.12)]
    row = S.row(soil, factor, r, tail)
    assert row["status"] == "ok" and row["error"] is None
    assert row["target_reached"] is False and row["predicted_reached"] is True
    assert row["short_kg"] == pytest.approx(1.83)
    assert row["kJ_per_t"] == pytest.approx(400.0 / 0.61817)  # measured payload, not the 620 kg target
    assert row["net_kJ"] == pytest.approx(340.0)


def test_error_strict_and_missing_rows_are_shown(tmp_path):
    write(tmp_path, "clay_f1.0", rec(623.0, True, False, factor=1.0))
    write(tmp_path, "gravel_f1.0", dict(error="RuntimeError: boom", error_tb="..."))
    write(tmp_path, "gravel_f1.12", rec(620.8, True, False, strict_error="k=3: infeasible"))
    write(tmp_path, "sand_f1.35", None, log="TIMEOUT after 3600 s")
    text, rows = S.report(S.load(tmp_path))
    status = {(r["soil"], r["factor"]): r["status"] for r in rows}
    assert len(status) == 9
    assert status["clay", 1.0] == "ok"
    assert status["gravel", 1.0] == "error"
    assert status["gravel", 1.12] == "strict_fail"
    assert status["sand", 1.35] == "missing"
    assert status["sand", 1.12] == "missing"
    assert "RuntimeError: boom" in text and "TIMEOUT after 3600 s" in text and "infeasible" in text


def test_report_has_segment_peaks_and_actuator_shares(tmp_path):
    write(tmp_path, "clay_f1.12", rec(623.2, True, False))
    text, _ = S.report(S.load(tmp_path))
    assert "480.0" in text and "470.0" in text
    assert "50.0" in text and "25.0" in text and "15.0" in text and "10.0" in text  # 200/100/60/40 of 400


@pytest.mark.parametrize("fault", [
    "none", "absent", "no_log", "bad_json", "duplicate", "error", "strict_error",
    "timeout", "nonzero", "wrong_case", "bad_segments", "nonfinite",
])
def test_complete_matrix_required(tmp_path, fault):
    for soil in ("clay", "gravel", "sand"):
        for factor in (1.0, 1.12, 1.35):
            name = f"{soil}_f{factor}"
            data = rec(618.17, False, True, soil=soil, factor=factor)
            if name != "sand_f1.12":
                write(tmp_path, name, data)
                continue
            if fault == "absent":
                continue
            if fault in ("error", "strict_error"):
                data[fault] = "failed"
            if fault == "wrong_case":
                data["soil"] = "clay"
            if fault == "bad_segments":
                data["segments"] = {"dig": {}}
            if fault == "nonfinite":
                data["residual_J"] = float("nan")
            log = {"timeout": "TIMEOUT after 3600 s", "nonzero": "exit code 1"}.get(fault)
            if fault != "no_log":
                (tmp_path / f"{name}.log").write_text((log or "exit code 0") + "\nfooter\n")
            line = json.dumps(data) + "\n"
            content = {"bad_json": "{", "duplicate": line * 2}.get(fault, line)
            (tmp_path / f"{name}.jsonl").write_text(content)
    path = tmp_path / "summary.csv"
    assert S.main([str(tmp_path), "--csv", str(path)]) == int(fault != "none")
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 9
    failed = [(r["soil"], r["factor"]) for r in rows if r["status"] != "ok"]
    assert failed == ([] if fault == "none" else [("sand", "1.12")])


@pytest.mark.parametrize("folder", ["j1-freeze2-20261220", "j1-flowprop-20261220"])
@pytest.mark.parametrize("stale", ["old.jsonl", "xargs.log"])
def test_launcher_refuses_stale_output(tmp_path, folder, stale):
    source = Path("runs") / folder / "run.sh"
    if not source.exists():
        pytest.skip("local launcher in ignored runs directory")
    dest = tmp_path / source
    dest.parent.mkdir(parents=True)
    # Exercise the preflight only. Never start the worker pool.
    dest.write_text(source.read_text().split("nohup bash", 1)[0] + "\nexit 0\n")
    (dest.parent / stale).write_text("previous run")
    result = subprocess.run(["bash", str(dest)], cwd=tmp_path, capture_output=True)
    assert result.returncode != 0
    assert (dest.parent / stale).read_text() == "previous run"
