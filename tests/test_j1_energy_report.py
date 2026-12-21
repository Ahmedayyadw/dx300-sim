"""Tests for tools/j1_energy_report.py. Synthetic records only, no simulation."""

import csv
import json

import pytest

from tools import j1_energy_report as R


def _record(**over):
    rec = {
        "feasible": True,
        "strict_feasible": True,
        "strict_error": None,
        "cycle_s": 18.0,
        "dig_s": 3.5,
        "payload_kg": 500.0,
        "gross_kJ": 400.0,
        "negative_kJ": 250.0,
        "loss_kJ": 3.0,
        "residual_J": 10.0,
        "specific_kJ_per_kg": 0.8,
        "factor": 1.0,
        "share": {
            "total_time_lost_s": 0.1,
            "min_scale": 0.9,
            "max_overshoot_pct": 11.1,
            "share_feasible": True,
            "per_segment": {"dig": {"time_lost_s": 0.1, "min_scale": 0.9}},
        },
    }
    rec.update(over)
    return rec


def _write_jsonl(path, records):
    path.write_text("\n".join(json.dumps(r) for r in records) + "\n")
    return path


def test_numeric_fields_walks_nested_and_skips_non_numeric():
    rec = {"a": 1.5, "b": True, "c": None, "d": "x", "e": [1, 2], "f": {"g": 3}}
    fields = dict(R.numeric_fields(rec))
    assert fields == {"a": 1.5, "f.g": 3}


def test_classify_marks_energy_mass_time():
    assert R.classify("gross_kJ") == "energy"
    assert R.classify("residual_J") == "energy"
    assert R.classify("payload_kg") == "mass"
    assert R.classify("cycle_s") == "time"
    assert R.classify("share.total_time_lost_s") == "time"
    assert R.classify("factor") == "other"


def test_load_records_skips_blank_lines(tmp_path):
    p = tmp_path / "clay10.jsonl"
    p.write_text(json.dumps(_record()) + "\n\n" + json.dumps(_record(factor=1.6)) + "\n")
    recs = R.load_records(p)
    assert [r["factor"] for r in recs] == [1.0, 1.6]


def test_soil_from_stem_strips_trailing_digits():
    assert R.soil_from_stem("clay10") == "clay"
    assert R.soil_from_stem("gravel16") == "gravel"


def test_freeze_filename_supplies_soil_and_factor(tmp_path):
    record = _record()
    del record["factor"]
    src = _write_jsonl(tmp_path / "clay_f1.12.jsonl", [record, _record(factor=1.35)])
    assert R.main([str(src), "--out", str(tmp_path)]) == 0
    with (tmp_path / "energy_report.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert [(r["soil"], r["factor"]) for r in rows] == [("clay", "1.12"), ("clay", "1.35")]


def test_summarize_per_cycle_and_per_tonne():
    row = R.summarize(_record(), soil="clay", source="clay10.jsonl")
    assert row["gross_kJ"] == pytest.approx(400.0)
    assert row["kJ_per_cycle"] == pytest.approx(400.0)
    assert row["kJ_per_tonne"] == pytest.approx(800.0)  # 400 kJ / 0.5 t
    assert row["max_overshoot_pct"] == pytest.approx(11.1)
    assert row["time_lost_s"] == pytest.approx(0.1)
    assert row["flags"] == ""


def test_summarize_without_share_block_leaves_share_fields_empty():
    rec = _record()
    del rec["share"]
    row = R.summarize(rec, soil="clay", source="clay0.jsonl")
    assert row["max_overshoot_pct"] is None
    assert row["time_lost_s"] is None


def test_residual_above_tenth_percent_is_flagged():
    # 0.1 % of 400 kJ = 400 J. 401 J must be flagged, 399 J must not.
    hi = R.summarize(_record(residual_J=401.0), soil="clay", source="a.jsonl")
    lo = R.summarize(_record(residual_J=399.0), soil="clay", source="a.jsonl")
    assert "residual>0.1%" in hi["flags"]
    assert "residual>0.1%" not in lo["flags"]


def test_negative_residual_is_flagged_by_magnitude():
    row = R.summarize(_record(residual_J=-500.0), soil="clay", source="a.jsonl")
    assert "residual>0.1%" in row["flags"]


def test_strict_infeasible_is_flagged_not_dropped():
    row = R.summarize(_record(strict_feasible=False), soil="clay", source="a.jsonl")
    assert row["strict_feasible"] is False
    assert "strict-infeasible" in row["flags"]


def test_csv_and_latex_written_with_flags(tmp_path):
    rows = [
        R.summarize(_record(), soil="clay", source="clay10.jsonl"),
        R.summarize(_record(strict_feasible=False), soil="gravel", source="gravel16.jsonl"),
    ]
    csv_path = tmp_path / "energy_report.csv"
    tex_path = tmp_path / "energy_report.tex"
    R.write_csv(rows, csv_path)
    R.write_latex(rows, tex_path)

    csv_text = csv_path.read_text().splitlines()
    assert csv_text[0].startswith("source,soil,factor,cycle_s,payload_kg")
    assert "strict-infeasible" in csv_text[2]

    tex = tex_path.read_text()
    assert "\\toprule" in tex and "\\bottomrule" in tex
    assert "\\num{400.0}" in tex
    assert "\\num{11.1}\\,\\%" in tex
    assert "strict-infeasible" in tex


def test_cli_writes_both_files(tmp_path, capsys):
    src = _write_jsonl(tmp_path / "clay10.jsonl", [_record()])
    out = tmp_path / "out"
    rc = R.main([str(src), "--out", str(out)])
    assert rc == 0
    assert (out / "energy_report.csv").exists()
    assert (out / "energy_report.tex").exists()
    assert "clay10.jsonl" in (out / "energy_report.csv").read_text()


def test_list_fields_prints_numeric_paths(tmp_path, capsys):
    src = _write_jsonl(tmp_path / "clay10.jsonl", [_record()])
    rc = R.main([str(src), "--list-fields"])
    assert rc == 0
    out = capsys.readouterr().out
    assert "gross_kJ\tenergy" in out
    assert "share.total_time_lost_s\ttime" in out


def test_error_rows_are_skipped_with_one_warning_each(tmp_path, capsys):
    bad = {"mode": "dig", "factor": 1.35, "error": "RuntimeError: step size\ntoo small", "error_tb": "Traceback"}
    p = _write_jsonl(tmp_path / "clay10.jsonl", [_record(), bad])
    assert R.main([str(p), "--out", str(tmp_path / "out")]) == 0
    warnings = [ln for ln in capsys.readouterr().err.splitlines() if ln.startswith("warning:")]
    assert warnings == ["warning: skipped mode=dig factor=1.35 error=RuntimeError: step size too small"]
    body = (tmp_path / "out" / "energy_report.csv").read_text().splitlines()
    assert len(body) == 2  # header + the one good row


def test_cli_writes_markdown_with_every_row_and_flag(tmp_path):
    src = _write_jsonl(tmp_path / "clay10.jsonl", [_record(), _record(strict_feasible=False)])
    assert R.main([str(src), "--out", str(tmp_path)]) == 0
    lines = (tmp_path / "energy_report.md").read_text().splitlines()
    assert lines[0].startswith("| source | soil | factor |")
    assert len(lines) == 4  # header, rule, two rows
    assert "strict-infeasible" in lines[3]
