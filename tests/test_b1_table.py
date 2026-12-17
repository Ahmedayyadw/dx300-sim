"""tools/b1_table.py: the default run reproduces rl/b1_summary.csv; --suffix _cap summarizes the relief-cap run."""
import csv
import os
import shutil
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SUFFIXES = ("", "_cap")


def _run(tmp_path, *args):
    """Run b1_table.py on a copy of the committed B1 CSVs so the repo files are never rewritten."""
    (tmp_path / "rl").mkdir()
    (tmp_path / "tools").mkdir()
    shutil.copy(os.path.join(ROOT, "tools", "b1_table.py"), tmp_path / "tools")
    for c in ("pd", "lqr", "adrc"):
        for s in SUFFIXES:
            f = f"b1_{c}_new100_variants{s}.csv"
            shutil.copy(os.path.join(ROOT, "rl", f), tmp_path / "rl" / f)
    shutil.copy(os.path.join(ROOT, "rl", "b1_summary.csv"), tmp_path / "rl" / "b1_summary_committed.csv")
    subprocess.run([sys.executable, str(tmp_path / "tools" / "b1_table.py"), *args], check=True,
                   capture_output=True)
    return tmp_path / "rl"


def _rows(path):
    return list(csv.DictReader(open(path)))


def test_default_reproduces_committed_summary(tmp_path):
    rl = _run(tmp_path)
    assert _rows(rl / "b1_summary.csv") == _rows(rl / "b1_summary_committed.csv")


def test_cap_suffix_writes_separate_summary(tmp_path):
    rl = _run(tmp_path, "--suffix", "_cap")
    rows = _rows(rl / "b1_summary_cap.csv")
    assert [r["controller"] for r in rows] == ["PD"] * 4 + ["LQR"] * 4 + ["ADRC"] * 4
    assert all(int(r["n"]) == 100 for r in rows)
    # the default summary is not touched by a suffixed run
    assert not (rl / "b1_summary.csv").exists()
