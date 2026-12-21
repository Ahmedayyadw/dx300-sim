"""Read-only J1 per-cycle and per-tonne energy report.

Input: one or more j1_retime .jsonl files (one JSON record per line). Nothing is simulated
and the inputs are never written.

Output (--out DIR): energy_report.csv, energy_report.tex (booktabs, siunitx) and energy_report.md.

Rows are never dropped. A row whose |residual_J| exceeds 0.1 % of gross energy, or whose
strict_feasible is False, carries a flag in the `flags` column and a marker in the table.

Soil comes from the filename (clay10.jsonl or clay_f1.12.jsonl). The freeze filename
also supplies the factor when the record omits it.

Usage:
    python -m tools.j1_energy_report RUN1.jsonl RUN2.jsonl --out DIR
    python -m tools.j1_energy_report RUN1.jsonl --list-fields
"""

import argparse
import csv
import json
import re
import sys
from pathlib import Path

RESIDUAL_LIMIT_FRAC = 1e-3  # 0.1 % of gross energy
FLAG_RESIDUAL = "residual>0.1%"
FLAG_STRICT = "strict-infeasible"
FREEZE_STEM = re.compile(r"(?P<soil>[a-z]+)_f(?P<factor>\d+(?:\.\d+)?)")

COLUMNS = [
    "source", "soil", "factor", "cycle_s", "payload_kg", "gross_kJ", "negative_kJ",
    "loss_kJ", "residual_J", "kJ_per_cycle", "kJ_per_tonne", "strict_feasible",
    "max_overshoot_pct", "time_lost_s", "flags",
]


def numeric_fields(obj, prefix=""):
    """Yield (dotted_path, value) for every numeric leaf. Bools, nulls, strings, lists skipped."""
    if isinstance(obj, dict):
        for key, val in obj.items():
            yield from numeric_fields(val, f"{prefix}.{key}" if prefix else key)
    elif isinstance(obj, bool):
        return
    elif isinstance(obj, (int, float)):
        yield prefix, obj


def classify(path):
    """Energy, mass, time or other, from the field name (units are in the name)."""
    name = path.rsplit(".", 1)[-1]
    if "kJ" in name or name.endswith("_J"):
        return "energy"
    if name.endswith("_kg"):
        return "mass"
    if name.endswith("_s") or name.endswith("_ms"):
        return "time"
    return "other"


def load_records(path):
    """Read a j1_retime .jsonl file. Blank lines are skipped."""
    records = []
    with Path(path).open() as fh:
        for line in fh:
            if line.strip():
                records.append(json.loads(line))
    return records


def soil_from_stem(stem):
    """Recognize both legacy and freeze run names."""
    if match := FREEZE_STEM.fullmatch(stem):
        return match["soil"]
    return re.sub(r"\d+$", "", stem) or stem


def summarize(rec, soil, source):
    """One report row per record. Missing optional fields become None, never 0."""
    gross_kJ = float(rec["gross_kJ"])
    payload_kg = float(rec["payload_kg"])
    residual_J = float(rec["residual_J"])
    share = rec.get("share") or {}

    flags = []
    if abs(residual_J) > RESIDUAL_LIMIT_FRAC * gross_kJ * 1000.0:
        flags.append(FLAG_RESIDUAL)
    if rec.get("strict_feasible") is False:
        flags.append(FLAG_STRICT)

    return {
        "source": source,
        "soil": soil,
        "factor": rec.get("factor"),
        "cycle_s": rec.get("cycle_s"),
        "payload_kg": payload_kg,
        "gross_kJ": gross_kJ,
        "negative_kJ": rec.get("negative_kJ"),
        "loss_kJ": rec.get("loss_kJ"),
        "residual_J": residual_J,
        "kJ_per_cycle": gross_kJ,
        "kJ_per_tonne": gross_kJ / (payload_kg / 1000.0) if payload_kg > 0 else None,
        "strict_feasible": rec.get("strict_feasible"),
        "max_overshoot_pct": share.get("max_overshoot_pct"),
        "time_lost_s": share.get("total_time_lost_s"),
        "flags": ";".join(flags),
    }


def write_csv(rows, path):
    with Path(path).open("w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=COLUMNS)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: "" if row[k] is None else row[k] for k in COLUMNS})


def write_markdown(rows, path):
    lines = ["| " + " | ".join(COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    for row in rows:
        values = (row[k] for k in COLUMNS)
        cells = (
            "" if v is None else f"{v:.6g}" if isinstance(v, float) else f"{v}" for v in values
        )
        lines.append("| " + " | ".join(cells) + " |")
    Path(path).write_text("\n".join(lines) + "\n")


def _tex_text(s):
    return str(s).replace("_", r"\_").replace("%", r"\%").replace(">", r"$>$")


def _num(value, digits):
    if value is None:
        return "--"
    return rf"\num{{{float(value):.{digits}f}}}"


def _sig(value, digits):
    """Significant-figure format, so tiny time losses (e.g. 5e-5 s) do not round to zero."""
    if value is None:
        return "--"
    return rf"\num{{{float(value):.{digits}g}}}"


def _pct(value):
    if value is None:
        return "--"
    return rf"\num{{{float(value):.1f}}}\,\%"


def write_latex(rows, path):
    head = [
        "Source", "Soil", "Factor", r"$t_\text{cyc}$ [\si{\second}]",
        r"$m$ [\si{\kilogram}]", r"$E_\text{g}$ [\si{\kilo\joule}]",
        r"$E_\text{neg}$ [\si{\kilo\joule}]", r"$E_\text{loss}$ [\si{\kilo\joule}]",
        r"$\Delta E$ [\si{\joule}]", r"kJ/cycle", r"kJ/t", "Strict",
        "Overshoot", r"$\Delta t_\text{lost}$ [\si{\second}]", "Flags",
    ]
    lines = [
        r"\begin{tabular}{l l r r r r r r r r r l r r l}",
        r"\toprule",
        " & ".join(head) + r" \\",
        r"\midrule",
    ]
    for r in rows:
        strict = "--" if r["strict_feasible"] is None else ("yes" if r["strict_feasible"] else "no")
        cells = [
            _tex_text(r["source"]),
            _tex_text(r["soil"]),
            _num(r["factor"], 2),
            _num(r["cycle_s"], 2),
            _num(r["payload_kg"], 1),
            _num(r["gross_kJ"], 1),
            _num(r["negative_kJ"], 1),
            _num(r["loss_kJ"], 2),
            _num(r["residual_J"], 2),
            _num(r["kJ_per_cycle"], 1),
            _num(r["kJ_per_tonne"], 1),
            strict,
            _pct(r["max_overshoot_pct"]),
            _sig(r["time_lost_s"], 3),
            _tex_text(r["flags"]) if r["flags"] else "",
        ]
        lines.append(" & ".join(cells) + r" \\")
    lines += [r"\bottomrule", r"\end{tabular}", ""]
    Path(path).write_text("\n".join(lines))


def list_fields(paths):
    """Return sorted (path, class) pairs seen across all records of all files."""
    seen = set()
    for p in paths:
        for rec in load_records(p):
            for path, _ in numeric_fields(rec):
                seen.add(path)
    return [(p, classify(p)) for p in sorted(seen)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("inputs", nargs="+", type=Path, help="j1_retime .jsonl files")
    parser.add_argument("--out", type=Path, help="output directory for energy_report.csv/.tex")
    parser.add_argument("--list-fields", action="store_true", help="print numeric fields and their class")
    args = parser.parse_args(argv)

    if args.list_fields:
        for path, cls in list_fields(args.inputs):
            print(f"{path}\t{cls}")
        return 0

    if args.out is None:
        parser.error("--out is required unless --list-fields is given")

    rows = []
    for p in args.inputs:
        soil = soil_from_stem(p.stem)
        freeze = FREEZE_STEM.fullmatch(p.stem)
        for rec in load_records(p):
            if "error" in rec:
                error = " ".join(str(rec["error"]).split())
                print(
                    f"warning: skipped mode={rec.get('mode')} factor={rec.get('factor')} error={error}",
                    file=sys.stderr,
                )
                continue
            if freeze and "factor" not in rec:
                rec["factor"] = float(freeze["factor"])
            rows.append(summarize(rec, soil=soil, source=p.name))

    args.out.mkdir(parents=True, exist_ok=True)
    write_csv(rows, args.out / "energy_report.csv")
    write_latex(rows, args.out / "energy_report.tex")
    write_markdown(rows, args.out / "energy_report.md")
    flagged = sum(1 for r in rows if r["flags"])
    print(f"wrote {len(rows)} rows ({flagged} flagged) to {args.out}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
