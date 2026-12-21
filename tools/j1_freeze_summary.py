"""Tables for a j1_retime freeze run: one jsonl + log per case, named {soil}_f{factor}.

Usage: python -m tools.j1_freeze_summary RUN_DIR [--csv OUT.csv]

Rules: kJ/t uses the MEASURED payload (gross kJ / payload t), never the target. A case that stops short of
the target (target_reached False, predicted_reached True) is reported with its shortfall and stays an ok
row. Only a crash, a strict failure or a missing result (timeout) is an error row. net_kJ is the signed
hydraulic work, gross_kJ - negative_kJ.
"""

import argparse
import csv
import json
import re
import sys
from pathlib import Path

ACTUATORS = ("boom", "arm", "bucket", "swing")
SEGMENTS = ("dig", "curl_exit", "lift_swing", "dump", "swing_back")
COLUMNS = (
    "soil", "factor", "status", "payload_kg", "target_kg", "target_reached", "predicted_reached", "short_kg",
    "cycle_s", "gross_kJ", "net_kJ", "kJ_per_t", "residual_J", "post_stop_soil_kJ", "max_overshoot_pct",
    "overshoot_segment", "error",
)
NAME = re.compile(r"^(?P<soil>[a-z]+)_f(?P<factor>[0-9.]+)$")


def status(rec):
    if rec is None:
        return "missing"
    if "error" in rec:
        return "error"
    return "strict_fail" if rec.get("strict_error") else "ok"


def error_text(rec, log_tail=""):
    if rec is None:
        return log_tail or "no result file"
    text = rec.get("error") or rec.get("strict_error") or ""
    return " ".join(str(text).split())[:90]


def row(soil, factor, rec, log_tail=""):
    rec = rec or {}
    segs = (rec.get("share") or {}).get("per_segment") or {}
    worst = min(segs, key=lambda n: segs[n]["min_scale"]) if segs else None
    if worst is not None and segs[worst]["min_scale"] >= 1.0:
        worst = None
    payload, gross = rec.get("payload_kg"), rec.get("gross_kJ")
    target = rec.get("target_payload_kg")
    ok = status(rec or None) in ("ok", "strict_fail")
    short = target - payload if ok and target is not None and payload is not None and payload < target else None
    neg = rec.get("negative_kJ")
    values = dict(
        soil=soil, factor=factor, status=status(rec or None), payload_kg=payload, target_kg=target,
        target_reached=rec.get("target_reached"), predicted_reached=rec.get("predicted_reached"),
        short_kg=short, cycle_s=rec.get("cycle_s"), gross_kJ=gross,
        net_kJ=None if gross is None or neg is None else gross - neg,
        kJ_per_t=gross / (payload / 1000.0) if gross is not None and payload else None,
        residual_J=rec.get("residual_J"), post_stop_soil_kJ=rec.get("post_stop_soil_kJ"),
        max_overshoot_pct=(rec.get("share") or {}).get("max_overshoot_pct"), overshoot_segment=worst,
        error=error_text(rec or None, log_tail) if status(rec or None) != "ok" else None,
    )
    return values


def segment_peaks(rec):
    return {n: v["peak_lpm"] for n, v in (rec.get("segments") or {}).items()}


def shares(rec):
    work = rec.get("actuator_work_kJ")
    if not work:
        return {}
    total = sum(work[a] for a in ACTUATORS)
    return {a: 100.0 * work[a] / total for a in ACTUATORS} if total > 0 else {}


def load(folder):
    """[(soil, factor, record or None, log tail)] for every {soil}_f{factor}.log, sorted."""
    cases = []
    for log in sorted(Path(folder).glob("*.log")):
        m = NAME.match(log.stem)
        if not m:
            continue
        out = log.with_suffix(".jsonl")
        rec = None
        if out.exists():
            lines = [ln for ln in out.read_text().splitlines() if ln.strip()]
            rec = json.loads(lines[-1]) if lines else None
        tail = (log.read_text().strip().splitlines() or [""])[-1][:90]
        cases.append((m["soil"], float(m["factor"]), rec, tail))
    return sorted(cases, key=lambda c: (c[0], c[1]))


def fmt(name, value):
    if value is None:
        return "-"
    digits = dict(
        payload_kg=2, target_kg=0, short_kg=2, cycle_s=2, gross_kJ=1, net_kJ=1, kJ_per_t=1, residual_J=1,
        post_stop_soil_kJ=3, max_overshoot_pct=1, factor=3,
    )
    if name in digits and not isinstance(value, (str, bool)):
        return f"{value:.{digits[name]}f}"
    return str(value)


def table(headers, rows):
    out = ["| " + " | ".join(headers) + " |", "|" + "|".join("---" for _ in headers) + "|"]
    out += ["| " + " | ".join(r) + " |" for r in rows]
    return "\n".join(out)


def report(cases):
    main_rows = [row(s, f, r, tail) for s, f, r, tail in cases]
    parts = [table(COLUMNS, [[fmt(c, r[c]) for c in COLUMNS] for r in main_rows])]
    peaks = [(s, f, segment_peaks(r)) for s, f, r, _ in cases if r and "error" not in r]
    if peaks:
        names = [n for n in SEGMENTS if any(n in p for _, _, p in peaks)]
        names += sorted({n for _, _, p in peaks for n in p} - set(names))
        parts.append("Peak pump flow per segment [L/min]\n\n" + table(
            ["soil", "factor", *names],
            [[s, f"{f:g}", *(f"{p[n]:.1f}" if n in p else "-" for n in names)] for s, f, p in peaks],
        ))
    shared = [(s, f, shares(r)) for s, f, r, _ in cases if r and "error" not in r]
    if shared:
        parts.append("Actuator share of positive hydraulic work [%]\n\n" + table(
            ["soil", "factor", *ACTUATORS],
            [[s, f"{f:g}", *(f"{sh[a]:.1f}" if sh else "-" for a in ACTUATORS)] for s, f, sh in shared],
        ))
    return "\n\n".join(parts), main_rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--csv", type=Path, default=None)
    args = parser.parse_args(argv)
    cases = load(args.folder)
    if not cases:
        print(f"no {{soil}}_f{{factor}}.log files in {args.folder}", file=sys.stderr)
        return 1
    text, rows = report(cases)
    print(text)
    if args.csv is not None:
        with args.csv.open("w", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=COLUMNS)
            writer.writeheader()
            writer.writerows({k: "" if v is None else v for k, v in r.items()} for r in rows)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
