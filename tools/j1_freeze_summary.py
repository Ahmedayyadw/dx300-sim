"""Tables for a j1_retime freeze run: one jsonl + log per case, named {soil}_f{factor}.

Usage: python -m tools.j1_freeze_summary RUN_DIR [--csv OUT.csv]

Use measured payload for kJ/t. An early predictive stop is still a completed cycle.
Net work is gross minus negative work. Each expected case gets a row, including
missing or invalid results, failed jobs and partial cycles.
"""

import argparse
import csv
import json
import math
import re
from pathlib import Path

ACTUATORS = ("boom", "arm", "bucket", "swing")
SEGMENTS = ("dig", "curl_exit", "lift_swing", "dump", "swing_back")
COLUMNS = (
    "soil", "factor", "status", "payload_kg", "target_kg", "target_reached", "predicted_reached", "short_kg",
    "cycle_s", "gross_kJ", "net_kJ", "kJ_per_t", "residual_J", "post_stop_soil_kJ", "max_overshoot_pct",
    "overshoot_segment", "error",
)
SOILS = ("clay", "gravel", "sand")
FACTORS = (1.0, 1.12, 1.35)
LOG_FAILURE = re.compile(r"\bTIMEOUT\b|\bexit code\s+(?!0\b)-?\d+", re.IGNORECASE)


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
    if status(rec) != "ok":
        # A partial run may carry a planned duration and partial energy totals.
        return dict.fromkeys(COLUMNS) | dict(
            soil=soil, factor=factor, status=status(rec), error=error_text(rec, log_tail)
        )
    segs = (rec.get("share") or {}).get("per_segment") or {}
    worst = min(segs, key=lambda n: segs[n]["min_scale"]) if segs else None
    if worst is not None and segs[worst]["min_scale"] >= 1.0:
        worst = None
    payload, gross = rec.get("payload_kg"), rec.get("gross_kJ")
    target = rec.get("target_payload_kg")
    short = target - payload if target is not None and payload is not None and payload < target else None
    neg = rec.get("negative_kJ")
    values = dict(
        soil=soil, factor=factor, status="ok", payload_kg=payload, target_kg=target,
        target_reached=rec.get("target_reached"), predicted_reached=rec.get("predicted_reached"),
        short_kg=short, cycle_s=rec.get("cycle_s"), gross_kJ=gross,
        net_kJ=None if gross is None or neg is None else gross - neg,
        kJ_per_t=gross / (payload / 1000.0) if gross is not None and payload else None,
        residual_J=rec.get("residual_J"), post_stop_soil_kJ=rec.get("post_stop_soil_kJ"),
        max_overshoot_pct=(rec.get("share") or {}).get("max_overshoot_pct"), overshoot_segment=worst,
        error=None,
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


def reject_constant(value):
    raise ValueError(f"non-finite JSON value {value}")


def read_case(folder, soil, factor):
    stem = f"{soil}_f{factor}"
    log = folder / f"{stem}.log"
    out = folder / f"{stem}.jsonl"
    if not log.is_file():
        return None, f"missing {log.name}"
    failure = next((ln for ln in log.read_text().splitlines() if LOG_FAILURE.search(ln)), "")
    if not out.is_file():
        return None, failure or f"missing {out.name}"
    # Each job writes exactly one JSON object. Reject concatenated or partial results.
    rec = json.loads(out.read_text(), parse_constant=reject_constant)
    if not isinstance(rec, dict):
        raise ValueError("expected a JSON object")
    if status(rec) != "ok":
        return rec, ""
    if failure:
        return {"error": failure}, ""
    if rec.get("soil", soil) != soil or rec.get("factor", factor) != factor:
        raise ValueError("case does not match filename")
    if not all(math.isfinite(rec[key]) for key in ("cycle_s", "gross_kJ", "payload_kg")):
        raise ValueError("non-finite cycle result")
    return rec, ""


def load(folder):
    """Account for the whole matrix, including jobs that never created a log."""
    cases = []
    for soil in SOILS:
        for factor in FACTORS:
            try:
                rec, detail = read_case(Path(folder), soil, factor)
            except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
                rec, detail = {"error": f"invalid result: {exc}"}, ""
            cases.append((soil, factor, rec, detail))
    return cases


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
    main_rows, peaks, shared = [], [], []
    for soil, factor, rec, detail in cases:
        try:
            result = row(soil, factor, rec, detail)
            if result["status"] == "ok":
                flows, work = segment_peaks(rec), shares(rec)
                for name, value in result.items():
                    fmt(name, value)
                if not all(math.isfinite(v) for v in (*flows.values(), *work.values())):
                    raise ValueError("non-finite segment flow or work share")
                peaks.append((soil, factor, flows))
                shared.append((soil, factor, work))
        except (KeyError, TypeError, AttributeError, ValueError, OverflowError) as exc:
            result = row(soil, factor, {"error": f"invalid metrics: {exc}"})
        main_rows.append(result)
    parts = [table(COLUMNS, [[fmt(c, r[c]) for c in COLUMNS] for r in main_rows])]
    if peaks:
        names = [n for n in SEGMENTS if any(n in p for _, _, p in peaks)]
        names += sorted({n for _, _, p in peaks for n in p} - set(names))
        parts.append("Peak pump flow per segment [L/min]\n\n" + table(
            ["soil", "factor", *names],
            [[s, f"{f:g}", *(f"{p[n]:.1f}" if n in p else "-" for n in names)] for s, f, p in peaks],
        ))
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
    text, rows = report(cases)
    print(text)
    if args.csv is not None:
        with args.csv.open("w", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=COLUMNS)
            writer.writeheader()
            writer.writerows({k: "" if v is None else v for k, v in r.items()} for r in rows)
    return int(any(r["status"] != "ok" for r in rows))


if __name__ == "__main__":
    raise SystemExit(main())
