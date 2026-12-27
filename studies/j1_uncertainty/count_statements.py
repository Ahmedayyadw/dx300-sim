"""Recount every statement of the J1 uncertainty study from the raw cases. Python only, no packages.

python studies/j1_uncertainty/count_statements.py
"""

import gzip
import json
from pathlib import Path

SOILS = ("clay", "gravel", "sand")
DATA = Path(__file__).parent / "data"


def read(name):
    with gzip.open(DATA / name, "rt") as f:
        rows = [json.loads(line) for line in f]
    sets = {}
    for r in rows:
        if r["design"] == "sample":
            key = (r["path"], r["id"].rsplit("/", 1)[1])
            sets.setdefault(key, {})[r["soil"]] = r
    return sets


def works(row):
    """Positive work of each actuator: swing, boom, arm, bucket."""
    w = row["actuator_work_kJ"]
    return list(w.values()) if isinstance(w, dict) else list(w)


def ordered(values):
    return values[0] > values[1] > values[2]


STATEMENTS = {
    "S1 work: clay > gravel > sand": lambda s: ordered([r["gross_kJ"] for r in s]),
    "S2 work per tonne: clay > gravel > sand": lambda s: ordered(
        [r["gross_kJ"] / r["payload_kg"] for r in s]
    ),
    "S3 boom does the most work": lambda s: all(works(r)[1] == max(works(r)) for r in s),
    "S4 boom above half of the work": lambda s: all(works(r)[1] > sum(works(r)) / 2 for r in s),
    "S5 both pumps together under 494 L/min": lambda s: all(r["peak_lpm"] < 494 for r in s),
    "S6 bucket inlet above 247 L/min in a soil": lambda s: any(
        r["branch_peak_lpm"][3] > 247 for r in s
    ),
    "-- work: gravel > sand": lambda s: s[1]["gross_kJ"] > s[2]["gross_kJ"],
}


def main():
    first, second = read("cases_first.jsonl.gz"), read("cases_second.jsonl.gz")
    for path in ("frozen", "deep"):
        parts = []
        for sets in (first, second):
            chosen = [[v[s] for s in SOILS] for k, v in sorted(sets.items()) if k[0] == path]
            parts.append((len(chosen), [s for s in chosen if all(r["status"] == "ok" for r in s)]))
        (n, done), (n2, done2) = parts
        print(f"\n{path} path: {len(done)} of {n} sets finished; new sets {len(done2)} of {n2}")
        print(f"{'statement':44}{'true':>9}{'finished':>10}{'failed=no':>11}{'new sets':>10}")
        for name, test in STATEMENTS.items():
            hit, hit2 = sum(map(test, done)), sum(map(test, done2))
            count, new = f"{hit}/{len(done)}", f"{hit2}/{len(done2)}"
            share = f"{100 * hit / len(done):.1f} %"
            print(f"{name:44}{count:>9}{share:>10}{100 * hit / n:>9.1f} %{new:>10}")
        for i, soil in enumerate(SOILS):
            lost = sum(v[soil]["status"] != "ok" for k, v in first.items() if k[0] == path)
            print(f"   {soil}: {lost} of {n} runs did not finish")


if __name__ == "__main__":
    main()
