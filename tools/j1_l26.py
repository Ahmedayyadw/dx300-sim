"""Verify the matched digging-mode subset at the original swing setting."""

from concurrent.futures import ProcessPoolExecutor

from tools.j1_checks import CFG, start, write
from tools.j1_energy import cycle


def verify(case):
    soil, controller = case
    return cycle((soil, "total", CFG.swing_bar[0]), controller)


if __name__ == "__main__":
    run = start("l26")
    cases = [(soil, ctrl) for soil in CFG.soils for ctrl in ("pd", "lqr", "adrc")]
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = [row for group in pool.map(verify, cases) for row in group]
    for soil in CFG.soils:
        assert len({row["payload_kg"] for row in rows if row["soil"] == soil}) == 1
    write("l26", rows)
    run.finish({"cases": len(cases), "max_error_pct": float(max(r["error_pct"] for r in rows))})
