"""Simscape converter sensitivity. No shifting or refitting."""

import numpy as np

from tools.j1_attached import window
from tools.j1_checks import write
from tools.j1_closure import matched
from tools.motion_review import force_kN, load, score
from tools.motion_timing import CASES, filter_response


def lag(t, x, y, tau, mask):
    return np.sqrt(np.mean((filter_response(t, x, tau)[mask] - y[mask]) ** 2))


if __name__ == "__main__":
    py = load("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    t = py["t"]
    hold, tau = CASES["halfstep"]
    lift = window(t)
    rows = []
    for case, tc in (("attached", tau), ("dump_fast", tau / 2)):
        ss = load(f"rl/j1_{case}_motion.csv")
        assert ss["t"][0] == 0 and ss["t"][-1] >= hold + t[-1]
        for i, (label, key) in enumerate(
            zip(["boom", "arm", "bucket"], ["boom", "stick", "bucket"])
        ):
            a = py[key + "_ext_mm"]
            b = np.interp(t + hold, ss["t"], ss[key + "_ext_m"]) * 1000
            f = force_kN(py["py_p_" + label + "_bar"], i)
            g = np.interp(t + hold, ss["t"], ss[key + "_F_N"]) * (2 if i == 0 else 1) / 1000
            for phase, sel in (("lift_swing", lift), ("dump", matched(t) & ~lift)):
                rows.append(
                    dict(
                        axis=label,
                        phase=phase,
                        stage_ms=tc * 1000,
                        filter_residual_mm=lag(t, a, b, tc, sel),
                        **score(f[sel], g[sel], a[sel], b[sel]),
                    )
                )
    write("dump_timing", rows)
