"""Solver sensitivity, full sand trajectory synchronization and matched cylinder work."""

import numpy as np
import pandas as pd

from tools.j1_attached import window
from tools.j1_checks import write
from tools.j1_closure import matched
from tools.j1_geometry import reconstruct
from tools.j1_sync import timing
from tools.motion_review import force_kN, load
from tools.motion_timing import CASES, cylinder_work


def delta(a, b):
    keys = ["axis", "phase", "spacing_ms", "stage_ms", "n"]
    a, b = (frame.set_index(keys).sort_index() for frame in (a, b))
    if not a.index.equals(b.index) or a.index.has_duplicates or len(a) != 6:
        raise ValueError("Unpaired comparison")
    out = b.copy()
    for name in ("travel_rmse_mm", "correlation", "force_nrmse_pct", "integrated_force_pct"):
        out["change_" + name] = b[name] - a[name]
    return out.reset_index()


def compare():
    z = np.load("rl/25_cycle_sand_stiffdig.npz")
    py = load("rl/3d4_cycle_sand_stiffdig_dx300geom.csv")
    t = z["t"]
    np.testing.assert_allclose(t, py["t"], rtol=0, atol=1e-9)
    lift = window(t)
    dump = matched(t) & ~lift
    hold = CASES["halfstep"][0]
    motion = []
    work = []
    for name in ["attached", "dump_fast", "dump_dense50", "dump_dense25", "dump_refined"]:
        ss = load(f"rl/j1_{name}_motion.csv")
        assert ss["t"][0] == 0 and ss["t"][-1] >= t[-1] + hold
        q, tip = reconstruct(ss, t, z["q"])
        e = np.rad2deg(q - z["q"])
        d = np.linalg.norm(tip - z["tip"], axis=1) * 1000
        motion.append(
            dict(
                case=name,
                n=len(t),
                tip_rms_mm=np.sqrt(np.mean(d**2)),
                tip_peak_mm=d.max(),
                **dict(
                    zip(
                        ["swing_rms_deg", "boom_rms_deg", "arm_rms_deg", "bucket_rms_deg"],
                        np.sqrt(np.mean(e**2, axis=0)),
                    )
                ),
            )
        )
        for i, (axis, key) in enumerate(
            zip(["boom", "arm", "bucket"], ["boom", "stick", "bucket"])
        ):
            x = py[key + "_ext_mm"]
            y = np.interp(t + hold, ss["t"], ss[key + "_ext_m"]) * 1000
            f = force_kN(py["py_p_" + axis + "_bar"], i)
            g = np.interp(t + hold, ss["t"], ss[key + "_F_N"]) * (2 if i == 0 else 1) / 1000
            for phase, mask in (("lift_swing", lift), ("dump", dump)):
                wp, wn = cylinder_work(x[mask], f[mask])
                sp, sn = cylinder_work(y[mask], g[mask])
                work.append(
                    dict(
                        case=name,
                        phase=phase,
                        axis=axis,
                        py_pos_kJ=wp,
                        py_neg_kJ=wn,
                        ss_pos_kJ=sp,
                        ss_neg_kJ=sn,
                        net_difference_kJ=(sp - sn) - (wp - wn),
                    )
                )
    write("motion_sync", motion)
    write("work_sync", work)


if __name__ == "__main__":
    data = pd.read_csv("rl/j1_interpolation.csv")
    paired = delta(data[(data.stage_ms == 2.5) & (data.spacing_ms == 1)], timing(refined=True))
    paired.to_csv("rl/j1_refined.csv", index=False)
    compare()
