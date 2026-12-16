"""3D-4 inverse stroke check on the observed monotone operating branch."""

import numpy as np
from scipy.interpolate import PchipInterpolator

from dx300sim import flex8dof as F
from tools.export_cycle_to_simscape import V3
from tools.j1_checks import setup, write
from tools.motion_review import load


def invert(length, angles, target):
    sample = np.linspace(min(angles), max(angles), 2001)
    values = np.array([length(a) for a in sample])
    if values[-1] < values[0]:
        values, sample = values[::-1], sample[::-1]
    result = PchipInterpolator(values, sample, extrapolate=False)(target)
    if not np.isfinite(result).all():
        raise ValueError("Stroke outside the tested monotonic interval")
    return result


def reconstruct(ss, t, reference):
    p, *_ = setup("24_flex8dof_cycle_fast", 275)
    p["pins_ab"] = dict(p["pins_ab"], **V3)
    closed = [
        np.linalg.norm(np.array([1.8461, 2.7558]) - [0.571, 0.005]),
        np.linalg.norm(np.subtract(V3["C1"], V3["B2"])),
        F.bucket_cyl(p["pins_ab"]["q4_ref"], p)[0],
    ]
    q = [np.interp(t + 1, ss["t"], ss["swing_rad"])]
    for i, (key, fn) in enumerate(
        zip(["boom", "stick", "bucket"], [F.boom_cyl, F.arm_cyl, F.bucket_cyl])
    ):
        lengths = closed[i] + np.interp(t + 1, ss["t"], ss[key + "_ext_m"])
        theta = reference[:, i + 1]
        bounds = np.array([min(theta), max(theta)]) + np.radians([-1, 1])
        q.append(invert(lambda a: fn(a, p)[0], bounds, lengths))
    q = np.array(q).T
    tip = np.array([F.tip(a, p) for a in q])
    return q, np.column_stack((np.cos(q[:, 0]) * tip[:, 0], np.sin(q[:, 0]) * tip[:, 0], tip[:, 1]))


if __name__ == "__main__":
    z = np.load("rl/25_cycle_sand_stiffdig.npz")
    rows = []
    for name in ["sand", "inertia"]:
        ss = load(f"rl/j1_{name}_motion.csv")
        t = z["t"]
        assert ss["t"][-1] >= t[-1] + 1 and ss["t"][0] <= 1
        q, tip = reconstruct(ss, t, z["q"])
        for key, err, unit in [("tip", tip - z["tip"], "m")] + [
            (key, np.degrees(q[:, i : i + 1] - z["q"][:, i : i + 1]), "deg")
            for i, key in enumerate(["swing", "boom", "arm", "bucket"])
        ]:
            vel = np.gradient(err, t, axis=0)
            rows.append(
                dict(
                    case=name,
                    axis=key,
                    unit=unit,
                    rmse=np.sqrt(np.mean(np.sum(err**2, axis=1))),
                    velocity_rmse_per_s=np.sqrt(np.mean(np.sum(vel**2, axis=1))),
                    peak_abs=np.max(np.linalg.norm(err, axis=1)),
                )
            )
    write("geometry", rows)
