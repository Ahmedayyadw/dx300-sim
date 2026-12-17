"""Replays of existing J1 cycles. Run as python -m tools.j1_checks."""

import csv
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from omegaconf import OmegaConf
from scipy.integrate import trapezoid

from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_cycle as Y
from dx300sim import runlog

CFG = OmegaConf.load("configs/j1_checks.yaml")


def settings():
    return list(CFG.swing_bar)


def setup(filename, setting, speed=1):
    c = OmegaConf.load(f"configs/{filename}.yaml")
    assert c.plant.bucket_L == CFG.bucket_m
    p = C.setup(**c.plant)
    p["relief_swing"] = setting * 1e5
    r = c.reference
    ref = Y.Reference(
        OmegaConf.to_container(c.waypoints),
        np.array(r.vmax) * speed,
        np.array(r.amax) * speed**2,
        r.dwell,
    )
    return p, ref, Y.CyclePD(p, **c.controller), c.sim


def write(name, rows):
    with open(f"rl/j1_{name}.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def fix2(pair):
    setting, speed = pair
    p, ref, ctrl, sim = setup("21_flex8dof_cycle", setting, speed)
    h = Y.run_cycle(p, ref, ctrl, dt=sim.dt, fine=sim.fine, pin_every=1)
    t = h["t"]
    swing = np.abs(h["pressure_bar"][:, 3])
    # Swing has zero gravity torque. Targets and actuator gains are payload independent.
    demand = np.array(
        [
            p["Kp"][0, 0] * (q[0] - a) + p["Kd"][0, 0] * (v[0] - b)
            for (q, v), a, b in zip(map(ref, t), h["th"][:, 0], h["thd"][:, 0])
        ]
    ) / (p["Dm"] * p["ig"] * 1e5)
    phases = Y.phase_summary(h, ref)
    return dict(
        setting_bar=setting,
        speed=speed,
        duration_s=t[-1],
        swing_peak_bar=max(swing),
        clipped_s=trapezoid((abs(demand) > setting).astype(float), t),
        over_s=trapezoid((swing > setting).astype(float), t),
        swing_error_deg=np.degrees(max(abs(h["q"][:, 0] - h["q_ref"][:, 0]))),
        drive_kJ=sum(a["E_drive_kJ"].sum() for a in phases),
        negative_kJ=sum(a["E_negative_kJ"].sum() for a in phases),
        A_kN=max(h["pins_kN"]["A"]),
        B3_kN=max(h["pins_kN"]["B3"]),
    )


def start(name):
    runlog.set_global_seed(CFG.seed)
    return runlog.start_run("j1_" + name, CFG, CFG.seed)


if __name__ == "__main__":
    run = start("fix2")
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows = list(pool.map(fix2, [(p, s) for p in settings() for s in CFG.speeds]))
    write("fix2", rows)
    run.finish({"cases": len(rows), "peak_bar": max(r["swing_peak_bar"] for r in rows)})
