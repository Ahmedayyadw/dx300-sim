"""J1 Simscape cross-check: trace -> Excavator_Motion inputs -> joint-torque comparison.

Trace format: docs/j1/simscape_trace_spec.md. Run from the repository root:
  python -m tools.j1_sims legacy  --out DIR               # old sand cycle -> DIR/trace.csv
  python -m tools.j1_sims export  --trace T --out DIR        # DIR/commands.csv, DIR/wrench.csv
  python -m tools.j1_sims compare --trace T --log L --out DIR
The replay between export and compare is Scripts_Data/j1_sims_replay.m.
"""

import argparse
from pathlib import Path

import numpy as np
import pandas as pd

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from tools.export_cycle_to_simscape import V3
from tools.j1_checks import setup
from tools.motion_review import force_kN, score
from tools.motion_timing import integrated_error_pct

AXES = ("swing", "boom", "arm", "bucket")
Q = [f"q_{a}_rad" for a in AXES]
QD = [f"qd_{a}_rad_s" for a in AXES]
TAU = [f"tau_{a}_Nm" for a in AXES]
SOIL = ["soil_Fr_N", "soil_Fz_N", "tip_r_m", "tip_z_m", "piv_r_m", "piv_z_m"]
REQUIRED = ["t_s", *Q, *QD, *TAU, *SOIL, "payload_kg", "segment"]
LOG_COLUMNS = ["t", "swing_T_Nm", "boom_F_N", "stick_F_N", "bucket_F_N"]
SETTLE_S = 1.0  # stationary lead-in added by the replay script
FILTER_S = 0.005  # motion input filter 1/(1 + FILTER_S s)^2, as set in j1_sims_replay.m
WRENCH_STEP_S = 5e-4  # wrench file step, the MaxStep of the replay
LEGACY_NPZ = "rl/25_cycle_sand_stiffdig.npz"


def plant():
    """Legacy cycle plant and reference. Masses, lengths and CoMs are the current ones."""
    p, ref, _, sim = setup("24_flex8dof_cycle_fast", 275)
    return p, ref, sim


def v3_params():
    """Plant with the DX300 v3 cylinder pins, the ones dx300_set_pins puts into Simscape."""
    p = F.params(bucket_L=1.802)
    p["pins_ab"] = dict(p["pins_ab"], **V3)
    return p


def v3_arms(q):
    """Signed moment arms dL/dq [m] of the boom, arm and bucket cylinders, v3 pins."""
    p = v3_params()
    return np.array(
        [(F.boom_cyl(a[1], p)[1], F.arm_cyl(a[2], p)[1], F.bucket_cyl(a[3], p)[1]) for a in q]
    )


def validate(trace):
    missing = [c for c in REQUIRED if c not in trace.columns]
    if missing:
        raise ValueError(f"Trace lacks columns: {', '.join(missing)}")
    values = trace[REQUIRED[:-1]].to_numpy(float)
    if not np.isfinite(values).all():
        raise ValueError("Trace has non-finite values")
    if len(trace) < 3 or not np.all(np.diff(trace.t_s) > 0) or trace.t_s.iloc[0] != 0:
        raise ValueError("Trace time must start at 0 and be strictly increasing")
    return trace


def read_trace(path):
    return validate(pd.read_csv(path))


def legacy_trace(path=LEGACY_NPZ):
    """Old Lab 25 cycle in trace format. Its torques come from the logged cylinder pressures."""
    z = np.load(path)
    p, ref, sim = plant()
    t, q = z["t"], z["q"]
    k = np.floor(t / sim.dt + 1e-8).astype(int)  # control step holding each sample
    n = len(z["Fr"])
    steps = k * sim.dt
    names = [ref.segment_at(s + 1e-9)["name"] for s in steps]
    carried = np.array([ref.segment_at(s + 1e-9)["payload"] > 0 for s in steps])
    dig = k < n
    payload = np.where(carried, z["m_s"][-1], 0.0)
    payload[dig] = z["m_s"][k[dig]]
    soil = np.zeros((len(t), 6))
    for j, key in enumerate(("Fr", "Fz", "tip_r", "tip_z", "piv_r", "piv_z")):
        soil[dig, j] = z[key][k[dig]]
    force = np.column_stack([force_kN(z["pressure_bar"][:, i], i) for i in range(3)]) * 1000
    swing = z["pressure_bar"][:, 3] * 1e5 * p["Dm"] * p["ig"]
    arms = np.array([F.cyl_arms(a, p) for a in q])
    qd = np.gradient(q, t, axis=0)  # the npz has no velocities
    d = pd.DataFrame({"t_s": t})
    d[Q], d[QD] = q, qd
    d[TAU] = np.column_stack((swing, force * arms))
    d[SOIL] = soil
    d["payload_kg"], d["segment"] = payload, names
    d["force_at_start"] = True  # row k*dt takes step k, so interval_soil leaves it alone
    # optional: Python cylinder forces, for the force-space table of the old result
    d["F_boom_N"], d["F_arm_N"], d["F_bucket_N"] = force.T
    return validate(d)


def commands(trace):
    """Slide-joint extensions from the v3 pin-sheet pose, and the swing angle."""
    p = v3_params()
    a2, b1 = np.array([0.571, 0.005]), np.array([1.8461, 2.7558])
    closed = (
        np.linalg.norm(b1 - a2),
        np.linalg.norm(np.subtract(V3["C1"], V3["B2"])),
        F.bucket_cyl(p["pins_ab"]["q4_ref"], p)[0],
    )
    q = trace[Q].to_numpy()
    out = pd.DataFrame({"t": trace.t_s, "swing_deg": np.rad2deg(q[:, 0])})
    for i, (key, fn) in enumerate(
        zip(("boom", "stick", "bucket"), (F.boom_cyl, F.arm_cyl, F.bucket_cyl))
    ):
        out[f"{key}_ext_mm"] = 1000 * (np.array([fn(a, p)[0] for a in q[:, i + 1]]) - closed[i])
    return out


def interval_soil(trace):
    """Trace whose soil force, tip and pivot are those acting from each row to the next.

    The plant holds the dig force over a step, and the row on a step boundary keeps the force of the
    step that ends there. So a dig row takes the next row's values. At the dig / curl_exit boundary
    that is the first post-stop row. Post-stop rows are written at their own state and stay. A trace
    with ``force_at_start`` (the legacy one) already has this timing.
    """
    out = trace.copy()
    if "force_at_start" in trace.columns and trace.force_at_start.all():
        return out
    held = (trace.segment == "dig").to_numpy(copy=True)
    held[-1] = False  # no next row
    rows = np.flatnonzero(held)
    out.loc[out.index[rows], SOIL] = trace[SOIL].to_numpy()[rows + 1]
    return out


def lowpass(t, u, times, tau=FILTER_S):
    """Response of 1/(1 + tau s)^2 to u held from each t to the next, at ``times``. Exact."""
    knots = np.union1d(t, times)
    held = u[np.searchsorted(t, knots, side="right") - 1]
    y, v = held[0].astype(float), np.zeros(u.shape[1])
    out = np.empty((len(knots), u.shape[1]))
    out[0] = y
    for k, dt in enumerate(np.diff(knots)):
        e = y - held[k]
        a = v + e / tau
        decay = np.exp(-dt / tau)
        y = held[k] + (e + a * dt) * decay
        v = (v - a * dt / tau) * decay
        out[k + 1] = y
    return out[np.searchsorted(knots, times)]


def held_wrench(trace):
    """Unfiltered soil plus carried-mass wrench at the bucket CoM on the trace rows.

    World axes, kN and kN m, time + lead-in.
    """
    trace = interval_soil(trace)
    p, _, _ = plant()
    t = trace.t_s.to_numpy()
    q = trace[Q].to_numpy()
    s, angle = q[:, 0], q[:, 1:].sum(axis=1)
    zero = np.zeros_like(s)
    direction = np.column_stack((-np.sin(s), np.cos(s), zero))  # radial, CAD axes
    axis = np.column_stack((np.cos(s), np.sin(s), zero))  # normal to the boom plane
    n = direction * np.cos(angle)[:, None]
    n[:, 2] = np.sin(angle)
    length, lc = p["L"][2], p["lc"][2]
    tip = np.array([B.kin(a, p)[0] for a in q])
    com = direction * tip[:, :1]
    com[:, 2] = tip[:, 1]
    com -= (length - lc) * n

    def acc(y):
        return np.gradient(np.gradient(y, t, axis=0), t, axis=0)

    fr, fz = trace.soil_Fr_N.to_numpy() / 1000, trace.soil_Fz_N.to_numpy() / 1000
    lever = 1 - lc / length  # application point minus CoM, as a fraction of pivot -> tip
    dr = (trace.tip_r_m - trace.piv_r_m).to_numpy() * lever
    dz = (trace.tip_z_m - trace.piv_z_m).to_numpy() * lever
    mass = trace.payload_kg.to_numpy()
    force = direction * fr[:, None] - mass[:, None] * acc(com) / 1000
    force[:, 2] += fz - mass * p["g"] / 1000
    moment = axis * (dr * fz - dz * fr)[:, None] - mass[:, None] * length**2 / 12000 * np.cross(
        n, acc(n)
    )
    return pd.DataFrame(
        np.column_stack((t + SETTLE_S, force, moment)),
        columns=["t", "Fx", "Fy", "Fz", "Tx", "Ty", "Tz"],
    )


def wrench(trace):
    """The replay wrench: ``held_wrench`` through the same filter as the motion.

    Each row of the file is held for WRENCH_STEP_S, so it takes the filtered value at mid-step.
    """
    raw = held_wrench(trace)
    t, end = raw.t.to_numpy(), raw.t.iloc[-1]
    grid = np.append(np.arange(t[0], end - 1e-9, WRENCH_STEP_S), end)
    mid = np.minimum(grid + WRENCH_STEP_S / 2, end)
    values = lowpass(t, raw.to_numpy()[:, 1:], mid)
    return pd.DataFrame(np.column_stack((grid, values)), columns=raw.columns)


def sim_signals(log, t):
    """Replay log at the trace times: swing torque, boom pair / arm / bucket cylinder force."""
    missing = [c for c in LOG_COLUMNS if c not in log.columns]
    if missing:
        raise ValueError(f"Log lacks columns: {', '.join(missing)}")
    clock = log["t"].to_numpy() - SETTLE_S
    if clock[0] > t[0] or clock[-1] < t[-1] or not np.all(np.diff(clock) >= 0):
        raise ValueError("Replay log does not cover the trace")
    out = np.column_stack([np.interp(t, clock, log[c]) for c in LOG_COLUMNS[1:]])
    out[:, 1] *= 2  # one of the two boom cylinders is motion driven
    return out


def sim_torques(log, t, q):
    """Joint torques from Simscape cylinder forces and the v3 moment arms."""
    out = sim_signals(log, t)
    out[:, 1:] *= v3_arms(q)
    return out


def compare(trace, log):
    """Joint-torque table, plus the cylinder-force table when the trace has Python forces."""
    t = trace.t_s.to_numpy()
    ext = commands(trace)
    clock = log["t"].to_numpy() - SETTLE_S
    travel = [np.zeros((2, len(t)))]
    for key in ("boom", "stick", "bucket"):
        actual = np.interp(t, clock, log[f"{key}_ext_m"]) * 1000
        travel.append(np.array([ext[f"{key}_ext_mm"], actual]))

    def table(ref, raw, sim, axes, unit):
        rows = []
        for i, name in axes:
            r = score(ref[:, i], sim[:, i], *travel[i])
            rows.append(
                dict(
                    axis=name,
                    travel_rmse_mm=r["travel_rmse_mm"],
                    **{f"rmse_{unit}": r["force_rmse_kN"], f"bias_{unit}": r["force_bias_kN"]},
                    nrmse_pct=r["force_nrmse_pct"],
                    integrated_pct=integrated_error_pct(t, ref[:, i], clock, raw[:, i]),
                    correlation=r["correlation"],
                    passed=r["passed"],
                )
            )
        return pd.DataFrame(rows)

    signals = sim_signals(log, t)
    q = trace[Q].to_numpy()
    torques = sim_torques(log, t, q)
    raw = log[LOG_COLUMNS[1:]].to_numpy() * [1, 2, 1, 1]
    q_log = np.column_stack([np.interp(clock, t, q[:, j]) for j in range(4)])
    raw_tau = raw * np.column_stack((np.ones(len(clock)), v3_arms(q_log)))
    axes = list(enumerate(AXES))
    # swing has no cylinder: travel is not defined, reported as 0
    if not np.any(trace.tau_swing_Nm):
        axes = axes[1:]
    out = dict(
        torque=table(trace[TAU].to_numpy() / 1000, raw_tau / 1000, torques / 1000, axes, "kNm")
    )
    cols = ["F_boom_N", "F_arm_N", "F_bucket_N"]
    if set(cols) <= set(trace.columns):
        ref = np.column_stack((np.zeros(len(t)), trace[cols] / 1000))
        out["force"] = table(ref, raw / 1000, signals / 1000, axes[-3:], "kN")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("task", choices=("legacy", "export", "compare"))
    ap.add_argument("--trace", type=Path)
    ap.add_argument("--log", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    save = dict(index=False, float_format="%.17g", lineterminator="\n")
    if a.task == "legacy":
        legacy_trace().to_csv(a.out / "trace.csv", **save)
        return
    trace = read_trace(a.trace)
    if a.task == "export":
        commands(trace).to_csv(a.out / "commands.csv", **save)
        wrench(trace).to_csv(a.out / "wrench.csv", **save)
        return
    for name, table in compare(trace, pd.read_csv(a.log)).items():
        table.to_csv(a.out / f"parity_{name}.csv", **save)
        print(f"{name}\n{table.to_string(index=False)}")


if __name__ == "__main__":
    main()
