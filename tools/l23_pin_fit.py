"""Lab L23b: identify arm and bucket cylinder mount pins from OEM cylinder lengths.

Fits the arm pins (B2, B3, C1) and bucket linkage pins (C2, C3, C4, E1, D1) of
dx300sim/flex8dof.py so that the cylinders span the OEM closed..extended lengths:
  arm    2.345 .. 4.100 m  (closed 2.345 + stroke 1.755)
  bucket 1.710 .. 2.860 m  (closed 1.710 + stroke 1.150)
over the joint windows: arm q3 in params['q3_lim_deg'], bucket q4 over a 175 deg window.
A Tikhonov term keeps the pins near the Design-A values (the cylinder lengths alone do not
fix the pins). Reach (A, B, C, F, G) and ground reach L are then checked against the official
working range. Result is IDENTIFIED, NOT MEASURED. Defaults in flex8dof.params() are not changed.

Writes configs/28_l23_pin_identified.yaml only when run as a script with --write.
Usage: python tools/l23_pin_fit.py [--write]
"""

import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from dx300sim import flex8dof as F  # noqa: E402

ARM_CLOSED, ARM_STROKE = 2.345, 1.755  # OEM arm cylinder (Gemini DR / sheet p14, page check pending)
BKT_CLOSED, BKT_STROKE = 1.710, 1.150  # OEM bucket cylinder
ARM_EXT, BKT_EXT = ARM_CLOSED + ARM_STROKE, BKT_CLOSED + BKT_STROKE
BKT_WINDOW_DEG = (-145.0, 30.0)  # 175 deg span; lower end = Design-A limit, upper end ASSUMED
REG_WEIGHT = 0.05  # m per m of pin move from Design A; keeps the solution near the start
ARM_KEYS = ("B2", "B3", "C1")
BKT_KEYS = ("C2", "C3", "C4", "E1", "D1")
OFF = dict(A=10.745, B=10.550, C=7.380, F=10.310, G=8.855)  # official working range [m]
CHECK = dict(L=0.625)  # min ground reach, shop manual (not fitted)


def pack(g):
    return np.concatenate([np.asarray(g[k], float) for k in ARM_KEYS + BKT_KEYS])


def unpack(x):
    x = np.asarray(x, float)
    out = {}
    keys = ARM_KEYS + BKT_KEYS
    for i, k in enumerate(keys):
        out[k] = x[2 * i: 2 * i + 2]
    return out


def with_pins(p, pins):
    q = dict(p)
    g = dict(p["pins_ab"])
    g.update({k: tuple(v) for k, v in pins.items() if k in ARM_KEYS + BKT_KEYS})
    q["pins_ab"] = g
    return q


def arm_lengths(pins, p):
    q = with_pins(p, pins)
    lo, hi = p["q3_lim_deg"]
    return np.array([F.arm_cyl(t, q)[0] for t in np.radians(np.linspace(lo, hi, 131))])


def bucket_lengths(pins, p):
    q = with_pins(p, pins)
    lo, hi = BKT_WINDOW_DEG
    return np.array([F.bucket_cyl(t, q)[0] for t in np.radians(np.linspace(lo, hi, 176))])


def residuals(x, p, x0, lam=REG_WEIGHT):
    pins = unpack(x)
    try:
        La = arm_lengths(pins, p)
        Lb = bucket_lengths(pins, p)
        cyl = [La.min() - ARM_CLOSED, La.max() - ARM_EXT, Lb.min() - BKT_CLOSED, Lb.max() - BKT_EXT]
    except ValueError:  # bucket four-bar cannot close somewhere in the window
        cyl = [1.0, 1.0, 1.0, 1.0]
    return np.concatenate([np.array(cyl), lam * (np.asarray(x) - x0)])


def stroke_window(lengths_fn, q_grid, closed, stroke):
    """Joint range where a cylinder stays inside [closed, closed+stroke] (NaN = bucket does not close)."""
    Lg = np.array([lengths_fn(t) if np.isfinite(lengths_fn(t)) else np.nan for t in q_grid])
    ok = (Lg >= closed) & (Lg <= closed + stroke)
    if not ok.any():
        raise ValueError("no stroke-feasible joint range")
    return float(q_grid[ok].min()), float(q_grid[ok].max())


def _safe_len(fn):
    def f(t):
        try:
            return fn(t)
        except ValueError:
            return float("nan")
    return f


def reach(pins, p, n=41, window="fixed"):
    """Working-range envelope (same method as Lab L23). Boom and boom foot are Design A.

    window="fixed": joint windows of the fit (arm q3_lim_deg, bucket -145..30 deg). Primary.
    window="stroke": joint range where the identified cylinders stay within closed..closed+stroke.
    The OEM gives lengths, not stop angles, so the two conventions can differ; both are reported.
    """
    q = with_pins(p, pins)
    QB = np.radians(np.arange(-90, 90.01, 0.1))
    lb = np.array([F.boom_cyl(t, q)[0] for t in QB])
    okb = (lb >= q["Lclosed"]) & (lb <= q["Lclosed"] + q["cyl"][0, 2])
    Q2 = np.linspace(QB[okb].min(), QB[okb].max(), 41)
    g = q["pins_ab"]
    Q3 = g["q3_ref"] + np.radians(np.arange(-85, 85.01, 0.25))
    Q4 = g["q4_ref"] + np.radians(np.arange(-85, 85.01, 0.25))
    arm_fn = _safe_len(lambda t: F.arm_cyl(t, q)[0])
    bkt_fn = _safe_len(lambda t: F.bucket_cyl(t, q)[0])
    if window == "stroke":
        a = stroke_window(arm_fn, Q3, ARM_CLOSED, ARM_STROKE)
        b = stroke_window(bkt_fn, Q4, BKT_CLOSED, BKT_STROKE)
    else:  # "fixed": the joint windows used by the fit (primary convention)
        a = np.radians(q["q3_lim_deg"])
        b = np.radians(BKT_WINDOW_DEG)
    q2, q3, q4 = np.meshgrid(Q2, np.linspace(*a, n), np.linspace(*b, n), indexing="ij")
    L01, Lbk, r0, z0 = q["L"][:2], q["L"][2], q["r0"], q["z0"]
    px = r0 + L01[0] * np.cos(q2) + L01[1] * np.cos(q2 + q3)
    pz = z0 + L01[0] * np.sin(q2) + L01[1] * np.sin(q2 + q3)
    tx = px + Lbk * np.cos(q2 + q3 + q4)
    tz = pz + Lbk * np.sin(q2 + q3 + q4)
    gnd = np.abs(tz) < 0.08
    return dict(
        A=float(tx.max()),
        B=float(tx[gnd].max()) if gnd.any() else 0.0,
        C=float(-tz.min()),
        F=float(tz.max()),
        G=float(pz.max()),
        L=float(tx[gnd].min()) if gnd.any() else 0.0,
        arm_window_deg=[float(np.degrees(v)) for v in a],
        bucket_window_deg=[float(np.degrees(v)) for v in b],
    )


def fit(max_nfev=300, lam=REG_WEIGHT, start=None):
    """Fit pins. lam: Tikhonov weight anchored at Design A; start: optional starting vector."""
    p = F.params()
    g0 = p["pins_ab"]
    x0 = pack(g0)
    x_start = x0 if start is None else np.asarray(start, float)
    start_cost = 0.5 * float(np.sum(residuals(x_start, p, x0, lam) ** 2))
    sol = least_squares(residuals, x_start, args=(p, x0, lam), max_nfev=max_nfev, method="trf")
    x = sol.x
    try:
        La, Lb = arm_lengths(unpack(x), p), bucket_lengths(unpack(x), p)
        closes = True
    except ValueError:  # bucket four-bar fails to close on the window: report, do not crash
        La = Lb = np.array([np.nan])
        closes = False
    try:
        rch = reach(unpack(x), p)
        rch_stroke = reach(unpack(x), p, window="stroke")
    except (ValueError, IndexError):
        rch = rch_stroke = {k: float("nan") for k in ("A", "B", "C", "F", "G", "L")}
    return dict(
        pins=unpack(x),
        cost=float(sol.cost),
        lam=lam,
        x0=x0,
        converged=bool(sol.success),
        status=int(sol.status),
        start_cost=start_cost,
        arm_min=float(La.min()),
        arm_max=float(La.max()),
        bkt_min=float(Lb.min()),
        bkt_max=float(Lb.max()),
        bucket_closes=closes,
        reach=rch,
        reach_stroke=rch_stroke,
        reach_errors_pct={k: 100 * (rch[k] - OFF[k]) / OFF[k] for k in OFF},
        reach_L_error_mm=1000 * (rch["L"] - CHECK["L"]),
        ground_reach_L=rch["L"],
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--write", action="store_true")
    args = ap.parse_args()
    res = fit()
    print("cost %.4g (start %.4g)" % (res["cost"], res["start_cost"]))
    print("arm cyl %.4f..%.4f m (target %.3f..%.3f)" % (res["arm_min"], res["arm_max"], ARM_CLOSED, ARM_EXT))
    print("bkt cyl %.4f..%.4f m (target %.3f..%.3f)" % (res["bkt_min"], res["bkt_max"], BKT_CLOSED, BKT_EXT))
    for k in OFF:
        print("reach %s: official %.3f model %.3f error %+.2f %%" % (k, OFF[k], res["reach"][k], res["reach_errors_pct"][k]))
    print("reach L (check): official %.3f model %.3f" % (CHECK["L"], res["ground_reach_L"]))
    if args.write:
        import yaml

        out = dict(
            status="identified_not_measured",
            label="IDENTIFIED from OEM cylinder lengths and working range; NOT measured pin centers",
            used_by_defaults=False,
            oem_inputs=dict(arm_closed_m=ARM_CLOSED, arm_stroke_m=ARM_STROKE, bkt_closed_m=BKT_CLOSED,
                            bkt_stroke_m=BKT_STROKE, bucket_window_deg=list(BKT_WINDOW_DEG),
                            source="Gemini DR + sheet p14, page check pending", excluded="M (undefined in repo)"),
            regularisation_m_per_m=REG_WEIGHT,
            pins={k: [float(v[0]), float(v[1])] for k, v in res["pins"].items()},
            residual_cost=res["cost"],
            reach_errors_pct={k: round(v, 3) for k, v in res["reach_errors_pct"].items()},
            ground_reach_L_m=round(res["ground_reach_L"], 4),
            ground_reach_L_stroke_window_m=round(res["reach_stroke"]["L"], 4),
            validity=dict(
                kinematics_and_reach="valid for kinematic and reach results (lambda >= 0.01)",
                force_results="NOT valid for force results",
                lambda_dependence=(
                    "unregularised (lambda 0) is non-unique: max static force spread 182 % over valid starts; "
                    "lambda 0.01-0.2 agree: max force spread 0.18 % (runs/l23-nonuniq-20261219/results.json)"
                ),
                reach_convention=(
                    "L = 0.664 m with fixed joint windows (fit convention, primary; +39 mm vs 0.625 +/- 0.030) "
                    "and 0.614 m with stroke-limited windows (alternative; the OEM gives lengths, not stop angles)"
                ),
                cross_check_poses=(
                    "only 4 of the 13 Simscape cross-check poses are reproducible (held poses t = 5.0, 9.0, 13.5, 17.9 s); "
                    "the 9 bucket-sweep poses have no generator in the repo"
                ),
                not_checked="minimum swing radius M (4055 mm): the model has no upperstructure tail geometry",
            ),
        )
        path = ROOT / "configs" / "28_l23_pin_identified.yaml"
        path.write_text(yaml.safe_dump(out, sort_keys=False))
        print("wrote", path)


if __name__ == "__main__":
    main()
