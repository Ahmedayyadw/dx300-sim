"""RT-1: compare the 4 retrained SAC models with the originals, then build the final 9-model P1 table
at the 323.6 bar relief (error, miss, mechanical energy AND pump energy for every model).

Reads only result files (no simulation):
  rl/19_retrain_*.csv                      the 4 retrained models (Lab 19 eval100, one csv per model)
  rl/19b_flex8dof_eval100_relief3236.csv   the original 9 models at 323.6 bar (no pump energy)
  rl/19_flex8dof_eval100_relief3236.csv    pump energy of the 5 models that were not retrained
  rl/15c_flex8dof_pd_new100_relief3236.csv economical PD, variant 'baseline' (with pump energy)

Groups: the w_energy = 0.2 runs are listed by run id (as rl/20_p1_summary.py); every other residual
run, including the retrained ones (logs/retrain_res005_*), used the default w_energy = 0.05.

Usage (repo root):  python tools/rt1_compare.py
Outputs: printed tables, rl/20c_p1_9models_relief3236.csv
"""
import csv
import glob
import os
import sys

import numpy as np

ROOT = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RL = os.path.join(ROOT, "rl")
W02 = {"20261210-205947_16_flex8dof_sac_s0", "20261211-045336_16_flex8dof_sac_s1",
       "20261211-045336_16_flex8dof_sac_s2"}
# the 4 models whose files were lost on the laptop, by (residual, seed)
REPLACED = {("False", "0"): "20261210-124144_16_flex8dof_sac_s0",
            ("False", "2"): "20261210-045557_16_flex8dof_sac_s2",
            ("True", "0"): "20261210-203031_16_flex8dof_sac_s0",
            ("True", "2"): "20261210-162855_16_flex8dof_sac_s2"}
F = ("err_mean_cm", "err_p95_cm", "miss20_pct", "E_mean_kJ", "E_pump_mean_kJ")


def read(path):
    return list(csv.DictReader(open(path)))


def group(r):
    if r["residual"] == "False":
        return "Plain SAC"
    return "Residual SAC, w=0.2" if r["run"] in W02 else "Residual SAC, w=0.05"


def main():
    # one row per model (the Lab 19 eval can write the same row twice): keep the first per run id
    new = list({r["run"]: r for f in sorted(glob.glob(os.path.join(RL, "19_retrain_*.csv")))
                for r in reversed(read(f))}.values())
    if len(new) != 4:
        sys.exit(f"expected 4 retrained models in rl/19_retrain_*.csv, found {len(new)}")
    old = {r["run"]: r for r in read(os.path.join(RL, "19b_flex8dof_eval100_relief3236.csv"))}
    pump = {r["run"]: r for r in read(os.path.join(RL, "19_flex8dof_eval100_relief3236.csv"))}

    print("1) Retrained vs original (same kind and seed, 100 unseen moves, 323.6 bar)")
    print(f"{'model':16s} {'err cm':>13s} {'p95 cm':>13s} {'miss %':>11s} {'E kJ':>13s}  E_pump kJ")
    keys = set()
    for r in sorted(new, key=lambda x: (x["residual"], x["seed"])):
        k = (r["residual"], r["seed"]); keys.add(k)
        o = old[REPLACED[k]]
        name = f"{'res w0.05' if k[0] == 'True' else 'plain'} s{k[1]}"
        cells = [f"{float(o[f]):5.2f} -> {float(r[f]):5.2f}" for f in ("err_mean_cm", "err_p95_cm")]
        cells.append(f"{float(o['miss20_pct']):3.0f} -> {float(r['miss20_pct']):3.0f}")
        cells.append(f"{float(o['E_mean_kJ']):5.1f} -> {float(r['E_mean_kJ']):5.1f}")
        print(f"{name:16s} {cells[0]:>13s} {cells[1]:>13s} {cells[2]:>11s} {cells[3]:>13s}  {float(r['E_pump_mean_kJ']):6.1f}")
    if keys != set(REPLACED):
        sys.exit(f"retrained set {sorted(keys)} does not match the 4 lost models {sorted(REPLACED)}")

    models = list(pump.values()) + new          # 5 kept + 4 retrained = 9
    pd_rows = [r for r in read(os.path.join(RL, "15c_flex8dof_pd_new100_relief3236.csv"))
               if r["variant"] == "baseline"]
    e = np.array([float(r["err_boomtip_cm"]) for r in pd_rows])
    pd = dict(err_mean_cm=e.mean(), err_p95_cm=np.percentile(e, 95), miss20_pct=100*np.mean(e > 20),
              E_mean_kJ=np.mean([float(r["E_mech_kJ"]) for r in pd_rows]),
              E_pump_mean_kJ=np.mean([float(r["E_pump_kJ"]) for r in pd_rows]))

    print("\n2) Final P1 table, 9 SAC models (mean +- std over 3 seeds), 323.6 bar")
    print(f"{'controller':22s} {'n':>2s} {'err cm':>12s} {'p95 cm':>12s} {'miss %':>11s} {'E kJ':>12s} "
          f"{'E_pump kJ':>12s} {'dE vs PD':>8s} {'dEp vs PD':>9s}")
    out = [dict(controller="Economical PD", n=1, **{f"{f}": pd[f] for f in F})]
    print(f"{'Economical PD':22s} {1:2d} {pd['err_mean_cm']:12.2f} {pd['err_p95_cm']:12.2f} {pd['miss20_pct']:11.1f} "
          f"{pd['E_mean_kJ']:12.1f} {pd['E_pump_mean_kJ']:12.1f} {'-':>8s} {'-':>9s}")
    for g in ("Residual SAC, w=0.05", "Residual SAC, w=0.2", "Plain SAC"):
        rs = [r for r in models if group(r) == g]
        a = {f: np.array([float(r[f]) for r in rs]) for f in F}
        s = lambda f, d: f"{a[f].mean():.{d}f}+-{a[f].std(ddof=1):.{d}f}"
        dE = 100*(a["E_mean_kJ"].mean()/pd["E_mean_kJ"] - 1)
        dP = 100*(a["E_pump_mean_kJ"].mean()/pd["E_pump_mean_kJ"] - 1)
        print(f"{g:22s} {len(rs):2d} {s('err_mean_cm', 2):>12s} {s('err_p95_cm', 2):>12s} {s('miss20_pct', 1):>11s} "
              f"{s('E_mean_kJ', 1):>12s} {s('E_pump_mean_kJ', 1):>12s} {dE:+7.1f}% {dP:+8.1f}%")
        row = dict(controller=g, n=len(rs))
        for f in F:
            row[f] = a[f].mean(); row[f + "_std"] = a[f].std(ddof=1)
        row["seeds"] = " ".join(sorted(r["seed"] for r in rs))
        out.append(row)
    path = os.path.join(RL, "20c_p1_9models_relief3236.csv")
    cols = sorted({k for r in out for k in r}, key=lambda k: (k not in ("controller", "n", "seeds"), k))
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cols); w.writeheader(); w.writerows(out)
    print(f"\nwrote {os.path.relpath(path, ROOT)}")


if __name__ == "__main__":
    main()
