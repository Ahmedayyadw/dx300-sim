"""Lab 20: P1 summary - final controller table and energy-vs-accuracy figure (100 unseen moves).

Reads only result files already in the repo (no new simulation):
  rl/15d_flex8dof_pd_pins_new100.csv   economical PD, variant 'baseline' (full bucket)
  rl/19_flex8dof_eval100.csv           SAC models (plain / residual), 100 moves each
  runs/runs.csv                        BC eval (Lab 17, pinned 17_flex8dof_bc_eval row)
The residual energy weight is not stored in the Lab 19 csv, so the w_energy = 0.2 runs are listed
below by run id (trained on the laptop, Dec 10-11). All other residual runs used the default 0.05.

Usage (repo root):  python rl/20_p1_summary.py
       python rl/20_p1_summary.py --pd 15e_flex8dof_pd_relief3236.csv --eval 19b_flex8dof_eval100_relief3236.csv --suffix _relief3236
Outputs: rl/20_p1_summary.csv, rl/20_p1_energy_accuracy.png / .pdf
"""
import csv
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
W02 = {"20261210-205947_16_flex8dof_sac_s0", "20261211-045336_16_flex8dof_sac_s1",
       "20261211-045336_16_flex8dof_sac_s2"}
# colours: categorical slots 1-5 of the dataviz reference palette (validated, light mode);
# identity is also carried by marker shape and a direct label, so it is never colour-only
STYLE = {"Economical PD": ("#257de0", "s"), "Residual SAC, w=0.05": ("#f47230", "o"),
         "Residual SAC, w=0.2": ("#00b894", "D"), "Plain SAC": ("#f2a600", "^"), "BC": ("#ee7fac", "v"),
         "LQR (Q = 3, 1)": ("#8a6dd8", "P"), "ADRC (wc = 1.7)": ("#5f5f5f", "X")}
B1 = {"LQR (Q = 3, 1)": "b1_lqr_new100_variants.csv", "ADRC (wc = 1.7)": "b1_adrc_new100_variants.csv"}


PD_CSV, EVAL_CSV, SUFFIX, WITH_B1 = "15d_flex8dof_pd_pins_new100.csv", "19_flex8dof_eval100.csv", "", False


BC_RUN = "20261215-125146_17_flex8dof_bc_eval_s0"


def select_bc(rows):
    match = [r for r in rows if r["run_id"] == BC_RUN]
    if len(match)!=1:
        raise ValueError("Expected one pinned BC evaluation")
    return match[0]


def groups():
    g = {k: [] for k in STYLE}
    pd = [r for r in csv.DictReader(open(os.path.join(HERE, PD_CSV)))
          if r["variant"] == "baseline"]
    e = np.array([float(r["err_boomtip_cm"]) for r in pd])
    g["Economical PD"].append(dict(err=e.mean(), p95=np.percentile(e, 95), miss=100*np.mean(e > 20),
                                   E=np.mean([float(r["E_mech_kJ"]) for r in pd]), seed="-"))
    for r in csv.DictReader(open(os.path.join(HERE, EVAL_CSV))):
        if r["total_steps"] != "100000":
            continue          # the 80k backup of residual seed 0 is not used
        k = "Plain SAC" if r["residual"] == "False" else (
            "Residual SAC, w=0.2" if float(r.get("w_energy", .2 if r["run"] in W02 else .05)) == .2 else "Residual SAC, w=0.05")
        g[k].append(dict(err=float(r["err_mean_cm"]), p95=float(r["err_p95_cm"]),
                         miss=float(r["miss20_pct"]), E=float(r["E_mean_kJ"]), seed=r["seed"]))
    with open(os.path.join(ROOT, "runs", "runs.csv"), newline="") as log:
        bc = select_bc(csv.DictReader(log))
    m = json.loads(bc["metrics"])
    g["BC"].append(dict(err=m["err_mean_cm"], p95=m["err_p95_cm"], miss=m["miss20_pct"], E=m["E_mean_kJ"],
                        seed="0"))
    for k, f in B1.items():                     # Lab B1 model-based baselines (same 100 moves, full bucket)
        path = os.path.join(HERE, f)
        if not WITH_B1 or not os.path.exists(path):
            del g[k]; continue
        r = [x for x in csv.DictReader(open(path)) if x["variant"] == "baseline"]
        e = np.array([float(x["err_boomtip_cm"]) for x in r])
        g[k].append(dict(err=e.mean(), p95=np.percentile(e, 95), miss=100*np.mean(e > 20),
                         E=np.mean([float(x["E_mech_kJ"]) for x in r]), seed="-"))
    return g


def main():
    g = groups()
    E_pd = g["Economical PD"][0]["E"]
    rows = []
    for k, v in g.items():
        a = {f: np.array([x[f] for x in v]) for f in ("err", "p95", "miss", "E")}
        sd = (lambda x: float(x.std(ddof=1)) if len(x) > 1 else 0.0)
        rows.append(dict(controller=k, n_seeds=len(v), miss_pct=a["miss"].mean(), miss_sd=sd(a["miss"]),
                         err_cm=a["err"].mean(), err_sd=sd(a["err"]), p95_cm=a["p95"].mean(),
                         E_kJ=a["E"].mean(), E_sd=sd(a["E"]), dE_vs_PD_pct=100*(a["E"].mean()/E_pd - 1)))
    with open(os.path.join(HERE, f"20_p1_summary{SUFFIX}.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader()
        w.writerows([{k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()} for r in rows])
    print(f"{'controller':22s} {'n':>2s} {'miss %':>13s} {'err cm':>13s} {'p95 cm':>7s} {'E kJ':>13s} {'dE %':>6s}")
    for r in rows:
        print(f"{r['controller']:22s} {r['n_seeds']:2d} {r['miss_pct']:6.1f} ± {r['miss_sd']:4.1f} "
              f"{r['err_cm']:6.2f} ± {r['err_sd']:4.2f} {r['p95_cm']:7.2f} {r['E_kJ']:6.1f} ± {r['E_sd']:4.1f} "
              f"{r['dE_vs_PD_pct']:+6.1f}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 8, "font.family": "serif"})
    fig, ax = plt.subplots(figsize=(3.5, 2.6))          # IEEE single column
    for k, v in g.items():
        c, mk = STYLE[k]
        E = [x["E"] for x in v]; e = [x["err"] for x in v]
        ax.scatter(E, e, s=22 if len(v) > 1 else 48, marker=mk, color=c, linewidth=0.8, zorder=3,
                   edgecolor="white" if len(v) > 1 else "#1f1f1f", alpha=0.55 if len(v) > 1 else 1.0)
        if len(v) > 1:
            ax.scatter(np.mean(E), np.mean(e), s=48, marker=mk, color=c, edgecolor="#1f1f1f",
                       linewidth=0.8, zorder=4)
    lab = {"Economical PD": (7, -3, "left"), "Residual SAC, w=0.05": (8, -3, "left"),
           "Residual SAC, w=0.2": (8, 6, "left"), "Plain SAC": (-9, -3, "right"), "BC": (8, -3, "left"),
           "LQR (Q = 3, 1)": (-8, -3, "right"), "ADRC (wc = 1.7)": (8, -3, "left")}
    for k, v in g.items():
        dx, dy, ha = lab[k]
        ax.annotate(k, (np.mean([x["E"] for x in v]), np.mean([x["err"] for x in v])),
                    xytext=(dx, dy), textcoords="offset points", fontsize=7, ha=ha, va="center",
                    color="#1f1f1f")
    ax.set_yscale("log")
    from matplotlib.ticker import FixedLocator, FixedFormatter, NullLocator
    ax.yaxis.set_major_locator(FixedLocator([0.2, 0.5, 1, 2, 5, 10, 20]))
    ax.yaxis.set_major_formatter(FixedFormatter(["0.2", "0.5", "1", "2", "5", "10", "20"]))
    ax.yaxis.set_minor_locator(NullLocator())
    ax.set_ylim(0.12, 40)
    ax.set_xlabel("Mechanical energy per move [kJ]")
    ax.set_ylabel("Mean boom-tip error [cm]")
    ax.set_xlim(136, 168)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(axis="y", color="#e6e6e6", lw=0.6, which="major")
    fig.tight_layout(pad=0.3)
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(HERE, f"20_p1_energy_accuracy{SUFFIX}.{ext}"), dpi=300)
    print(f"figure: rl/20_p1_energy_accuracy{SUFFIX}.png / .pdf")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="P1 summary table + figure")
    ap.add_argument("--pd", default=PD_CSV, help="Lab 15 PD csv (variant baseline, 100 moves)")
    ap.add_argument("--eval", default=EVAL_CSV, help="Lab 19 SAC evaluation csv")
    ap.add_argument("--suffix", default="", help="suffix of the output files")
    ap.add_argument("--b1", action="store_true", help="add the Lab B1 LQR / ADRC rows (rl/b1_*_new100_variants.csv)")
    a = ap.parse_args()
    PD_CSV, EVAL_CSV, SUFFIX, WITH_B1 = a.pd, a.eval, a.suffix, a.b1
    main()
