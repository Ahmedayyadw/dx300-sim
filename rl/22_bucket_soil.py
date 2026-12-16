"""Lab 22: bucket-soil forces along the dig phase of the Lab 21 cycle, for sand / clay / gravel.

Quasi-static along the reference path (no closed-loop simulation yet; that is Lab 25). Outputs:
  rl/22_bucket_soil_peaks.csv   per soil: depth, fill, peak of every force component, relief use per joint
  rl/22_bucket_soil.png         force components over the dig, per soil, + relief use of the arm
Usage (repo root): python rl/22_bucket_soil.py
"""
import csv
import os
import sys

import numpy as np
from omegaconf import OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path[:0] = [ROOT]
from dx300sim import bucket_soil as B  # noqa: E402
from dx300sim import flex8dof as F  # noqa: E402
from dx300sim import flex8dof_cycle as Y  # noqa: E402

BUCKET_ISO_KN, ARM_ISO_KN = 188.3, 129.5   # DX300LCA / DX300LC-5 ISO 6015 digging forces (design check 3)
COMP = [("F_cut", "cutting (FEE)"), ("F_w", "soil weight"), ("F_in", "soil inertia"),
        ("F_fr", "floor friction"), ("F_pen", "teeth penetration"), ("F_tot", "total")]
COL = ['#257de0', '#f47230', '#00b894', '#f2a600', '#8a6dd8', '#1f1f1f']


def main():
    c = OmegaConf.load(os.path.join(ROOT, "configs/21_flex8dof_cycle.yaml"))
    ref = Y.Reference(OmegaConf.to_container(c.waypoints), c.reference.vmax, c.reference.amax, c.reference.dwell)
    p = F.params(bucket_L=c.plant.get('bucket_L', 1.60))
    res = {s: B.dig_forces(ref, p, s) for s in ("sand", "clay", "gravel")}
    rows = []
    for s, o in res.items():
        r = dict(soil=s, d_max_m=o['d'].max(), fill_m3=o['V_m3'][-1], fill_factor=o['V_m3'][-1]/B.BUCKET_CAPACITY_M3,
                 m_soil_kg=o['m_s'][-1], **{f"{k}_peak_kN": o[k].max()/1e3 for k, _ in COMP},
                 total_vs_bucket_iso=o['F_tot'].max()/1e3/BUCKET_ISO_KN,
                 relief_use_boom=o['use_boom'].max(), relief_use_arm=o['use_arm'].max(), relief_use_bucket=o['use_bkt'].max())
        rows.append({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})
    out = os.path.join(HERE, "22_bucket_soil_peaks.csv")
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    for r in rows:
        print(r)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "font.family": "serif"})
    fig, axs = plt.subplots(2, 3, figsize=(10, 5.6), sharex=True, gridspec_kw={'height_ratios': [2, 1]})
    for j, (s, o) in enumerate(res.items()):
        t = o['t'] - o['t'][0]; ax = axs[0, j]
        for (k, lab), col in zip(COMP, COL):
            ax.plot(t, o[k]/1e3, color=col, lw=1.8 if k == "F_tot" else 1.2, label=lab)
        ax.set_title(s); ax.grid(axis='y', color='#ececec', lw=0.6)
        for sp in ('top', 'right'):
            ax.spines[sp].set_visible(False); axs[1, j].spines[sp].set_visible(False)
        b = axs[1, j]
        for k, lab, col in (("use_boom", "boom", COL[0]), ("use_arm", "arm", COL[1]), ("use_bkt", "bucket", COL[2])):
            b.plot(t, 100*o[k], color=col, lw=1.2, label=lab)
        b.axhline(100, color='#d03030', lw=0.8, ls='--'); b.set_xlabel('Time in dig [s]')
    axs[0, 0].set_ylabel('Force on bucket [kN]'); axs[1, 0].set_ylabel('Relief use [%]')
    axs[0, 0].legend(fontsize=7, frameon=False); axs[1, 0].legend(fontsize=7, frameon=False)
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "22_bucket_soil.png"), dpi=200)


if __name__ == "__main__":
    main()
