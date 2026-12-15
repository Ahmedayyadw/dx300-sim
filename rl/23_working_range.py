"""Lab 23: working range of the model vs the official DX300LCA working range, and the 3-D envelope.

Model: boom range from the official boom cylinder (closed 2.000 m DX300LCA spec sheet, stroke 1.440 m) on
the DX300 boom pins; arm / bucket joint limits, boom foot pin: Shahna et al. 2026 (Preprints.org 202610.1019,
DX300LC-5, same 6.245 m boom / 3.1 m arm); bucket pin -> tooth 1.60 m (L[2]). Nothing is fitted here.
Official: Dx300.pdf (DX300LCA manual, SP002026 p.12), 3.1 m arm, 1.27 m3 bucket.
Outputs: rl/23_working_range.csv, rl/23_working_range.png (side envelope + 3-D envelope over the swing).
Usage (repo root): python rl/23_working_range.py
"""
import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
from dx300sim import flex8dof as F  # noqa: E402

OFF = {"A max digging reach": 10.745, "B max digging reach (ground)": 10.550, "C max digging depth": 7.380,
       "F max digging height": 10.310, "G max bucket-pin height": 8.855, "L min digging reach (ground)": 0.625}
BOOM_CLOSED_M = 2.000          # DX300LCA spec sheet (07-DX300LCA-Specsheet); model dynamics use 2.010 (DX300LC-5)


def poses(p, n=81):
    QB = np.radians(np.arange(-90, 90.01, 0.05))
    lb = np.array([F.boom_cyl(t, p)[0] for t in QB]); ok = (lb >= BOOM_CLOSED_M) & (lb <= BOOM_CLOSED_M + p['cyl'][0, 2])
    q2, q3, q4 = np.meshgrid(np.linspace(QB[ok].min(), QB[ok].max(), n), np.radians(np.linspace(*p['q3_lim_deg'], n)),
                             np.radians(np.linspace(*p['q4_lim_deg'], n)), indexing='ij')
    L = p['L']
    px = p['r0'] + L[0]*np.cos(q2) + L[1]*np.cos(q2 + q3); pz = p['z0'] + L[0]*np.sin(q2) + L[1]*np.sin(q2 + q3)
    tx = px + L[2]*np.cos(q2 + q3 + q4); tz = pz + L[2]*np.sin(q2 + q3 + q4)
    return px, pz, tx, tz, np.degrees([QB[ok].min(), QB[ok].max()])


def main():
    p = F.params()
    px, pz, tx, tz, boom = poses(p)
    gnd = np.abs(tz) < 0.05
    mod = {"A max digging reach": tx.max(), "B max digging reach (ground)": tx[gnd].max(), "C max digging depth": -tz.min(),
           "F max digging height": tz.max(), "G max bucket-pin height": pz.max(), "L min digging reach (ground)": tx[gnd].min()}
    rows = [dict(dimension=k, official_m=v, model_m=round(float(mod[k]), 3), error_pct=round(100*(mod[k] - v)/v, 2))
            for k, v in OFF.items()]
    with open(os.path.join(HERE, "23_working_range.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    print(f"boom range {boom[0]:.1f}..{boom[1]:.1f} deg, arm {p['q3_lim_deg']}, bucket {p['q4_lim_deg']}, "
          f"r0 {p['r0']}, z0 {p['z0']}, bucket {p['L'][2]} m")
    for r in rows:
        print(f"{r['dimension']:30s} official {r['official_m']:6.3f}  model {r['model_m']:6.3f}  {r['error_pct']:+6.2f} %")

    # side envelope: outer boundary of the reachable tip points (radius, height) on a fine grid
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    pts = np.column_stack([tx.ravel(), tz.ravel()])
    hb = 0.10; H, xe, ze = np.histogram2d(pts[:, 0], pts[:, 1], bins=[np.arange(-2, 12.5, hb), np.arange(-9, 12.5, hb)])
    reach = H.T > 0
    plt.rcParams.update({"font.size": 8, "font.family": "serif"})
    fig = plt.figure(figsize=(7.2, 3.2))
    a1 = fig.add_subplot(1, 2, 1)
    a1.contourf(0.5*(xe[1:] + xe[:-1]), 0.5*(ze[1:] + ze[:-1]), reach, levels=[0.5, 1.5], colors=["#cfe0f7"])
    a1.contour(0.5*(xe[1:] + xe[:-1]), 0.5*(ze[1:] + ze[:-1]), reach, levels=[0.5], colors=["#257de0"], linewidths=1.2)
    a1.axhline(0, color="#7a5c3a", lw=1.0); a1.plot([p['r0']], [p['z0']], "ko", ms=3)
    a1.plot([OFF["B max digging reach (ground)"]], [0], "v", color="#d03030", ms=5)
    a1.plot([0], [-OFF["C max digging depth"]], "_", color="#d03030", ms=12, mew=2)
    a1.plot([0], [OFF["F max digging height"]], "_", color="#d03030", ms=12, mew=2)
    a1.set_aspect("equal"); a1.set_xlabel("Radius from swing axis [m]"); a1.set_ylabel("Height above ground [m]")
    a1.set_title("Side envelope (red marks: DX300LCA brochure)", fontsize=8)
    for s in ("top", "right"):
        a1.spines[s].set_visible(False)
    # 3-D envelope: the outer side boundary revolved over the swing (excavator swings 360 deg)
    cs = a1.contour(0.5*(xe[1:] + xe[:-1]), 0.5*(ze[1:] + ze[:-1]), reach, levels=[0.5], alpha=0)
    seg = max(cs.allsegs[0], key=len)
    a2 = fig.add_subplot(1, 2, 2, projection="3d")
    ps = np.radians(np.linspace(0, 360, 73))
    R, P = np.meshgrid(seg[:, 0], ps); Z = np.tile(seg[:, 1], (len(ps), 1))
    a2.plot_surface(R*np.cos(P), R*np.sin(P), Z, color="#257de0", alpha=0.25, linewidth=0)
    a2.plot(seg[:, 0], 0*seg[:, 0], seg[:, 1], color="#257de0", lw=1.2)
    a2.set_xlabel("x [m]"); a2.set_ylabel("y [m]"); a2.set_zlabel("z [m]"); a2.set_title("3-D working envelope", fontsize=8)
    a2.view_init(18, -60); a2.set_box_aspect((1, 1, 0.8))
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "23_working_range.png"), dpi=200)


if __name__ == "__main__":
    main()
