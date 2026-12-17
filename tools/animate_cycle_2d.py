"""Side-view animation of the DX300 front on a Python cycle, drawn from the J1 estimated pins (3D item 5).

Every link is drawn from its pins (boom A1 B1 B2 B3, arm B3 C1 C2 C3 C4, bucket C4 D1 tip, rocker C3 E1, link E1 D1),
rotated by the model angles of rl/25_cycle_<tag>.npz; the four-bar point E is solved each frame. Swing is shown as a
number only (side view). Usage: python3 tools/animate_cycle_2d.py sand_stiffdig  -> rl/anim_<tag>.mp4
"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

sys.path.insert(0, ROOT)
from dx300sim import flex8dof as F
from dx300sim.flex8dof_pins import aligned_pins
from tools.j1_checks import CFG

TIP_L = CFG.bucket_m
PLANT = F.params(bucket_L=TIP_L)


def pose(q):
    pins = aligned_pins(q, PLANT)
    pins["A1"] = pins.pop("A")
    pins["TIP"] = pins.pop("D2")
    return {key: value + [PLANT["r0"], PLANT["z0"]] for key,value in pins.items()}


def main(tag):
    z = np.load(os.path.join(ROOT, "rl", f"25_cycle_{tag}.npz"))
    t, q = z['t'], z['q']
    idx = np.searchsorted(t, np.arange(0, t[-1], 1/20))          # 20 fps, real time
    trace = np.array([pose(q[i])['TIP'] for i in range(len(t))])
    z_surf = trace[0, 1]          # soil surface = tip height at the start of the dig (dx300sim/bucket_soil.py)
    fig, ax = plt.subplots(figsize=(8, 5), dpi=120)
    out = os.path.join(ROOT, "rl", f"anim_aligned_{tag}.mp4")
    w = FFMpegWriter(fps=20, metadata=dict(title=f"DX300 cycle {tag}"))
    with w.saving(fig, out, dpi=120):
        for i in idx:
            P = pose(q[i]); ax.clear()
            ax.fill_between([-4, 3.0], z_surf - 1.5, 0, color="#cdb68a", zorder=0)                 # bench the machine stands on
            ax.fill_between([3.0, 12], z_surf - 1.5, z_surf, color="#d9c7a3", zorder=0)            # dig floor (soil surface)
            ax.plot([-4, 3.0, 3.0, 12], [0, 0, z_surf, z_surf], color="#8a7350", lw=1)
            ax.add_patch(plt.Rectangle((-2.6, 0.9), 3.6, 1.6, color="#f2c230", zorder=1))       # upper structure
            ax.add_patch(plt.Rectangle((-2.4, 0.0), 4.4, 0.9, color="#333333", zorder=1))       # tracks
            ax.plot(*trace[:i+1].T, color="#c0392b", lw=0.8, alpha=0.6)
            def link(pts, c, lw): ax.plot(*np.array([P[k] for k in pts]).T, color=c, lw=lw, solid_capstyle="round", zorder=3)
            link(('A1', 'B1', 'B2', 'B3', 'A1'), "#e0a800", 7); link(('B3', 'C1', 'C2', 'C3', 'C4', 'B3'), "#e0a800", 6)
            link(('C4', 'D1', 'TIP', 'C4'), "#b8860b", 5); link(('C3', 'E1', 'D1'), "#7f8c8d", 3)
            for a_, b_ in (('A2', 'B1'), ('B2', 'C1'), ('C2', 'E1')):
                link((a_, b_), "#2c3e50", 4)
            ax.plot(*np.array([P[k] for k in ('A1', 'A2', 'B1', 'B2', 'B3', 'C1', 'C2', 'C3', 'C4', 'D1', 'E1')]).T, 'o', ms=3, color="#c0392b", zorder=4)
            ax.set_xlim(-3, 11); ax.set_ylim(z_surf - 1.5, 9); ax.set_aspect("equal"); ax.axis("off")
            ax.text(-2.8, 8.4, f"DX300 (pins J1 estimated, bucket {TIP_L} m) - cycle {tag}", fontsize=9)
            ax.text(-2.8, 7.8, f"t = {t[i]:5.1f} s   swing {math.degrees(q[i, 0]):5.1f} deg   tip depth {max(z_surf - P['TIP'][1], 0):4.2f} m", fontsize=9, family="monospace")
            w.grab_frame()
    print("wrote", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "sand_stiffdig")
