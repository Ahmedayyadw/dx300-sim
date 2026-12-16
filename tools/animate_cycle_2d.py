"""Side-view animation of the DX300 front on a Python cycle, drawn from the DX300 v3 pins (3D item 5).

Every link is drawn from its pins (boom A1 B1 B2 B3, arm B3 C1 C2 C3 C4, bucket C4 D1 tip, rocker C3 E1, link E1 D1),
rotated by the model angles of rl/25_cycle_<tag>.npz; the four-bar point E is solved each frame. Swing is shown as a
number only (side view). Usage: python3 tools/animate_cycle_2d.py sand_stiffdig  -> rl/anim_<tag>.mp4
"""
import math, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

S = {k: np.array(v) for k, v in dict(A1=(0, 0.7), A2=(0.571, 0.005), B1=(1.8461, 2.7558), B2=(1.8050, 4.1269),
     B3=(5.7103, 3.2293), C1=(5.6642, 4.2641), C2=(6.4528, 3.6418), C3=(7.3197, 1.4978), C4=(7.6780, 0.8338),
     E1=(8.1048, 1.9439), D1=(8.2290, 1.2392)).items()}
REF = dict(q2=math.radians(23.89), q3=math.radians(-74.49), q4=math.radians(-16.92))   # pin-sheet pose
R0, Z0 = 0.120, 1.85                                                                 # boom foot (Python r0, z0)
TIP_L = 1.802


def rot(a, v):
    c, s = math.cos(a), math.sin(a); return np.array([c*v[0] - s*v[1], s*v[0] + c*v[1]])


def pose(q):
    d2, d3, d4 = q[1] - REF['q2'], q[2] - REF['q3'], q[3] - REF['q4']
    off = np.array([R0, Z0]) - S['A1']
    P = {k: S[k] + off for k in ('A1', 'A2')}
    for k in ('B1', 'B2', 'B3'):
        P[k] = P['A1'] + rot(d2, S[k] - S['A1'])
    for k in ('C1', 'C2', 'C3', 'C4'):
        P[k] = P['B3'] + rot(d2 + d3, S[k] - S['B3'])
    P['D1'] = P['C4'] + rot(d2 + d3 + d4, S['D1'] - S['C4'])
    a = q[1] + q[2] + q[3]; P['TIP'] = P['C4'] + TIP_L*np.array([math.cos(a), math.sin(a)])
    l1, l2 = np.linalg.norm(S['E1'] - S['C3']), np.linalg.norm(S['E1'] - S['D1'])
    v = P['D1'] - P['C3']; dd = np.linalg.norm(v); aa = (l1**2 - l2**2 + dd**2)/(2*dd); h = math.sqrt(max(l1**2 - aa**2, 0))
    m = P['C3'] + aa*v/dd; n = np.array([-v[1], v[0]])/dd
    guess = P['B3'] + rot(d2 + d3, S['E1'] - S['B3'])
    P['E1'] = min((m + h*n, m - h*n), key=lambda c: np.linalg.norm(c - guess))
    return P


def main(tag):
    z = np.load(os.path.join(ROOT, "rl", f"25_cycle_{tag}.npz"))
    t, q = z['t'], z['q']
    idx = np.searchsorted(t, np.arange(0, t[-1], 1/20))          # 20 fps, real time
    trace = np.array([pose(q[i])['TIP'] for i in range(len(t))])
    z_surf = trace[0, 1]          # soil surface = tip height at the start of the dig (dx300sim/bucket_soil.py)
    fig, ax = plt.subplots(figsize=(8, 5), dpi=120)
    out = os.path.join(ROOT, "rl", f"anim_{tag}.mp4")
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
            ax.text(-2.8, 8.4, f"DX300 (pins DX300 v3, bucket {TIP_L} m) - cycle {tag}", fontsize=9)
            ax.text(-2.8, 7.8, f"t = {t[i]:5.1f} s   swing {math.degrees(q[i, 0]):5.1f} deg   tip depth {max(z_surf - P['TIP'][1], 0):4.2f} m", fontsize=9, family="monospace")
            w.grab_frame()
    print("wrote", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "sand_stiffdig")
