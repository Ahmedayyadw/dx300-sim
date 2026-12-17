"""3D-4: Simscape cylinder forces vs Python static forces at the pose the Simscape model actually reached."""
import csv, math, sys, os
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT)
from dx300sim import flex8dof as F, flex8dof_ctrl as C, flex8dof_dyn as fd
V3 = dict(C2=(6.4528, 3.6418), C3=(7.3197, 1.4978), C4=(7.6780, 0.8338), E1=(8.1048, 1.9439), D1=(8.2290, 1.2392))
p = C.setup(bucket_L=1.802); pv = dict(p); pv['pins_ab'] = dict(p['pins_ab'], **V3)
L0b = float(np.linalg.norm(np.array([1.8461, 2.7558]) - np.array([0.571, 0.005]))); L0a = 3.8616
L0k = F.bucket_cyl(p['pins_ab']['q4_ref'], pv)[0]
gr = np.radians(np.arange(-60, 90, 0.02)); Tb = np.array([F.boom_cyl(a, p)[0] for a in gr])
g3 = np.radians(np.arange(-160, -10, 0.02)); Ta = np.array([F.arm_cyl(a, p)[0] for a in g3])
g4 = np.radians(np.arange(-100, 25, 0.02)); Tk = np.array([F.bucket_cyl(a, pv)[0] for a in g4])
inv = lambda T, g, L: np.interp(L, T[np.argsort(T)], g[np.argsort(T)])


def static_at(S, j):
    q = np.array([0, inv(Tb, gr, S['boom_ext_m'][j] + L0b), inv(Ta, g3, S['stick_ext_m'][j] + L0a), inv(Tk, g4, S['bucket_ext_m'][j] + L0k)])
    return fd.G(q, p['P'])[1:]/F.cyl_arms(q, p)/1e3, q


def main(tag, times):
    R = list(csv.DictReader(open(os.path.join(ROOT, "rl", f"3d4_simscape_{tag}.csv"))))
    S = {k: np.array([float(r[k]) for r in R]) for k in R[0]}
    print(f"{tag}: arm / boom(x2) / bucket  [sim, python static at the sim pose, difference] kN")
    for tt in times:
        j = int(np.argmin(abs(S['t'] - tt))); st, q = static_at(S, j)
        sim = np.array([2*S['boom_F_N'][j], S['stick_F_N'][j], -S['bucket_F_N'][j]])/1e3
        print(f" t {tt:5.1f} q {np.degrees(q[1]):6.1f} {np.degrees(q[2]):7.1f} {np.degrees(q[3]):6.1f} | arm {sim[1]:7.1f} {st[1]:7.1f} {sim[1]-st[1]:+7.1f} | boom {sim[0]:7.1f} {st[0]:7.1f} {sim[0]-st[0]:+6.1f} | bkt {sim[2]:6.1f} {st[2]:6.1f} {sim[2]-st[2]:+6.1f}")


if __name__ == "__main__":
    tag = sys.argv[1]; k = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    main(tag, [k*v for v in (0.5, 1, 2, 3, 5, 7, 9, 10.5, 12, 13.5, 14.8)])
