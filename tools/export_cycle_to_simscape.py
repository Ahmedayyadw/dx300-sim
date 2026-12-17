"""3D-4: convert a Python 8-DOF cycle (rl/25_cycle_<tag>.npz) into Simscape Excavator_Motion inputs.

Cylinder extension = pin-to-pin length - closed length of the MathWorks cylinder model. The closed lengths
were identified from a logged Excavator_Motion run on the DX300 v3 pins (rl/3d4_motion_log_mathworks_cycle.csv):
boom 1.9251 m (8 mm RMS), arm 3.1596 m and bucket 2.0410 m (0.03 deg RMS). Pins: sheet 'DX300 v3'.
Usage: python3 tools/export_cycle_to_simscape.py none   -> rl/3d4_cycle_none.csv
"""
import csv, math, os, sys
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT)
from dx300sim import flex8dof as F

CLOSED = dict(boom=1.9251, stick=3.1596, bucket=2.0410)          # m, identified (see docstring)
# With dx300_set_pins.m the Simscape joints sit on the DX300 v3 pins in the pin-sheet pose, so the
# extension reference is the pin distance in that pose (computed below): use --dx300
DX300_GEOM = '--dx300' in sys.argv
STROKE_MODEL = dict(boom=1.450, stick=1.500, bucket=1.000)        # m, strokes set in Excavator_Init_Params.m
V3 = dict(B2=(1.8050, 4.1269), B3=(5.7103, 3.2293), C1=(5.6642, 4.2641), C2=(6.4528, 3.6418),
          C3=(7.3197, 1.4978), C4=(7.6780, 0.8338), E1=(8.1048, 1.9439), D1=(8.2290, 1.2392))


def main(tag):
    src = f"3d4_{tag}.npz" if tag.startswith("py_") else f"25_cycle_{tag}.npz"
    z = np.load(os.path.join(ROOT, "rl", src))
    p = F.params(bucket_L=1.802); p['pins_ab'] = dict(p['pins_ab'], **V3)
    closed = dict(CLOSED)
    if DX300_GEOM:
        A2 = np.array([0.571, 0.005]); B1 = np.array([1.8461, 2.7558]); g = {k: np.array(v) for k, v in V3.items()}
        closed = dict(boom=float(np.linalg.norm(B1 - A2)), stick=float(np.linalg.norm(g['C1'] - g['B2'])),
                      bucket=F.bucket_cyl(p['pins_ab']['q4_ref'], p)[0])
        print("assembly-pose lengths (DX300 geometry):", {k: round(v, 4) for k, v in closed.items()})
        STROKE_MODEL.update(boom=9.0, stick=9.0, bucket=9.0)   # no joint limits in the slide joints
    t, q = z['t'], z['q']
    ext = dict(boom=np.array([F.boom_cyl(a, p)[0] for a in q[:, 1]]) - closed['boom'],
               stick=np.array([F.arm_cyl(a, p)[0] for a in q[:, 2]]) - closed['stick'],
               bucket=np.array([F.bucket_cyl(a, p)[0] for a in q[:, 3]]) - closed['bucket'])
    for k, v in ext.items():
        over = v.max() - STROKE_MODEL[k]
        if 0 < over < 0.010:   # within the 8 mm boom calibration error: clip 1 mm inside the end stop
            print(f"{k}: {over*1e3:.1f} mm past the model stroke (inside calibration error), clipped")
            ext[k] = v = np.minimum(v, STROKE_MODEL[k] - 0.001)
        flag = "OK" if (v.min() >= 0 and v.max() <= STROKE_MODEL[k]) else "OUTSIDE model stroke"
        print(f"{k:6s} extension {v.min()*1e3:7.1f} .. {v.max()*1e3:7.1f} mm (stroke {STROKE_MODEL[k]*1e3:.0f}) {flag}")
    # soil load (Lab 25 log, one entry per 0.05 s control step from the dig start t = 0), moved from the tip to the
    # bucket centre of mass (lc 0.70 m on the pivot -> tip line) where the Simscape External Force and Torque acts:
    # force = tip soil force + soil weight m_s g (Python carries the soil as bucket mass), torque = (tip - com) x F_tip
    soil = np.zeros((len(t), 3))
    if 'Fr' in z.files:
        n = len(z['Fr']); k = np.minimum((t/0.05).astype(int), n - 1); act = t < n*0.05
        tip = np.c_[z['tip_r'], z['tip_z']]; piv = np.c_[z['piv_r'], z['piv_z']]
        u = (tip - piv)/np.linalg.norm(tip - piv, axis=1)[:, None]; com = piv + 0.70*u; dl = tip - com
        Fy = z['Fr']; Fz = z['Fz'] - z['m_s']*9.81; Tx = dl[:, 0]*z['Fz'] - dl[:, 1]*z['Fr']
        soil[act] = np.c_[Fy, Fz, Tx][k[act]]/1e3
        print(f"soil: {n} steps, peak |F| {np.max(np.hypot(Fy, z['Fz']))/1e3:.1f} kN, peak |T| {np.max(abs(Tx))/1e3:.1f} kN m, soil {z['m_s'][-1]:.0f} kg")
    out = os.path.join(ROOT, "rl", f"3d4_cycle_{tag}{'_dx300geom' if DX300_GEOM else ''}.csv")
    with open(out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "swing_deg", "boom_ext_mm", "stick_ext_mm", "bucket_ext_mm",
                    "py_p_boom_bar", "py_p_arm_bar", "py_p_bucket_bar", "py_p_swing_bar", "soil_Fy_kN", "soil_Fz_kN", "soil_Tx_kNm"])
        for i in range(len(t)):
            w.writerow([f"{t[i]:.4f}", f"{math.degrees(q[i, 0]):.4f}", *(f"{ext[k][i]*1e3:.3f}" for k in ("boom", "stick", "bucket")),
                        *(f"{v:.2f}" for v in z['pressure_bar'][i]), *(f"{v:.4f}" for v in soil[i])])
    print("wrote", out)


if __name__ == "__main__":
    main(next((a for a in sys.argv[1:] if not a.startswith("--")), "none"))
