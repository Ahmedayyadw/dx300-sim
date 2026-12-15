"""Lab L23: identify the placeholder geometry from the official DX300LCA working range.

Unknowns (placeholders until the dealer data arrives): arm and bucket cylinder closed lengths (they set
the arm / bucket joint limits through the real cylinder geometry of flex8dof.arm_cyl / bucket_cyl and the
official strokes 1.755 / 1.150 m), boom-foot pin radius r0 and height z0, bucket pin-to-tip length.
Targets (Dx300.pdf, SP002026 p.12, 3.1 m arm, 1.27 m3 bucket): A max reach, B reach at ground,
C max depth, F max digging height, G max bucket-pin height.
Independent checks (not fitted): D max loading height (7.240 m, teeth straight down), L min digging reach at ground (0.625 m).
Usage: python tools/l23_identify.py
"""
import math
import os
import sys

import numpy as np
from scipy.optimize import minimize

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from dx300sim import flex8dof as F  # noqa: E402

p = F.params(); g = p['pins_ab']; L01 = p['L'][:2]
OFF = dict(A=10.745, B=10.550, C=7.380, F=10.310, G=8.855)
CHECK = dict(D=7.240, L=0.625)
# boom range from the official boom cylinder (closed 2.010 m, stroke 1.440 m), unchanged
QB = np.radians(np.arange(-90, 90.01, 0.1))
lb = np.array([F.boom_cyl(t, p)[0] for t in QB]); okb = (lb >= p['Lclosed']) & (lb <= p['Lclosed'] + p['cyl'][0, 2])
Q2 = np.linspace(QB[okb].min(), QB[okb].max(), 41)
# cylinder length over a wide angle range, computed once (depends on the pins only)
Q3a = g['q3_ref'] + np.radians(np.arange(-85, 85.01, 0.25)); L3a = np.array([F.arm_cyl(q, p)[0] for q in Q3a])
Q4a = g['q4_ref'] + np.radians(np.arange(-85, 85.01, 0.25)); L4a = np.array([F.bucket_cyl(q, p)[0] for q in Q4a])


def limits(Qa, La, closed, stroke):
    ok = (La >= closed) & (La <= closed + stroke)
    return (Qa[ok].min(), Qa[ok].max()) if ok.any() else None


def envelope(x, n=41):
    L3c, L4c, r0, z0, Lb = x
    a = limits(Q3a, L3a, L3c, p['cyl'][1, 2]); b = limits(Q4a, L4a, L4c, p['cyl'][2, 2])
    if a is None or b is None:
        return None
    q2, q3, q4 = np.meshgrid(Q2, np.linspace(*a, n), np.linspace(*b, n), indexing='ij')
    px = r0 + L01[0]*np.cos(q2) + L01[1]*np.cos(q2 + q3); pz = z0 + L01[0]*np.sin(q2) + L01[1]*np.sin(q2 + q3)
    tx = px + Lb*np.cos(q2 + q3 + q4); tz = pz + Lb*np.sin(q2 + q3 + q4)
    gnd = np.abs(tz) < 0.08
    # loading height (check only): highest tip with the teeth pointing straight down (bucket dumped)
    down = np.abs(np.degrees(q2 + q3 + q4) + 90.0) < 5.0
    D = tz[down].max() if down.any() else 0.0
    return dict(A=tx.max(), B=tx[gnd].max() if gnd.any() else 0.0, C=-tz.min(), D=D, F=tz.max(), G=pz.max(),
                L=tx[gnd].min() if gnd.any() else 0.0, arm_deg=np.degrees(a), bucket_deg=np.degrees(b))


def cost(x):
    e = envelope(x, n=25)
    return 1e3 if e is None else sum(((e[k] - OFF[k])/OFF[k])**2 for k in OFF)


x0 = [g['L3_closed'], g['L4_closed'], p['r0'], p['z0'], p['L'][2]]
# physical bounds: closed length between 1.0x and 1.6x the stroke-free span seen in the pins, boom foot
# 0-0.8 m from the swing axis and 1.6-2.3 m above ground, bucket 1.3-1.8 m (typical 30 t machines)
BOUNDS = [(L3a.min(), L3a.max() - p['cyl'][1, 2]), (L4a.min(), L4a.max() - p['cyl'][2, 2]),
          (0.0, 0.8), (1.6, 2.3), (1.3, 1.8)]
best = min((minimize(cost, np.clip(np.array(x0)*s, [b[0] for b in BOUNDS], [b[1] for b in BOUNDS]), method='Powell',
                     bounds=BOUNDS, options=dict(maxiter=4000, xtol=1e-4, ftol=1e-10))
            for s in (1.0, 0.97, 1.03)), key=lambda r: r.fun)
e = envelope(best.x, n=61)
print("placeholder start: L3c %.3f L4c %.3f r0 %.3f z0 %.3f Lb %.3f" % tuple(x0))
print("identified       : L3c %.3f L4c %.3f r0 %.3f z0 %.3f Lb %.3f" % tuple(best.x))
print("arm limits %.1f..%.1f deg, bucket limits %.1f..%.1f deg" % (*e['arm_deg'], *e['bucket_deg']))
for k in list(OFF) + list(CHECK):
    ref = OFF.get(k, CHECK.get(k)); tag = "fit  " if k in OFF else "CHECK"
    print(f"{tag} {k}: official {ref:6.3f} m  model {e[k]:6.3f} m  error {100*(e[k]-ref)/ref:+6.2f} %")
