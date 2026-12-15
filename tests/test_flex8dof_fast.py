"""Fast model (dx300sim/flex8dof.py) reproduces the MATLAB-verified step-6 run."""
import math
import time

import numpy as np
from scipy.integrate import solve_ivp

from dx300sim import flex8dof as F
from dx300sim import flex8dof_dyn as fd


def run_step6():
    p = F.params(relief=True, foot=(0.60, 2.00))   # MATLAB run_08 reference: old boom-foot placeholder
    p['arm_bucket_pins'] = False                    # MATLAB run_08 has no arm/bucket pins
    p['relief'] = 330e5                                         # run_08 reference values use 330 bar
    M0 = fd.M(p['q0'], p['P']); _, tmax = F.relief_limits(p['q0'], p)
    a_s = 0.7*tmax[0]/(M0[0, 0] + p['J'][0, 0]); a_b = 0.7*(tmax[1] - p['tau0'][1])/(M0[1, 1] + p['J'][1, 1])
    vs, vb = math.radians(9.9*6), math.radians(106.4/3.9)
    p['ref'] = lambda t: np.array([F.trapref(t, 3, math.radians(10), vs, a_s),
                                   F.trapref(t, 1, math.radians(5), vb, a_b), 0, 0])
    x0 = np.concatenate([p['q0'], np.zeros(4), p['th0'], np.zeros(4)])
    t0 = time.perf_counter()
    sol = solve_ivp(lambda t, x: F.dyn(t, x, p), [0, 6], x0, method='Radau',
                    t_eval=np.arange(0, 6.0001, 0.005), rtol=1e-6, atol=1e-8, max_step=0.01)
    return p, sol, time.perf_counter() - t0, a_s, a_b


def test_step6_matches_matlab():
    p, sol, wall, a_s, a_b = run_step6()
    print(f'\nstep-6 run: {wall:.1f} s wall time')
    assert abs(math.degrees(a_s) - 21.4) < 0.05 and abs(math.degrees(a_b) - 177.7) < 0.05
    sw, bm = np.degrees(sol.y[0]), np.degrees(sol.y[1])
    assert abs(sw.max() - 10.01) < 0.01          # MATLAB: swing max 10.01 deg
    assert abs(bm.max() - 35.31) < 0.01          # MATLAB: boom max 35.31 deg
    assert abs(sw[-1] - 10.00) < 0.01 and abs(bm[-1] - 35.01) < 0.01
