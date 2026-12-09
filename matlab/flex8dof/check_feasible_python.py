# Python check of run_08_feasible.m (trapezoidal commands with acceleration limits).
import os, sys, numpy as np
from scipy.integrate import solve_ivp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_forces_python as m
import check_realistic_python as rl   # reuses its limits() and dyn() (prints its own run first)

def trap(t, t0, ang, vmax, amax):
    d = abs(ang); tau = t - t0; ta = vmax/amax
    if d < vmax*ta: ta = np.sqrt(d/amax); vmax = amax*ta; tc = 0
    else: tc = (d - vmax*ta)/vmax
    if tau <= 0: r = 0
    elif tau < ta: r = 0.5*amax*tau**2
    elif tau < ta+tc: r = 0.5*amax*ta**2 + vmax*(tau-ta)
    elif tau < 2*ta+tc: u = 2*ta+tc-tau; r = d - 0.5*amax*u**2
    else: r = d
    return np.sign(ang)*r

p = rl.p; M0 = m.M(p['q0'], p); _, tmax = rl.limits(p['q0'])
a_s = 0.7*tmax[0]/(M0[0, 0]+p['J'][0, 0]); a_b = 0.7*(tmax[1]-p['tau0'][1])/(M0[1, 1]+p['J'][1, 1])
vs = np.deg2rad(9.9*6); vb = np.deg2rad(106.4/3.9)
print(f'\n--- step 6 ---\na_max: swing {np.rad2deg(a_s):.1f} deg/s^2, boom {np.rad2deg(a_b):.1f} deg/s^2')
p['ref'] = lambda t: np.array([trap(t, 3, np.deg2rad(10), vs, a_s), trap(t, 1, np.deg2rad(5), vb, a_b), 0, 0])
x0 = np.concatenate([p['q0'], np.zeros(4), p['th0'], np.zeros(4)])
sol = solve_ivp(lambda t, x: rl.dyn(t, x, p), [0, 6], x0, method='Radau', t_eval=np.arange(0, 6.0001, 0.005), rtol=1e-6, atol=1e-8, max_step=0.01)
out = [m.forces(t, sol.y[:, n], rl.dyn(t, sol.y[:, n], p), p) for n, t in enumerate(sol.t)]
Ps = np.array([o[2] for o in out]); dps = np.array([o[3] for o in out]); Rs = np.array([o[4] for o in out])
print(f'boom pressure {Ps[:,0].min()/1e5:.1f} .. {Ps[:,0].max()/1e5:.1f} bar, swing motor {dps.min()/1e5:.1f} .. {dps.max()/1e5:.1f} bar')
sw = np.rad2deg(sol.y[0]); bm = np.rad2deg(sol.y[1])
print(f'swing max {sw.max():.2f} deg (overshoot {sw.max()-10:.2f} deg), boom max {bm.max():.2f} deg')
print(f'boom-foot |R| max {np.linalg.norm(Rs[:,0],axis=1).max()/1e3:.1f} kN; final swing {sw[-1]:.2f}, boom {bm[-1]:.2f} deg')
