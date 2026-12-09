# Python check of run_07_realistic.m (ramped commands + relief limits).
# Run: python3 matlab/flex8dof/check_realistic_python.py   (needs numpy, scipy)
import os, sys, numpy as np
from scipy.integrate import solve_ivp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_forces_python as m

p = m.params(); p['relief'] = 330e5; p['relief_swing'] = 275e5
wb = np.deg2rad(106.4/3.9); ws = np.deg2rad(9.9*6)
ramp = lambda t, t0, ang, w: np.sign(ang)*min(max(t-t0, 0)*w, abs(ang))
p['ref'] = lambda t: np.array([ramp(t, 3, np.deg2rad(10), ws), ramp(t, 1, np.deg2rad(5), wb), 0, 0])

def limits(q):
    arms = [m.boom_arm(q[1], p), p['cyl'][1, 3], p['cyl'][2, 3]]
    tmax = np.zeros(4); tmin = np.zeros(4)
    tmax[0] = p['relief_swing']*p['Dm']*p['ig']; tmin[0] = -tmax[0]
    for i in range(3):
        b, r, _, _ = p['cyl'][i]; AA = np.pi/4*b**2; AB = AA-np.pi/4*r**2
        tmax[i+1] = p['relief']*AA*abs(arms[i]); tmin[i+1] = -p['relief']*AB*abs(arms[i])
    return tmin, tmax

def dyn(t, x, p):
    q, qd, th, thd = x[:4], x[4:8], x[8:12], x[12:]
    s = m.kvec(q, p)@(th-q) + p['D']@(thd-qd)
    tau = p['tau0'] + p['Kp']@(p['th0']+p['ref'](t)-th) - p['Kd']@thd
    tmin, tmax = limits(q); tau = np.clip(tau, tmin, tmax)
    qdd = np.linalg.solve(m.M(q, p), s - m.h(q, qd, p) - m.G(q, p))
    thdd = np.linalg.solve(p['J'], tau - p['B']@thd - s)
    return np.concatenate([qd, qdd, thd, thdd])

tmin, tmax = limits(p['q0'])
print('Relief torque limits at q0 [kN m]: swing %.1f, boom %.1f/%.1f, arm %.1f/%.1f, bucket %.1f/%.1f' %
      (tmax[0]/1e3, tmax[1]/1e3, tmin[1]/1e3, tmax[2]/1e3, tmin[2]/1e3, tmax[3]/1e3, tmin[3]/1e3))
x0 = np.concatenate([p['q0'], np.zeros(4), p['th0'], np.zeros(4)])
sol = solve_ivp(lambda t, x: dyn(t, x, p), [0, 6], x0, method='Radau', t_eval=np.arange(0, 6.0001, 0.005),
                rtol=1e-6, atol=1e-8, max_step=0.01)
m.dyn = dyn   # forces() uses m.dyn for qdd? it calls dyn passed in below
out = [m.forces(t, sol.y[:, n], dyn(t, sol.y[:, n], p), p) for n, t in enumerate(sol.t)]
Fs = np.array([o[1] for o in out]); Ps = np.array([o[2] for o in out]); dps = np.array([o[3] for o in out]); Rs = np.array([o[4] for o in out])
for i, nm in enumerate(['boom', 'arm', 'bucket']):
    print(f'{nm:6s} force {Fs[:,i].min()/1e3:7.1f} .. {Fs[:,i].max()/1e3:7.1f} kN, pressure {Ps[:,i].min()/1e5:6.1f} .. {Ps[:,i].max()/1e5:6.1f} bar')
print(f'swing motor dp {dps.min()/1e5:.1f} .. {dps.max()/1e5:.1f} bar')
for j, nm in enumerate(['boom foot', 'boom-arm', 'arm-bucket']):
    print(f'{nm:10s} |R| max {np.linalg.norm(Rs[:,j],axis=1).max()/1e3:.1f} kN')
print(f'final boom {np.rad2deg(sol.y[1,-1]):.2f} deg, swing {np.rad2deg(sol.y[0,-1]):.2f} deg')
