"""Fast Python model of the DX300 8-DOF flexible-joint upper body (swing, boom, arm, bucket).

Same equations and parameters as matlab/flex8dof (dx300_params.m, kvec.m, dyn_flex.m,
relief_limits.m, trapref.m), with the closed-form M, G, h of flex8dof_dyn.py.
Checked against the verified numerical port in tests/test_flex8dof_*.py.
State x = [q(4), qd(4), th(4), thd(4)]; q = link angles, th = actuator angles.
"""
import math

import numpy as np

from dx300sim import flex8dof_dyn as fd


def params(relief=True):
    """Parameter dict, values and sources as matlab/flex8dof/dx300_params.m."""
    p = dict(g=9.81, r0=0.60, z0=2.00, I1=6.0e4, beta=1.5e9, Vh=0.003)
    p['L'] = np.array([6.245, 3.10, 1.60]); p['lc'] = np.array([2.90, 1.30, 0.70])
    p['m'] = np.array([2330., 1050., 1120.]); p['Ic'] = p['m']*p['L']**2/12
    p['cyl'] = np.array([[0.140*2**.5, 0.095*2**.5, 1.440, 0.80],
                         [0.150, 0.105, 1.755, 0.70],
                         [0.140, 0.090, 1.150, 0.50]])
    k = np.zeros(4)
    for i in range(3):
        b, r, s, a = p['cyl'][i]; AA = math.pi/4*b**2; AB = AA - math.pi/4*r**2
        k[i+1] = p['beta']*(AA**2/(AA*s/2 + p['Vh']) + AB**2/(AB*s/2 + p['Vh']))*a**2
    p['Dm'] = 194.5e-6/(2*math.pi); p['ig'] = 1280/9.9
    k[0] = 2*p['beta']*p['Dm']**2/0.002*p['ig']**2
    p['k'] = k; p['K'] = np.diag(k)
    p['J'] = np.diag([0.05*p['ig']**2, 2*150*0.8**2, 150*0.7**2, 100*0.5**2])
    p['B'] = np.diag([2e3, 5e3, 3e3, 1e3])
    p['thref'] = math.atan2(-0.682, 6.208); p['Bpin'] = np.array([0.571, -0.695])
    p['Cref'] = np.array([2.629, 0.850]); p['Lclosed'] = 2.010
    p['relief'] = 330e5; p['relief_swing'] = 275e5; p['sat'] = relief
    p['P'] = fd.params_vector(p)
    p['q0'] = np.deg2rad([0, 30, -80, -60.])
    p['tau0'] = fd.G(p['q0'], p['P'])
    p['th0'] = p['q0'] + np.linalg.solve(kvec(p['q0'], p), p['tau0'])
    M0 = fd.M(p['q0'], p['P'])
    p['D'] = np.diag(2*0.05*np.sqrt(k*np.diag(M0)))
    p['Kp'] = 0.5*p['K']
    p['Kd'] = np.diag(2*0.9*np.sqrt(np.diag(p['Kp'])*(np.diag(p['J']) + np.diag(M0))))
    p['ref'] = lambda t: np.zeros(4)
    return p


def boom_cyl(t, p):
    """Boom cylinder length L(q2) and moment arm dL/dq2 (closed form)."""
    a = t - p['thref']; c, s = math.cos(a), math.sin(a)
    cx, cy = p['Cref']; bx, by = p['Bpin']
    dx, dy = c*cx - s*cy - bx, s*cx + c*cy - by
    L = math.hypot(dx, dy)
    dL = (dx*(-s*cx - c*cy) + dy*(c*cx - s*cy))/L
    return L, dL


def kvec(q, p):
    k = p['k'].copy(); b, r, s, _ = p['cyl'][0]; AA = math.pi/4*b**2; AB = AA - math.pi/4*r**2
    L, arm = boom_cyl(q[1], p)
    x = min(max(L - p['Lclosed'], 0.0), s)
    k[1] = p['beta']*(AA**2/(AA*x + p['Vh']) + AB**2/(AB*(s - x) + p['Vh']))*arm**2
    return np.diag(k)


def relief_limits(q, p):
    arms = (abs(boom_cyl(q[1], p)[1]), p['cyl'][1, 3], p['cyl'][2, 3])
    tmax = np.empty(4); tmin = np.empty(4)
    tmax[0] = p['relief_swing']*p['Dm']*p['ig']; tmin[0] = -tmax[0]
    for i in range(3):
        b, r, _, _ = p['cyl'][i]; AA = math.pi/4*b**2; AB = AA - math.pi/4*r**2
        tmax[i+1] = p['relief']*AA*arms[i]; tmin[i+1] = -p['relief']*AB*arms[i]
    return tmin, tmax


def actuator_torque(t, x, p):
    """Default actuator position loop (dyn_flex.m); a controller can replace it via p['tau_fn']."""
    th, thd = x[8:12], x[12:16]
    if 'tau_fn' in p:
        tau = p['tau_fn'](t, x, p)
    else:
        tau = p['tau0'] + p['Kp'] @ (p['th0'] + p['ref'](t) - th) - p['Kd'] @ thd
    if p['sat']:
        tmin, tmax = relief_limits(x[:4], p); tau = np.clip(tau, tmin, tmax)
    return tau


def dyn(t, x, p):
    q, qd, th, thd = x[:4], x[4:8], x[8:12], x[12:16]
    s = kvec(q, p) @ (th - q) + p['D'] @ (thd - qd)
    tau = actuator_torque(t, x, p)
    qdd = np.linalg.solve(fd.M(q, p['P']), s - fd.h(q, qd, p['P']) - fd.G(q, p['P']))
    thdd = (tau - p['B'] @ thd - s)/np.diag(p['J'])
    return np.concatenate([qd, qdd, thd, thdd])


def trapref(t, t0, ang, vmax, amax):
    d = abs(ang); tau = t - t0; ta = vmax/amax
    if d < vmax*ta:
        ta = math.sqrt(d/amax); vmax = amax*ta; tc = 0.0
    else:
        tc = (d - vmax*ta)/vmax
    if tau <= 0: r = 0.0
    elif tau < ta: r = 0.5*amax*tau**2
    elif tau < ta + tc: r = 0.5*amax*ta**2 + vmax*(tau - ta)
    elif tau < 2*ta + tc: u = 2*ta + tc - tau; r = d - 0.5*amax*u**2
    else: r = d
    return math.copysign(r, ang)
