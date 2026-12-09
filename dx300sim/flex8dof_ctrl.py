"""Boom controllers and one-move evaluation on the 8-DOF full upper-body model (dx300sim/flex8dof.py).

The boom actuator torque comes from a discrete controller (zero-order hold, dt = 0.05 s as in the
boom labs); swing, arm and bucket are held by the model's own actuator loops at the start pose.
"""
import math

import numpy as np
from scipy.integrate import solve_ivp

from dx300sim import flex8dof as F
from dx300sim import flex8dof_dyn as fd

ARM_DEG, BUCKET_DEG = -80.0, -60.0          # fixed arm / bucket pose during a boom move (as q0)
PAYLOAD_FULL_KG = 1.27*1800                 # 1.27 m3 (official) x 1800 kg/m3 (ESTIMATED) = 2286 kg


def scenarios(seed, n):
    """(start, target) boom angles [rad], same generator as rl/lab09_common.py (ORIG: seed 7, n 20)."""
    rng = np.random.default_rng(seed)
    return [(rng.uniform(-0.4, 0.9), rng.uniform(-0.3, 0.9)) for _ in range(n)]


def setup(payload_kg=0.0, relief=True):
    p = F.params(relief=relief)
    p['m'] = p['m'].copy(); p['m'][2] += payload_kg
    p['Ic'] = p['m']*p['L']**2/12
    p['P'] = fd.params_vector(p)
    return p


class EconomicalPD:
    """Economical PD of the boom paper (rl/11_points.json: Kp 0.8, Ki 0, Kd 0.8), command law of
    rl/10_sched_real.py: tau = K_REF (Kp e - Kd w) + tau_gravity. Differences here: K_REF = boom
    relief torque at q2 = 0 of THIS model, gravity from the full model with the true payload
    (no estimator), torque applied to the boom actuator instead of the rigid boom."""

    def __init__(self, p, kp=0.8, kd=0.8):
        self.kp, self.kd = kp, kd
        b, r, _, _ = p['cyl'][0]; AA = math.pi/4*b**2
        self.k_ref = p['relief']*AA*abs(F.boom_cyl(0.0, p)[1])

    def __call__(self, x, target, p):
        q, qd = x[:4], x[4:8]
        e = target - q[1]
        return self.k_ref*(self.kp*e - self.kd*qd[1]) + fd.G(q, p['P'])[1]


def run_move(p, ctrl, th_start, target, T=10.0, dt=0.05, fine=0.005):
    """One boom move. Returns the metrics dict and the sampled time history."""
    q0 = np.array([0.0, th_start, math.radians(ARM_DEG), math.radians(BUCKET_DEG)])
    p = dict(p); p['tau0'] = fd.G(q0, p['P'])
    p['th0'] = q0 + np.linalg.solve(F.kvec(q0, p), p['tau0'])
    p['ref'] = lambda t: np.zeros(4)
    x = np.concatenate([q0, np.zeros(4), p['th0'], np.zeros(4)])
    ts, xs = [0.0], [x.copy()]
    u_hold = {'tau': 0.0}

    def tau_fn(t, xx, pp):
        tau = pp['tau0'] + pp['Kp'] @ (pp['th0'] - xx[8:12]) - pp['Kd'] @ xx[12:16]
        tau[1] = u_hold['tau']
        return tau
    p['tau_fn'] = tau_fn
    n = int(round(T/dt))
    for k in range(n):
        u_hold['tau'] = ctrl(x, target, p)
        t0 = k*dt
        sol = solve_ivp(lambda t, xx: F.dyn(t, xx, p), [t0, t0 + dt], x, method='Radau',
                        t_eval=np.linspace(t0, t0 + dt, int(round(dt/fine)) + 1)[1:], rtol=1e-6, atol=1e-8)
        x = sol.y[:, -1].copy()
        ts.extend(sol.t); xs.extend(sol.y.T)
    t = np.array(ts); X = np.array(xs)
    S = []; P = []; R = []
    for tk, xk in zip(t, X):
        s, Fc, pr, _, Rk = F.forces(tk, xk, p)
        S.append(s); P.append(pr); R.append(np.linalg.norm(Rk[0]))
    S = np.array(S); P = np.array(P); R = np.array(R)
    power = np.abs(S[:, 1]*X[:, 5])
    E = float(np.sum(0.5*(power[1:] + power[:-1])*np.diff(t)))
    qt = q0.copy(); qt[1] = target
    tip_err = math.dist(F.tip(X[-1, :4], p), F.tip(qt, p))
    m = dict(err_boomtip_cm=abs(target - X[-1, 1])*p['L'][0]*100, err_buckettip_cm=tip_err*100,
             E_mech_kJ=E/1e3, p_boom_max_bar=P[:, 0].max()/1e5, p_boom_min_bar=P[:, 0].min()/1e5,
             R_boomfoot_max_kN=R.max()/1e3, R_boomfoot_static_kN=R[0]/1e3,
             arm_osc_deg=math.degrees(np.abs(X[:, 2] - q0[2]).max()),
             bucket_osc_deg=math.degrees(np.abs(X[:, 3] - q0[3]).max()))
    return m, (t, X)
