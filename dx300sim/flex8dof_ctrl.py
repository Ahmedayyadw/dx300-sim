"""Boom controllers and one-move evaluation on the 8-DOF full upper-body model (dx300sim/flex8dof.py).

The boom actuator torque comes from a discrete controller (zero-order hold, dt = 0.05 s as in the
boom labs); swing, arm and bucket are held by the model's own actuator loops at the start pose.
"""
import math

import numpy as np
from scipy.integrate import solve_ivp

from dx300sim import flex8dof as F
from dx300sim import flex8dof_dyn as fd
from dx300sim import flex8dof_pump as PU

ARM_DEG, BUCKET_DEG = -80.0, -60.0          # fixed arm / bucket pose during a boom move (as q0)
PAYLOAD_FULL_KG = 1.27*1800                 # 1.27 m3 (official) x 1800 kg/m3 (ESTIMATED) = 2286 kg


def scenarios(seed, n):
    """(start, target) boom angles [rad], same generator as rl/lab09_common.py (ORIG: seed 7, n 20)."""
    rng = np.random.default_rng(seed)
    return [(rng.uniform(-0.4, 0.9), rng.uniform(-0.3, 0.9)) for _ in range(n)]


def setup(payload_kg=0.0, relief=True, boom_losses=False, arm_bucket_pins=True):
    p = F.params(relief=relief); p['boom_losses'] = boom_losses; p['arm_bucket_pins'] = arm_bucket_pins
    p['m'] = p['m'].copy(); p['m'][2] += payload_kg
    p['Ic'] = p['m']*p['L']**2/12
    p['P'] = fd.params_vector(p)
    return p


class EconomicalPD:
    """Economical PD of the boom paper (rl/11_points.json: Kp 0.8, Ki 0, Kd 0.8), command law of
    rl/10_sched_real.py: tau = K_REF (Kp e - Kd w) + tau_gravity. Differences here: K_REF = boom
    relief torque at q2 = 0 of THIS model, gravity from the full model with the true payload
    (no estimator), torque applied to the boom actuator instead of the rigid boom."""

    def __init__(self, p, kp=0.8, kd=0.8, estimator=False, t_f=0.2, dt=0.05, m_bucket=1120.0):
        self.kp, self.kd, self.estimator, self.dt = kp, kd, estimator, dt
        self.alpha = dt/(t_f + dt); self.m_bucket = m_bucket
        b, r, _, _ = p['cyl'][0]; AA = math.pi/4*b**2
        self.k_ref = p['relief']*AA*abs(F.boom_cyl(0.0, p)[1])
        self.reset()

    def reset(self):
        self.m_hat = PAYLOAD_FULL_KG; self.prev = None   # starts at the full bucket, as rl/10_sched_real.py

    def _P(self, p, payload):
        m = p['m'].copy(); m[2] = self.m_bucket + payload
        return fd.params_vector(dict(p, m=m, Ic=m*p['L']**2/12))

    def __call__(self, x, target, p):
        q, qd = x[:4], x[4:8]
        e = target - q[1]
        if not self.estimator:
            return self.k_ref*(self.kp*e - self.kd*qd[1]) + fd.G(q, p['P'])[1]
        if self.prev is not None:                  # estimator step, as rl/10_sched_real.py update()
            q0, w0, tau_meas = self.prev
            P0 = self._P(p, 0.0); P1 = self._P(p, 1.0)
            g0 = fd.G(q0, P0)[1]; dg = fd.G(q0, P1)[1] - g0          # gravity per kg of payload
            Jn = fd.M(q0, self._P(p, self.m_hat))[1, 1]
            tau_f = F.boom_losses(q0, w0, p) if p.get('boom_losses') else 0.0
            m_raw = (tau_meas - Jn*(qd[1] - w0)/self.dt - tau_f - g0)/dg
            self.m_hat = float(np.clip(self.m_hat + self.alpha*(m_raw - self.m_hat), 0.0, 2*PAYLOAD_FULL_KG))
        tau = self.k_ref*(self.kp*e - self.kd*qd[1]) + fd.G(q, self._P(p, self.m_hat))[1]
        self.prev = (q.copy(), qd[1], None)
        return tau

    def measured(self, tau_cyl_mean):
        """Delivered boom torque over the last step (mean spring torque), for the estimator."""
        if self.prev is not None:
            self.prev = (self.prev[0], self.prev[1], tau_cyl_mean)


def with_payload(p, payload_kg, base_bucket=1120.0):
    q = dict(p); q['m'] = p['m'].copy(); q['m'][2] = base_bucket + payload_kg
    q['Ic'] = q['m']*q['L']**2/12; q['P'] = fd.params_vector(q)
    return q


def run_move(p, ctrl, th_start, target, T=10.0, dt=0.05, fine=0.005, payload_step=None):
    """payload_step = (t_s, payload_after_kg): the bucket payload changes at t_s (as the boom labs'
    fill / dump variants at t = 5 s). The hold loops keep their start-pose torques."""
    """One boom move. Returns the metrics dict and the sampled time history."""
    q0 = np.array([0.0, th_start, math.radians(ARM_DEG), math.radians(BUCKET_DEG)])
    p = dict(p); p['tau0'] = fd.G(q0, p['P'])
    p['th0'] = q0 + np.linalg.solve(F.kvec(q0, p), p['tau0'])
    p['ref'] = lambda t: np.zeros(4)
    x = np.concatenate([q0, np.zeros(4), p['th0'], np.zeros(4)])
    ts, xs, ps = [0.0], [x.copy()], [p]
    u_hold = {'tau': 0.0}

    def tau_fn(t, xx, pp):
        tau = pp['tau0'] + pp['Kp'] @ (pp['th0'] - xx[8:12]) - pp['Kd'] @ xx[12:16]
        tau[1] = u_hold['tau']
        return tau
    p['tau_fn'] = tau_fn
    n = int(round(T/dt))
    if hasattr(ctrl, 'reset'):
        ctrl.reset()
    for k in range(n):
        if payload_step is not None and abs(k*dt - payload_step[0]) < 1e-9:
            p = with_payload(p, payload_step[1]); p['tau_fn'] = tau_fn
        u_hold['tau'] = ctrl(x, target, p)
        t0 = k*dt
        sol = solve_ivp(lambda t, xx: F.dyn(t, xx, p), [t0, t0 + dt], x, method='Radau',
                        t_eval=np.linspace(t0, t0 + dt, int(round(dt/fine)) + 1)[1:], rtol=1e-6, atol=1e-8)
        if hasattr(ctrl, 'measured'):
            ys = np.column_stack([x, sol.y])
            tau_m = np.mean([(F.kvec(y[:4], p) @ (y[8:12] - y[:4]) + p['D'] @ (y[12:16] - y[4:8]))[1] for y in ys.T])
            ctrl.measured(tau_m)
        x = sol.y[:, -1].copy()
        ts.extend(sol.t); xs.extend(sol.y.T); ps.extend([p]*len(sol.t))
    t = np.array(ts); X = np.array(xs)
    S = []; P = []; R = []
    for tk, xk, pk in zip(t, X, ps):
        s, Fc, pr, _, Rk = F.forces(tk, xk, pk)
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
             bucket_osc_deg=math.degrees(np.abs(X[:, 3] - q0[3]).max()),
             m_hat_end_kg=getattr(ctrl, 'm_hat', float('nan')))
    # boom-paper pump terms (W_pos_J, vol_m3) on the 0.05 s control grid, as the env sees them
    m['W_pos_J'], m['vol_m3'] = PU.pump_terms(t, X, ps, stride=int(round(dt/fine)))
    return m, (t, X)
