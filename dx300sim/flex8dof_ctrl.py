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


def check_solution(sol, grid):
    if (not sol.success or not np.array_equal(sol.t, grid) or
            np.shape(sol.y) != (16, len(grid)) or not np.isfinite(sol.y).all()):
        raise RuntimeError(f"Invalid integration on [{grid[0]}, {grid[-1]}]: {sol.message}")


def samples(dt, fine):
    if not np.isfinite([dt,fine]).all() or not 0 < fine <= dt:
        raise ValueError("Invalid sample interval")
    n = round(dt/fine)
    if not np.isclose(n*fine, dt, rtol=1e-10, atol=1e-12):
        raise ValueError("Sample interval must divide the hold")
    return n


def applied_mean(t, states, p):
    torque = [F.actuator_torque(s,y,p)[1] for s,y in zip(t,states)]
    return np.trapezoid(torque,t)/(t[-1]-t[0])


def observe(z, y, u, dt, wo, b0):
    """ZOH prediction followed by innovation, triple discrete pole exp(-wo*dt)."""
    d = -math.expm1(-wo*dt)
    gain = np.array([1-(1-d)**3, 1.5*d*d*(2-d)/dt, d**3/dt**2])
    a = z[2] + b0*u
    pred = z + [dt*z[1]+dt**2*a/2, dt*a, 0.]
    return pred + gain*(y-pred[0])


def scenarios(seed, n):
    """(start, target) boom angles [rad], same generator as rl/lab09_common.py (ORIG: seed 7, n 20)."""
    rng = np.random.default_rng(seed)
    return [(rng.uniform(-0.4, 0.9), rng.uniform(-0.3, 0.9)) for _ in range(n)]


def setup(payload_kg=0.0, relief=True, boom_losses=False, arm_bucket_pins=True, bucket_L=1.60):
    if not np.isfinite(payload_kg) or payload_kg < 0:
        raise ValueError("Invalid payload")
    p = F.params(relief=relief, bucket_L=bucket_L); p['boom_losses'] = boom_losses; p['arm_bucket_pins'] = arm_bucket_pins
    p['bucket_empty_kg'] = p['m'][2]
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
            return self.k_ref*self.feedback(q, qd, e, target) + fd.G(q, p['P'])[1]
        if self.prev is not None:                  # estimator step, as rl/10_sched_real.py update()
            q0, w0, tau_meas = self.prev
            P0 = self._P(p, 0.0); P1 = self._P(p, 1.0)
            g0 = fd.G(q0, P0)[1]; dg = fd.G(q0, P1)[1] - g0          # gravity per kg of payload
            Jn = fd.M(q0, self._P(p, self.m_hat))[1, 1]
            # Link torque is already downstream of actuator friction.
            if abs(dg) > 1e-8:
                m_raw = (tau_meas - Jn*(qd[1] - w0)/self.dt - g0)/dg
                self.m_hat = float(np.clip(self.m_hat + self.alpha*(m_raw - self.m_hat),
                                           0.0, 2*PAYLOAD_FULL_KG))
        tau = self.k_ref*self.feedback(q, qd, e, target) + fd.G(q, self._P(p, self.m_hat))[1]
        self.prev = (q.copy(), qd[1], None)
        return tau

    def feedback(self, q, qd, e, target):
        """Feedback part of the command, in units of the boom relief torque K_REF (u = 1 -> relief)."""
        return self.kp*e - self.kd*qd[1]

    def measured(self, tau_cyl_mean):
        """Delivered boom torque over the last step (mean spring torque), for the estimator."""
        if self.prev is not None:
            self.prev = (self.prev[0], self.prev[1], tau_cyl_mean)


class LQRBoom(EconomicalPD):
    """Model-based baseline 1 (Lab B1): discrete LQR on the boom axis.

    Design model: rigid boom, gravity cancelled by the same feed-forward as the PD (and the same payload
    estimator), J_b thdd = K_REF u, with J_b = M(q)[1, 1] of the full model (full bucket) and a
    zero-order hold of dt. State x = [theta - target, omega]; cost sum(x'Qx + R u^2) with Q =
    diag(q_e, q_w), R = 1, so u is in units of the relief torque, like the PD gains (0.8, 0.8).
    The flexible actuator, relief limits and cylinder friction are NOT in the design model: this is the
    model-mismatch the benchmark measures."""

    def __init__(self, p, q_e=1.0, q_w=1.0, r=1.0, estimator=False, dt=0.05, **kw):
        super().__init__(p, estimator=estimator, dt=dt, **kw)
        from scipy.linalg import solve_discrete_are
        q0 = np.array([0.0, 0.3, math.radians(ARM_DEG), math.radians(BUCKET_DEG)])
        self.J = fd.M(q0, self._P(p, PAYLOAD_FULL_KG))[1, 1]
        b = self.k_ref/self.J
        A = np.array([[1.0, dt], [0.0, 1.0]]); B = np.array([[b*dt**2/2], [b*dt]])
        Q = np.diag([q_e, q_w]); R = np.array([[r]])
        P = solve_discrete_are(A, B, Q, R)
        self.K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A).ravel()     # u = -K x
        self.cl_poles = np.linalg.eigvals(A - B @ self.K[None, :])

    def feedback(self, q, qd, e, target):
        return self.K[0]*e - self.K[1]*qd[1]


class ADRCBoom(EconomicalPD):
    """Model-based baseline 2 (Lab B1): linear ADRC (Gao 2003) on the boom axis.

    Plant seen by the controller: thdd = b0 u + f, with b0 = K_REF / J_b (same J_b as the LQR) and f the
    'total disturbance' (feed-forward error, payload error, friction, actuator flexibility, coupling).
    A 3rd-order extended state observer (ESO) estimates [theta, omega, f] from the boom angle ONLY,
    and the law u = (wc^2 (r - z1) - 2 wc z2 - z3)/b0 cancels f. Bandwidth parametrisation:
    observer poles all at -wo (beta = 3wo, 3wo^2, wo^3), controller poles at -wc; wo = ratio * wc.
    The discrete ESO uses one innovation per sample. n_sub is a legacy argument."""

    def __init__(self, p, wc=1.7, wo_ratio=4.0, n_sub=5, estimator=False, dt=0.05, **kw):
        super().__init__(p, estimator=estimator, dt=dt, **kw)
        q0 = np.array([0.0, 0.3, math.radians(ARM_DEG), math.radians(BUCKET_DEG)])
        self.J = fd.M(q0, self._P(p, PAYLOAD_FULL_KG))[1, 1]
        self.b0 = self.k_ref/self.J
        self.wc, self.wo, self.n_sub = wc, wo_ratio*wc, n_sub
        w = self.wo; self.beta = (3*w, 3*w**2, w**3)

    def reset(self):
        super().reset()
        self.z = None; self.u_prev = 0.0

    def applied(self, requested, delivered):
        self.u_prev += (delivered-requested)/self.k_ref

    def feedback(self, q, qd, e, target):
        y = q[1]
        if self.z is None:
            self.z = np.array([y, 0.0, 0.0])
        else:
            self.z = observe(self.z, y, self.u_prev, self.dt, self.wo, self.b0)
        z1, z2, z3 = self.z
        u = (self.wc**2*(target - z1) - 2*self.wc*z2 - z3)/self.b0
        self.u_prev = u
        return u


def make_ctrl(p, c):
    """Controller from the Hydra ctrl block: type pd (default) | lqr | adrc."""
    kind = c.get("type", "pd"); est = c.get("estimator", False)
    if kind == "pd":
        return EconomicalPD(p, kp=c["kp"], kd=c["kd"], estimator=est)
    if kind == "lqr":
        return LQRBoom(p, q_e=c["lqr"]["q_e"], q_w=c["lqr"]["q_w"], estimator=est)
    if kind == "adrc":
        return ADRCBoom(p, wc=c["adrc"]["wc"], wo_ratio=c["adrc"]["wo_ratio"], estimator=est)
    raise ValueError(kind)


def with_payload(p, payload_kg, base_bucket=None):
    if base_bucket is None:
        base_bucket = p.get('bucket_empty_kg', p['m'][2])
    if not np.isfinite([base_bucket, payload_kg]).all() or base_bucket <= 0 or payload_kg < 0:
        raise ValueError("Invalid bucket or payload mass")
    q = dict(p, bucket_empty_kg=base_bucket, payload_kg=payload_kg); q['m'] = p['m'].copy(); q['m'][2] = base_bucket + payload_kg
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
    count = samples(dt, fine)
    if hasattr(ctrl,'dt') and not np.isclose(ctrl.dt,dt):
        raise ValueError("Controller dt differs from hold")
    n = samples(T, dt)
    if payload_step is not None:
        when, mass = payload_step
        if (not np.isfinite([when, mass]).all() or mass < 0 or not 0 <= when < T
                or not np.isclose(when, round(when/dt)*dt, rtol=0, atol=1e-10)):
            raise ValueError("Expected nonnegative payload at a valid hold start")
    if hasattr(ctrl, 'reset'):
        ctrl.reset()
    for k in range(n):
        if payload_step is not None and abs(k*dt - payload_step[0]) < 1e-9:
            p = with_payload(p, payload_step[1]); p['tau_fn'] = tau_fn
        u_hold['tau'] = ctrl(x, target, p)
        t0 = k*dt
        grid = np.linspace(t0,t0+dt,count+1)
        sol = solve_ivp(lambda t, xx: F.dyn(t, xx, p), [t0, t0 + dt], x, method='Radau',
                        t_eval=grid[1:], rtol=1e-6, atol=1e-8)
        check_solution(sol,grid[1:])
        states = np.vstack([x,sol.y.T])
        if hasattr(ctrl,"applied"):
            ctrl.applied(u_hold["tau"],applied_mean(grid,states,p))
        if hasattr(ctrl,"measured"):
            measured = [F.spring_torque(*y.reshape(4,4),p)[1] for y in states]
            ctrl.measured(np.trapezoid(measured,grid)/dt)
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
