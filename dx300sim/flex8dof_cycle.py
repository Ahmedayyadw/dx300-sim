"""Lab 21: full working cycle of the 8-DOF model (swing, boom, arm, bucket), no soil forces.

A cycle is a list of joint-space waypoints [deg] (swing, boom, arm, bucket) with the bucket payload
carried on the way TO each waypoint. Consecutive waypoints are joined by synchronized trapezoidal
profiles: every joint follows its own trapezoid (vmax, amax per joint) and the segment lasts as long
as its slowest joint, then the pose is held for `dwell` seconds.

All four joints run the same PD law as the boom paper, on the measured link angles:
    tau_i = K_ref,i * (Kp*(q_ref - q) + Kd*(qd_ref - qd)) + G_i(q, payload)
K_ref,i = upper relief torque of joint i at the design pose (as K_REF of the economical PD), and the
gravity feedforward uses the true payload of the current segment (no estimator here). Relief limits
cap the actuator torque (p['sat']); boom friction and the boom pump-flow limit come from
p['boom_losses']. Arm/bucket/swing friction and their flow limits are not modelled; their speeds are
bounded by the reference vmax instead (see configs/21_flex8dof_cycle.yaml).

Outputs per sample: link angles, tip (x, y, z), cylinder forces and pressures, swing-motor pressure,
joint resultant forces, pin forces (flex8dof_pins), and actuator power tau*thd per joint.
"""
import math

import numpy as np
from scipy.integrate import solve_ivp

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as fd
from dx300sim import flex8dof_pins as P

PIN_KEYS = ('A', 'B3', 'C4', 'boom_cyl', 'arm_cyl', 'bkt_cyl', 'rocker_C3', 'link_D1')


def _trap(t, d, vmax, amax, T):
    """Position and velocity of a rest-to-rest trapezoid of signed distance d, stretched to last T
    (same shape as flex8dof.trapref: accelerate, cruise, decelerate)."""
    a = abs(d)
    if a < 1e-15 or T <= 0:
        return 0.0, 0.0
    # cruise speed v so that the profile with acceleration amax lasts exactly T: a = v*(T - v/amax)
    disc = max(T**2 - 4*a/amax, 0.0)
    v = min(vmax, 0.5*amax*(T - math.sqrt(disc)))
    ta = v/amax; tc = T - 2*ta
    if t <= 0:
        r, w = 0.0, 0.0
    elif t < ta:
        r, w = 0.5*amax*t**2, amax*t
    elif t < ta + tc:
        r, w = 0.5*amax*ta**2 + v*(t - ta), v
    elif t < T:
        u = T - t; r, w = a - 0.5*amax*u**2, amax*u
    else:
        r, w = a, 0.0
    return math.copysign(r, d), math.copysign(w, d)


def _duration(a, vmax, amax):
    """Minimum time of a rest-to-rest trapezoid over distance a."""
    if a < 1e-15:
        return 0.0
    if a < vmax**2/amax:
        return 2*math.sqrt(a/amax)
    return a/vmax + vmax/amax


class Reference:
    """Joint references q_ref(t), qd_ref(t) [rad, rad/s] through the waypoints."""

    def __init__(self, waypoints, vmax, amax, dwell=0.5):
        self.wp = [np.radians(np.asarray(w['q_deg'], float)) for w in waypoints]
        self.vmax, self.amax = np.asarray(vmax, float), np.asarray(amax, float)
        self.segments = []
        t = 0.0
        for i in range(len(waypoints) - 1):
            d = self.wp[i + 1] - self.wp[i]
            Tm = max(_duration(abs(d[j]), self.vmax[j], self.amax[j]) for j in range(4))
            self.segments.append(dict(index=i, name=waypoints[i + 1]['name'], t_start=t, t_move=t + Tm,
                                      t_end=t + Tm + dwell, d=d, T=Tm,
                                      payload=float(waypoints[i + 1]['payload'])))
            t += Tm + dwell
        self.T = t

    def segment_at(self, t):
        for s in self.segments:
            if t < s['t_end'] - 1e-12:
                return s
        return self.segments[-1]

    def __call__(self, t):
        s = self.segment_at(t)
        q0 = self.wp[s['index']]; tau = t - s['t_start']
        pos, vel = np.zeros(4), np.zeros(4)
        for j in range(4):
            pos[j], vel[j] = _trap(tau, s['d'][j], self.vmax[j], self.amax[j], s['T'])
        return q0 + pos, vel


class CyclePD:
    """Controller of the cycle.

    Boom (joint 2): the boom paper's economical PD, sampled every dt on the measured link angle:
        tau_2 = K_ref*(Kp*(q_ref - q) + Kd*(qd_ref - qd)) + G_2(q, payload),  K_ref = 912 kN m.
    Swing, arm, bucket: the model's own continuous actuator position loop (flex8dof.dyn default,
    the loop that holds these joints in Labs 15-20), now tracking the cycle:
        tau_i = G_i(q_ref) + Kp_act,i*(th_ref - th) + Kd_act,i*(thd_ref - thd),
        th_ref = q_ref + K(q_ref)^-1 G(q_ref)   (pre-squeezed oil spring, Lesson 9).
    A sampled link-side PD on these light joints chatters through the stiff oil spring and lets the
    bucket overshoot into its linkage dead point (first Lab 21 run, 14 Dec 2026)."""

    def __init__(self, p, kp=0.8, kd=0.8):
        b, _, _, _ = p['cyl'][0]
        self.k_ref = p['relief']*math.pi/4*b**2*abs(F.boom_cyl(0.0, p)[1])   # = EconomicalPD.k_ref
        self.kp, self.kd = kp, kd

    def boom(self, x, q_ref, qd_ref, p):
        q, qd = x[:4], x[4:8]
        return self.k_ref*(self.kp*(q_ref[1] - q[1]) + self.kd*(qd_ref[1] - qd[1])) + fd.G(q, p['P'])[1]

    @staticmethod
    def actuator_loop(t, x, p, ref):
        q_ref, qd_ref = ref(t)
        G = fd.G(q_ref, p['P']); K = F.kvec(q_ref, p)
        th_ref = q_ref + np.linalg.solve(K, G)
        return G + p['Kp'] @ (th_ref - x[8:12]) + p['Kd'] @ (qd_ref - x[12:16])


def run_cycle(p, ref, ctrl, dt=0.05, fine=0.01, pin_every=1, soil=None):
    """Simulate the cycle. p: model params (payload is set per segment from ref.segments).
    soil: optional bucket_soil.SoilContact (Lab 25): soil force on the bucket during the 'dig' segment, held over
    each control step; the soil it collects becomes the payload of the loaded segments."""
    q0, _ = ref(0.0)
    p = C.with_payload(p, ref.segments[0]['payload'])
    G0 = fd.G(q0, p['P'])
    th0 = q0 + np.linalg.solve(F.kvec(q0, p), G0)
    x = np.concatenate([q0, np.zeros(4), th0, np.zeros(4)])
    u = {'boom': G0[1]}

    def tau_fn(t, xx, pp):
        tau = ctrl.actuator_loop(t, xx, pp, ref)
        tau[1] = u['boom']
        return tau
    p['tau_fn'] = tau_fn
    seg = ref.segments[0]
    T, X, UB, PS = [0.0], [x.copy()], [u['boom']], [p]
    n = int(round(ref.T/dt))
    for k in range(n):
        t0 = k*dt
        s = ref.segment_at(t0 + 1e-9)
        if s is not seg:
            seg = s
            pay = seg['payload'] if (soil is None or seg['payload'] <= 0) else soil.m_s
            p = C.with_payload(p, pay); p['tau_fn'] = tau_fn
        if soil is not None:
            p = dict(p)
            if seg['name'] == 'dig':
                p['tau_ext'] = soil.step(x, ref(t0)[1], p, dt)
            else:
                p.pop('tau_ext', None)
        qr, qdr = ref(t0)
        u['boom'] = ctrl.boom(x, qr, qdr, p)
        sol = solve_ivp(lambda t, xx: F.dyn(t, xx, p), [t0, t0 + dt], x, method='Radau',
                        t_eval=np.linspace(t0, t0 + dt, int(round(dt/fine)) + 1)[1:], rtol=1e-6, atol=1e-8)
        x = sol.y[:, -1].copy()
        T.extend(sol.t); X.extend(sol.y.T); UB.extend([u['boom']]*len(sol.t)); PS.extend([p]*len(sol.t))
    T = np.array(T); X = np.array(X)
    return _history(T, X, UB, PS, ref, ctrl, pin_every)


def _history(T, X, UB, PS, ref, ctrl, pin_every):
    n = len(T)
    h = dict(t=T, q=X[:, :4], qd=X[:, 4:8], th=X[:, 8:12], thd=X[:, 12:16],
             q_ref=np.array([ref(t)[0] for t in T]), payload=np.array([pp['m'][2] - 1120.0 for pp in PS]))
    tip = np.empty((n, 3)); Fc = np.empty((n, 3)); pr = np.empty((n, 4)); jv = np.empty((n, 3))
    tau_app = np.empty((n, 4))
    for i, (t, x, ub, pp) in enumerate(zip(T, X, UB, PS)):
        r, z = F.tip(x[:4], pp)
        tip[i] = (r*math.cos(x[0]), r*math.sin(x[0]), z)
        _, Fi, pri, dps, R = F.forces(t, x, pp)
        Fc[i] = Fi; pr[i, :3] = pri/1e5; pr[i, 3] = dps/1e5; jv[i] = R[:, 2]/1e3
        ta = ctrl.actuator_loop(t, x, pp, ref); ta[1] = ub          # as dyn(): command ...
        tmin, tmax = F.relief_limits(x[:4], pp); ta = np.clip(ta, tmin, tmax)   # ... relief cap
        if pp.get('boom_losses'):
            ta = ta.copy(); ta[1] -= F.boom_losses(x[:4], x[13], pp)
        tau_app[i] = ta
    h.update(tip=tip, cyl_force_kN=Fc/1e3, pressure_bar=pr, joint_vertical_kN=jv,
             power_kW=tau_app*X[:, 12:16]/1e3)
    idx = np.arange(0, n, pin_every)
    pins = {k: np.full(n, np.nan) for k in PIN_KEYS}
    for i in idx:
        f = P.pin_forces(T[i], X[i], PS[i])
        for k in PIN_KEYS:
            pins[k][i] = np.linalg.norm(f[k])/1e3
    h['pins_kN'] = pins
    return h


def phase_summary(h, ref):
    """Per segment: duration, peak |pressure| per actuator, peak pin forces, energy drive/regen."""
    out = []
    t = h['t']
    for s in ref.segments:
        m = (t >= s['t_start'] - 1e-9) & (t <= s['t_end'] + 1e-9)
        tt = t[m]; P_ = h['power_kW'][m]
        drive = np.array([np.trapezoid(np.clip(P_[:, j], 0, None), tt) for j in range(4)])
        regen = np.array([np.trapezoid(np.clip(-P_[:, j], 0, None), tt) for j in range(4)])
        out.append(dict(phase=s['name'], t_start=s['t_start'], duration=s['t_end'] - s['t_start'],
                        payload=s['payload'],
                        p_peak_bar=np.nanmax(np.abs(h['pressure_bar'][m]), axis=0),
                        pins_peak_kN={k: float(np.nanmax(v[m])) for k, v in h['pins_kN'].items()},
                        E_drive_kJ=drive, E_regen_kJ=regen))
    return out


def gravity_work_kJ(p, q_from_deg, q_to_deg, payload, n=200):
    """Work against gravity along the straight joint-space line q_from -> q_to (= potential energy)."""
    pp = C.with_payload(p, payload)
    a, b = np.radians(q_from_deg), np.radians(q_to_deg)
    s = np.linspace(0, 1, n); W = 0.0
    G = np.array([fd.G(a + si*(b - a), pp['P']) @ (b - a) for si in s])
    W = np.trapezoid(G, s)
    return float(W)/1e3
