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
    """PD + gravity feedforward on all four joints, on the measured link angles:
        tau_i = Kp_i*(q_ref - q) + Kd_i*(qd_ref - qd) + G_i(q, payload)

    Boom: exactly the boom paper's economical PD, Kp = 0.8*K_ref and Kd = 0.8*K_ref with
    K_ref = boom relief torque at q2 = 0 (912 kN m).
    Swing, arm, bucket: gains from a chosen natural frequency wn [rad/s] and damping zeta on their own
    inertia M_ii (design pose): Kp = M_ii wn^2, Kd = 2 zeta M_ii wn. (Scaling them like the boom with
    their relief torque makes the bucket loop ~30x too stiff for a 20 Hz controller -> unstable; with the
    boom's own 0.4 Hz the arm and bucket swing 6-12 deg during a lift. tests/test_flex8dof_cycle.py.)"""

    def __init__(self, p, kp=0.8, kd=0.8, wn=(1.5, None, 6.0, 8.0), zeta=0.9):
        b, _, _, _ = p['cyl'][0]
        k_boom = p['relief']*math.pi/4*b**2*abs(F.boom_cyl(0.0, p)[1])   # = EconomicalPD.k_ref
        Md = np.diag(fd.M(p['q0'], p['P']))
        self.Kp = np.array([Md[i]*wn[i]**2 if i != 1 else kp*k_boom for i in range(4)])
        self.Kd = np.array([2*zeta*Md[i]*wn[i] if i != 1 else kd*k_boom for i in range(4)])

    def __call__(self, x, q_ref, qd_ref, p):
        q, qd = x[:4], x[4:8]
        return self.Kp*(q_ref - q) + self.Kd*(qd_ref - qd) + fd.G(q, p['P'])


def run_cycle(p, ref, ctrl, dt=0.05, fine=0.01, pin_every=1):
    """Simulate the cycle. p: model params (payload is set per segment from ref.segments)."""
    q0, _ = ref(0.0)
    p = C.with_payload(p, ref.segments[0]['payload'])
    G0 = fd.G(q0, p['P'])
    th0 = q0 + np.linalg.solve(F.kvec(q0, p), G0)
    x = np.concatenate([q0, np.zeros(4), th0, np.zeros(4)])
    u = {'tau': G0.copy()}
    tau_fn = (lambda t, xx, pp: u['tau'].copy())
    p['tau_fn'] = tau_fn
    seg = ref.segments[0]
    T, X, TAU, PS = [0.0], [x.copy()], [u['tau'].copy()], [p]
    n = int(round(ref.T/dt))
    for k in range(n):
        t0 = k*dt
        s = ref.segment_at(t0 + 1e-9)
        if s is not seg:
            seg = s
            p = C.with_payload(p, seg['payload']); p['tau_fn'] = tau_fn
        qr, qdr = ref(t0)
        u['tau'] = ctrl(x, qr, qdr, p)
        sol = solve_ivp(lambda t, xx: F.dyn(t, xx, p), [t0, t0 + dt], x, method='Radau',
                        t_eval=np.linspace(t0, t0 + dt, int(round(dt/fine)) + 1)[1:], rtol=1e-6, atol=1e-8)
        x = sol.y[:, -1].copy()
        T.extend(sol.t); X.extend(sol.y.T); TAU.extend([u['tau'].copy()]*len(sol.t)); PS.extend([p]*len(sol.t))
    T = np.array(T); X = np.array(X)
    return _history(T, X, TAU, PS, ref, pin_every)


def _history(T, X, TAU, PS, ref, pin_every):
    n = len(T)
    h = dict(t=T, q=X[:, :4], qd=X[:, 4:8], th=X[:, 8:12], thd=X[:, 12:16],
             q_ref=np.array([ref(t)[0] for t in T]), payload=np.array([pp['m'][2] - 1120.0 for pp in PS]))
    tip = np.empty((n, 3)); Fc = np.empty((n, 3)); pr = np.empty((n, 4)); jv = np.empty((n, 3))
    tau_app = np.empty((n, 4))
    for i, (t, x, tau, pp) in enumerate(zip(T, X, TAU, PS)):
        r, z = F.tip(x[:4], pp)
        tip[i] = (r*math.cos(x[0]), r*math.sin(x[0]), z)
        _, Fi, pri, dps, R = F.forces(t, x, pp)
        Fc[i] = Fi; pr[i, :3] = pri/1e5; pr[i, 3] = dps/1e5; jv[i] = R[:, 2]/1e3
        tmin, tmax = F.relief_limits(x[:4], pp)
        ta = np.clip(tau, tmin, tmax)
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
