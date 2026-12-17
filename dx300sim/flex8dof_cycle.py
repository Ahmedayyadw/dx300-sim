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


def controller_plant(p):
    """Fixed nominal empty bucket for matched J1 controllers. No payload sensor assumed."""
    return C.with_payload(p,0.) if p.get("nominal_control") else p


def run_cycle(p, ref, ctrl, dt=0.05, fine=0.01, pin_every=1, soil=None, stiff_boom=()):
    """Simulate the cycle. p: model params (payload is set per segment from ref.segments).
    soil: optional bucket_soil.SoilContact (Lab 25): soil force on the bucket during the 'dig' segment, held over
    each control step; the soil it collects becomes the payload of the loaded segments.
    stiff_boom: segment names (e.g. ('dig',)) in which the boom runs on the model's continuous actuator
    position loop (valve-like, as swing/arm/bucket) instead of the sampled economical PD (Lab 25 digging mode)."""
    count = C.samples(dt,fine)
    if hasattr(ctrl,"dt") and not np.isclose(ctrl.dt,dt):
        raise ValueError("Controller dt differs from hold")
    if hasattr(ctrl,"reset"):
        ctrl.reset()
    q0, _ = ref(0.0)
    p = C.with_payload(p, ref.segments[0]['payload'])
    G0 = fd.G(q0, p['P'])
    th0 = q0 + np.linalg.solve(F.kvec(q0, p), G0)
    x = np.concatenate([q0, np.zeros(4), th0, np.zeros(4)])
    u = {'boom': G0[1]}

    def tau_fn(t, xx, pp):
        tau = ctrl.actuator_loop(t, xx, controller_plant(pp), ref)
        if u['boom'] is not None:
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
                p['F_tip_ext'] = soil.F_tip.copy()
                p = C.with_payload(p, soil.m_s); p['tau_fn'] = tau_fn; p['tau_ext'] = p.get('tau_ext')
            else:
                p.pop('tau_ext', None)
                p.pop('F_tip_ext', None)
        qr, qdr = ref(t0)
        u['boom'] = None if seg['name'] in stiff_boom else ctrl.boom(x, qr, qdr, controller_plant(p))
        grid = np.linspace(t0,t0+dt,count+1)
        sol = solve_ivp(lambda t, xx: F.dyn(t, xx, p), [t0, t0 + dt], x, method='Radau',
                        t_eval=grid[1:], rtol=1e-6, atol=1e-8)
        C.check_solution(sol,grid[1:])
        if u["boom"] is not None and hasattr(ctrl,"applied"):
            ctrl.applied(u["boom"], C.applied_mean(grid,np.vstack([x,sol.y.T]),p))
        x = sol.y[:, -1].copy()
        T.extend(sol.t); X.extend(sol.y.T); UB.extend([u['boom']]*len(sol.t)); PS.extend([p]*len(sol.t))
    T = np.array(T); X = np.array(X)
    return _history(T, X, UB, PS, ref, ctrl, pin_every)


def _history(T, X, UB, PS, ref, ctrl, pin_every):
    n = len(T)
    h = dict(t=T, q=X[:, :4], qd=X[:, 4:8], th=X[:, 8:12], thd=X[:, 12:16],
             q_ref=np.array([ref(t)[0] for t in T]), payload=np.array([pp.get('payload_kg', 0.0) for pp in PS]))
    tip = np.empty((n, 3)); Fc = np.empty((n, 3)); pr = np.empty((n, 4)); jv = np.empty((n, 3))
    gross = np.empty((n, 4))
    losses = np.empty_like(gross)
    left = np.empty_like(gross)
    left_loss = np.empty_like(gross)
    # Evaluate both ends under the same held command, including payload jumps.
    def sample(t, x, ub, pp):
        def command(time, state, plant):
            tau = ctrl.actuator_loop(time, state, controller_plant(plant), ref)
            if ub is not None:
                tau[1] = ub
            return tau
        return F.drive_power(t, x, dict(pp, tau_fn=command))

    for i, (t, x, ub, pp) in enumerate(zip(T, X, UB, PS)):
        r, z = F.tip(x[:4], pp)
        tip[i] = (r*math.cos(x[0]), r*math.sin(x[0]), z)
        _, Fi, pri, dps, R = F.forces(t, x, pp)
        Fc[i] = Fi; pr[i, :3] = pri/1e5; pr[i, 3] = dps/1e5; jv[i] = R[:, 2]/1e3
        gross[i], losses[i] = sample(t, x, ub, pp)
        if i:
            left[i-1], left_loss[i-1] = sample(T[i-1], X[i-1], ub, pp)
    h.update(tip=tip, cyl_force_kN=Fc/1e3, pressure_bar=pr, joint_vertical_kN=jv,
             power_kW=gross/1e3, loss_kW=losses/1e3, net_power_kW=(gross-losses)/1e3,
             left_power_kW=left[:-1]/1e3, left_loss_kW=left_loss[:-1]/1e3)
    idx = np.arange(0, n, pin_every)
    pins = {k: np.full(n, np.nan) for k in PIN_KEYS}
    for i in idx:
        f = P.pin_forces(T[i], X[i], PS[i])
        for k in PIN_KEYS:
            pins[k][i] = np.linalg.norm(f[k])/1e3
    h['pins_kN'] = pins
    return h


def phase_summary(h, ref):
    """Per segment: duration, peak |pressure| per actuator, peak pin forces, positive and negative work. No recovery credit."""
    out = []
    t = h['t']
    if len(t)<2 or not np.all(np.diff(t)>0):
        raise ValueError("Expected increasing sample times")
    dt = np.diff(t)
    for i,s in enumerate(ref.segments):
        a = max(t[0],s["t_start"])
        b = t[-1] if i==len(ref.segments)-1 else min(t[-1],s["t_end"])
        if b<=a:
            raise ValueError("Empty phase")
        m = (t >= a-1e-9) & (t <= b+1e-9)
        # Partition the trapezoid of each sign at off-grid boundaries.
        u = np.clip((a-t[:-1])/dt,0,1)
        v = np.clip((b-t[:-1])/dt,0,1)
        right = dt*(v*v-u*u)/2
        left = dt*(v-u)-right

        def integrate(key,sign):
            y = h[key]
            x = h.get("left_"+key,y[:-1])
            return left @ np.maximum(sign*x,0) + right @ np.maximum(sign*y[1:],0)

        drive = integrate("power_kW",1)
        negative = integrate("power_kW",-1)
        loss = integrate("loss_kW",1) if "loss_kW" in h else None
        def peak(values):
            samples = np.abs(values[m])
            if not samples.size:
                return np.full(values.shape[1:],np.nan)
            return np.ma.masked_invalid(samples).max(axis=0).filled(np.nan) if samples.ndim>1 else (
                np.nanmax(samples) if np.isfinite(samples).any() else np.nan)

        out.append(dict(phase=s['name'], t_start=s['t_start'], duration=b-a, E_loss_kJ=loss,
                        payload=s['payload'],
                        p_peak_bar=peak(h['pressure_bar']),
                        pins_peak_kN={k: float(peak(v)) for k, v in h['pins_kN'].items()},
                        E_drive_kJ=drive, E_negative_kJ=negative))
    return out


def gravity_work_kJ(p, q_from_deg, q_to_deg, payload, n=200):
    """Work against gravity along the straight joint-space line q_from -> q_to (= potential energy)."""
    pp = C.with_payload(p, payload)
    a, b = np.radians(q_from_deg), np.radians(q_to_deg)
    s = np.linspace(0, 1, n); W = 0.0
    G = np.array([fd.G(a + si*(b - a), pp['P']) @ (b - a) for si in s])
    W = np.trapezoid(G, s)
    return float(W)/1e3


class CyclePID(CyclePD):
    """Sampled boom PID with clamped integrator and conditional back-calculation anti-windup.

    Extends CyclePD with the same nominal gravity feedforward and continuous actuator loop
    on swing, arm, and bucket. Uses fixed dt and clamped integral state so reset() is exact.
    """

    def __init__(self, p, kp=0.8, ki=0.25, kd=0.8, dt=0.05, i_limit=0.5):
        super().__init__(p, kp=kp, kd=kd)
        self.ki = ki
        self.dt = dt
        self.i_limit = float(i_limit)
        self.reset()

    def reset(self):
        self.e_int = 0.0
        self._last_err = 0.0
        self._saturated = False

    def applied(self, requested, delivered):
        # Conditional integration anti-windup: unwind the last step if relief clipped torque.
        if abs(delivered - requested) > 1e-3 * self.k_ref and (
            (delivered < requested and self._last_err > 0)
            or (delivered > requested and self._last_err < 0)
        ):
            self.e_int = float(np.clip(self.e_int - self._last_err * self.dt, -self.i_limit, self.i_limit))

    def boom(self, x, q_ref, qd_ref, p):
        q, qd = x[:4], x[4:8]
        err = q_ref[1] - q[1]
        self._last_err = err
        self.e_int = float(np.clip(self.e_int + err * self.dt, -self.i_limit, self.i_limit))
        return self.k_ref * (self.kp * err + self.ki * self.e_int + self.kd * (qd_ref[1] - qd[1])) + fd.G(q, p['P'])[1]


class CycleLQR(CyclePD):
    """Lab 26: the B1 LQR (flex8dof_ctrl.LQRBoom, Q = diag(q_e, q_w), R = 1) on the boom while it tracks the
    moving cycle reference. LQRBoom was designed as a regulator to a fixed target; for tracking, its state
    feedback is applied to the tracking error, u = K0 (q_ref - q) + K1 (qd_ref - qd), plus the same gravity
    feed-forward with the true segment payload as CyclePD. Swing, arm and bucket keep the actuator loop."""

    def __init__(self, p, q_e=3.0, q_w=1.0, dt=0.05):
        super().__init__(p)
        self.dt = dt
        self.lqr = C.LQRBoom(p, q_e=q_e, q_w=q_w, dt=dt)
        self.K = self.lqr.K

    def boom(self, x, q_ref, qd_ref, p):
        q, qd = x[:4], x[4:8]
        return self.k_ref*(self.K[0]*(q_ref[1] - q[1]) + self.K[1]*(qd_ref[1] - qd[1])) + fd.G(q, p['P'])[1]


class CycleADRC(CyclePD):
    """Lab 26: the B1 linear ADRC (flex8dof_ctrl.ADRCBoom, wc, wo = ratio*wc, b0 = K_REF/J_b) on the boom,
    tracking the moving reference: u = (wc^2 (r - z1) + 2 wc (r_dot - z2) - z3)/b0 (the reference-velocity
    term replaces the -2 wc z2 of the set-point law), plus the same gravity feed-forward as CyclePD, so the
    ESO estimates only what the feed-forward misses (soil, friction, flexibility, payload error).
    The ESO is reset at the start of the cycle and uses the B1 discrete observer."""

    def __init__(self, p, wc=1.7, wo_ratio=4.0, n_sub=5, dt=0.05):
        super().__init__(p)
        a = C.ADRCBoom(p, wc=wc, wo_ratio=wo_ratio, n_sub=n_sub, dt=dt)
        self.wo = a.wo
        self.b0, self.wc, self.beta, self.n_sub, self.dt = a.b0, a.wc, a.beta, n_sub, a.dt
        self.reset()

    def reset(self):
        self.z = None
        self.u_prev = 0.0

    def applied(self, requested, delivered):
        self.u_prev += (delivered-requested)/self.k_ref

    def boom(self, x, q_ref, qd_ref, p):
        q = x[:4]; y = q[1]
        if self.z is None:
            self.z = np.array([y, x[5], 0.0])
        else:
            self.z = C.observe(self.z, y, self.u_prev, self.dt, self.wo, self.b0)
        z1, z2, z3 = self.z
        u = (self.wc**2*(q_ref[1] - z1) + 2*self.wc*(qd_ref[1] - z2) - z3)/self.b0
        self.u_prev = u
        return self.k_ref*u + fd.G(q, p['P'])[1]
