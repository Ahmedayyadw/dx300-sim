"""Gymnasium env of the boom on the 8-DOF full upper-body model (dx300sim/flex8dof.py).

Same interface as rl/boom_env_real.py (BoomEnvReal), so the boom labs' agents and wrappers can run on it:
  observation  [q2, qd2, target - q2]  (boom link angle [rad], speed [rad/s], error [rad])
  action       u in [-1, 1]: boom drive torque u tau_up(q2) for u >= 0, u tau_down(q2) for u < 0,
               where tau_up / tau_down = relief pressure on the head / rod side x moment arm (relief limits)
  dt 0.05 s, 200 steps (10 s); start in U(-0.4, 0.9) rad, target in U(-0.3, 0.9) rad, as BoomEnvReal
  reward       -(e^2 + 0.01 w^2 + w_energy u^2), as BoomEnvReal (the Lab 14 reward is applied by a wrapper)
Plant: swing, arm and bucket held by their actuator loops at -80 / -60 deg; boom cylinder friction and the
pump-flow limit on (as BoomEnvReal); payload in the bucket (kg on top of the 1120 kg bucket), optionally
stepping at payload_step[0] seconds, as BoomEnvReal's `payload`.
info of step(): tau_cmd, tau_cyl (mean delivered boom torque over the step) [N m], P_W (mean delivered
mechanical power |tau_cyl w|) [W], p_boom_bar (peak boom pressure of the step), arm_dev_deg.
"""
import math

import gymnasium as gym
import numpy as np
from gymnasium import spaces
from scipy.integrate import solve_ivp

from dx300sim import flex8dof as F
from dx300sim.j1_hydraulics import POWER_REFERENCE_W
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as fd


class FlexBoomEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, w_energy=0.05, payload_kg=C.PAYLOAD_FULL_KG, payload_step=None, boom_losses=True,
                 fine=0.005, arm_bucket_pins=True):
        self.dt, self.max_steps, self.fine = 0.05, 200, fine
        self.w_energy = w_energy
        self.payload0, self.payload_step = float(payload_kg), payload_step
        self.base = C.setup(payload_kg=0.0, relief=True, boom_losses=boom_losses, arm_bucket_pins=arm_bucket_pins)
        self.action_space = spaces.Box(-1.0, 1.0, (1,), np.float32)
        self.observation_space = spaces.Box(np.finfo(np.float32).min, np.finfo(np.float32).max, (3,), np.float32)

    def _obs(self):
        return np.array([self.x[1], self.x[5], self.target - self.x[1]], dtype=np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        th = self.np_random.uniform(-0.4, 0.9)
        self.target = self.np_random.uniform(-0.3, 0.9)
        if options:
            th = options.get("start", th); self.target = options.get("target", self.target)
        self.p = C.with_payload(self.base, self.payload0)
        q0 = np.array([0.0, th, math.radians(C.ARM_DEG), math.radians(C.BUCKET_DEG)])
        self.q0 = q0
        self.p['tau0'] = fd.G(q0, self.p['P'])
        self.p['th0'] = q0 + np.linalg.solve(F.kvec(q0, self.p), self.p['tau0'])
        self.x = np.concatenate([q0, np.zeros(4), self.p['th0'], np.zeros(4)])
        self.k, self.energy_J, self.u_tau = 0, 0.0, 0.0
        self.p['tau_fn'] = self._tau_fn
        return self._obs(), {}

    def _tau_fn(self, t, xx, pp):
        tau = pp['tau0'] + pp['Kp'] @ (pp['th0'] - xx[8:12]) - pp['Kd'] @ xx[12:16]
        tau[1] = self.u_tau
        return tau

    def step(self, action):
        u = float(np.clip(action[0], -1, 1))
        if self.payload_step is not None and abs(self.k*self.dt-self.payload_step[0]) < 1e-9:
            p = C.with_payload(self.p, self.payload_step[1]); p['tau_fn'] = self._tau_fn; self.p = p
        tmin, tmax = F.relief_limits(self.x[:4], self.p)
        self.u_tau = u*tmax[1] if u >= 0 else -u*tmin[1]
        t0 = self.k*self.dt
        n = C.samples(self.dt,self.fine)
        grid = np.linspace(t0,t0+self.dt,n+1)
        sol = solve_ivp(lambda t, xx: F.dyn(t, xx, self.p), [t0, t0 + self.dt], self.x, method='Radau',
                        t_eval=grid, rtol=1e-6, atol=1e-8)
        C.check_solution(sol,grid)
        Y = sol.y.T
        tau_c, pw, pb = [], [], []
        for t, y in zip(sol.t, Y):
            s, _, pr, _, _ = F.forces(t, y, self.p)
            tau_c.append(s[1]); pw.append(abs(s[1]*y[5])); pb.append(pr[0])
        P_W = float(np.trapezoid(pw,grid)/self.dt)
        self.energy_J += P_W*self.dt
        self.x = Y[-1].copy(); self.k += 1
        e, w = self.target - self.x[1], self.x[5]
        reward = -(e**2 + 0.01*w**2 + self.w_energy*u**2)
        info = {"tau_cmd": self.u_tau, "tau_cyl": float(np.trapezoid(tau_c,grid)/self.dt), "P_W": P_W,
                "p_boom_min_bar": float(min(pb))/1e5, "p_boom_abs_bar": float(np.max(np.abs(pb)))/1e5,
                "p_boom_bar": float(max(pb))/1e5, "arm_dev_deg": math.degrees(self.x[2] - self.q0[2])}
        return self._obs(), float(reward), False, self.k >= self.max_steps, info


class FlexBoomResidualEnv(FlexBoomEnv):
    """Residual RL on the full model, as rl/boom_env_real_robust.py (residual=True):
      u = clip(u_base + a, -1, 1), u_base = the PD of dx300sim/flex8dof_ctrl.py with the paper's
      `balanced` gains (Kp 1.5, Kd 1, rl/11_points.json) and its payload estimator;
      obs = [q2, qd2, e, int(e) dt] (integral clipped to +-1);
      reward = -(e^2 + 0.01 w^2 + w_energy P / P_REF), P = delivered boom power of the step,
      P_REF = Q_pump x p_relief = normalization only.
    With a = 0 the env runs the base PD (tests/test_flex8dof_env.py)."""

    P_REF_W = POWER_REFERENCE_W
    INTEG_CLIP = 1.0

    def __init__(self, w_energy=0.03, base_gains=(1.5, 1.0), **kw):
        super().__init__(w_energy=w_energy, **kw)
        self.base_gains = base_gains
        self.observation_space = spaces.Box(np.finfo(np.float32).min, np.finfo(np.float32).max, (4,), np.float32)

    def _obs(self):
        return np.array([self.x[1], self.x[5], self.target - self.x[1], self.integ], dtype=np.float32)

    def reset(self, seed=None, options=None):
        self.integ = 0.0
        obs, info = super().reset(seed=seed, options=options)
        self.pd_base = C.EconomicalPD(self.p, kp=self.base_gains[0], kd=self.base_gains[1], estimator=True)
        self.pd_base.reset()
        return self._obs(), info

    def step(self, action):
        a = float(np.clip(action[0], -1, 1))
        tau = self.pd_base(self.x, self.target, self.p)
        tmin, tmax = F.relief_limits(self.x[:4], self.p)
        u_base = float(np.clip(tau/tmax[1] if tau >= 0 else -tau/tmin[1], -1, 1))
        u = float(np.clip(u_base + a, -1, 1))
        _, _, term, trunc, info = super().step(np.array([u], dtype=np.float32))
        self.pd_base.measured(info["tau_cyl"])
        e, w = self.target - self.x[1], self.x[5]
        self.integ = float(np.clip(self.integ + e*self.dt, -self.INTEG_CLIP, self.INTEG_CLIP))
        reward = -(e**2 + 0.01*w**2 + self.w_energy*info["P_W"]/self.P_REF_W)
        info.update(u_base=u_base, u=u)
        return self._obs(), float(reward), term, trunc, info
