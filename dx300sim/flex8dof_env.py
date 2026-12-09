"""Gymnasium env of the boom on the 8-DOF full upper-body model (dx300sim/flex8dof.py).

Same interface as rl/boom_env_real.py (BoomEnvReal), so the boom labs' agents and wrappers can run on it:
  observation  [q2, qd2, target - q2]  (boom link angle [rad], speed [rad/s], error [rad])
  action       u in [-1, 1]: boom drive torque u tau_up(q2) for u >= 0, u tau_down(q2) for u < 0,
               where tau_up / tau_down = 330 bar on the head / rod side x moment arm (relief limits)
  dt 0.05 s, 200 steps (10 s); start in U(-0.4, 0.9) rad, target in U(-0.3, 0.9) rad, as BoomEnvReal
  reward       -(e^2 + 0.01 w^2 + w_energy u^2), as BoomEnvReal (the Lab 14 reward is applied by a wrapper)
Plant: swing, arm and bucket held by their actuator loops at -80 / -60 deg; boom cylinder friction and the
pump-flow limit on (as BoomEnvReal); payload in the bucket (kg on top of the 1120 kg bucket), optionally
stepping at a control step, as BoomEnvReal's `payload`.
info of step(): tau_cmd, tau_cyl (mean delivered boom torque over the step) [N m], P_W (mean delivered
mechanical power |tau_cyl w|) [W], p_boom_bar (peak boom pressure of the step), arm_dev_deg.
"""
import math

import gymnasium as gym
import numpy as np
from gymnasium import spaces
from scipy.integrate import solve_ivp

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as fd


class FlexBoomEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, w_energy=0.05, payload_kg=C.PAYLOAD_FULL_KG, payload_step=None, boom_losses=True,
                 fine=0.005):
        self.dt, self.max_steps, self.fine = 0.05, 200, fine
        self.w_energy = w_energy
        self.payload0, self.payload_step = float(payload_kg), payload_step
        self.base = C.setup(payload_kg=0.0, relief=True, boom_losses=boom_losses)
        self.action_space = spaces.Box(-1.0, 1.0, (1,), np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, (3,), np.float32)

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
        if self.payload_step is not None and self.k == self.payload_step[0]:
            p = C.with_payload(self.p, self.payload_step[1]); p['tau_fn'] = self._tau_fn; self.p = p
        tmin, tmax = F.relief_limits(self.x[:4], self.p)
        self.u_tau = u*tmax[1] if u >= 0 else -u*tmin[1]
        t0 = self.k*self.dt
        n = int(round(self.dt/self.fine))
        sol = solve_ivp(lambda t, xx: F.dyn(t, xx, self.p), [t0, t0 + self.dt], self.x, method='Radau',
                        t_eval=np.linspace(t0, t0 + self.dt, n + 1), rtol=1e-6, atol=1e-8)
        Y = sol.y.T
        tau_c, pw, pb = [], [], []
        for t, y in zip(sol.t, Y):
            s, _, pr, _, _ = F.forces(t, y, self.p)
            tau_c.append(s[1]); pw.append(abs(s[1]*y[5])); pb.append(pr[0])
        P_W = float(np.mean(pw))
        self.energy_J += P_W*self.dt
        self.x = Y[-1].copy(); self.k += 1
        e, w = self.target - self.x[1], self.x[5]
        reward = -(e**2 + 0.01*w**2 + self.w_energy*u**2)
        info = {"tau_cmd": self.u_tau, "tau_cyl": float(np.mean(tau_c)), "P_W": P_W,
                "p_boom_bar": float(max(pb))/1e5, "arm_dev_deg": math.degrees(self.x[2] - self.q0[2])}
        return self._obs(), float(reward), False, self.k >= self.max_steps, info
