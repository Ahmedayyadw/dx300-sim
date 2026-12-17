"""L27 candidate Gymnasium interface for the matched L26 digging task."""

import gymnasium as gym
import numpy as np
from omegaconf import OmegaConf
from scipy.integrate import solve_ivp, trapezoid

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_cycle as Y
from dx300sim import flex8dof_dyn as D
from dx300sim.j1_hydraulics import POWER_REFERENCE_W


def residual(base, a, lo, hi):
    center = np.clip(base, lo, hi)
    return center + a * (hi - center if a >= 0 else center - lo)


class CycleEnv(gym.Env):
    """One 50 ms action per observation. Digging is common to all controllers."""

    def __init__(self, cfg, *, sample_observer=None):
        self.sample_observer = sample_observer
        self.cfg = cfg
        c = OmegaConf.load(cfg.reference_file)
        settings = OmegaConf.load(cfg.settings_file)
        self.base = C.setup(**c.plant)
        self.base["elastic_gradient"] = True
        self.base["relief_swing"] = settings.swing_bar[0] * 1e5
        if cfg.get("supply") is not None:
            self.base["supply"] = dict(cfg.supply)
        self.pd = Y.CyclePD(self.base, **c.controller)
        r = c.reference
        self.ref = Y.Reference(
            OmegaConf.to_container(c.waypoints), np.array(r.vmax), np.array(r.amax), r.dwell
        )
        self.scales = np.r_[np.full(4, np.pi), r.vmax]
        self.dt = c.sim.dt
        self.n = round(self.ref.T / self.dt)
        fine = min(settings.fine_s)
        self.samples = round(self.dt / fine)
        if not np.isclose(self.samples * fine, self.dt):
            raise ValueError("Sampling grid must divide command interval")
        self.action_space = gym.spaces.Box(-1.0, 1.0, (1,), np.float32)
        self.observation_space = gym.spaces.Box(-1.0, 1.0, (16,), np.float32)
        self.i = self.n

    def obs(self):
        q, v = self.ref(self.i * self.dt)
        # Same joint signals and present reference as L26. No payload or oil states.
        return np.tanh(np.r_[self.x[:8], q, v] / np.tile(self.scales, 2)).astype(np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.reset_rng = self.np_random.bit_generator.state
        self.i = 0
        self.soil = B.SoilContact(self.cfg.soil)
        self.payload = self.ref.segments[0]["payload"]
        q, _ = self.ref(0.0)
        q = q.copy()
        span = self.cfg.initial_boom_span_rad
        if not np.isfinite(span) or span < 0:
            raise ValueError("Invalid initial angle span")
        if span:
            q[1] += self.np_random.uniform(-span, span)
            F.kvec(q, dict(self.base, strict_geometry=True))
        p = C.with_payload(self.base, self.payload)
        u = q + np.linalg.solve(F.kvec(q, p), D.G(q, p["P"]))
        self.x = np.r_[q, np.zeros(4), u, np.zeros(4)]
        self.work = 0.0
        return self.obs(), {}

    def step(self, action):
        if self.i >= self.n:
            raise RuntimeError("Reset before stepping")
        a = np.asarray(action)
        if a.shape != (1,) or not np.isfinite(a).all() or abs(a[0]) > 1:
            raise ValueError("Expected one finite normalized residual")
        t0 = self.i * self.dt
        seg = self.ref.segment_at(t0 + 1e-9)
        dig = seg["name"] == "dig"
        qr, vr = self.ref(t0)
        p = C.with_payload(self.base, self.payload)
        if dig:
            p["tau_ext"] = self.soil.step(self.x, vr, p, self.dt)
        self.payload = self.soil.m_s if dig or seg["payload"] > 0 else 0.0
        p = C.with_payload(p, self.payload)
        if not dig:
            lo, hi = F.relief_limits(self.x[:4], p)
            base = self.pd.boom(self.x, qr, vr, self.base)
            request = residual(base, float(a[0]), lo[1], hi[1])

        def command(t, x, pp):
            tau = self.pd.actuator_loop(t, x, self.base, self.ref)
            if not dig:
                tau[1] = request
            return tau

        p["tau_fn"] = command
        t = np.linspace(t0, t0 + self.dt, self.samples + 1)
        sol = solve_ivp(
            lambda s, y: F.dyn(s, y, p),
            (t[0], t[-1]),
            self.x,
            t_eval=t[1:],
            method="Radau",
            rtol=self.cfg.rtol,
            atol=self.cfg.atol,
        )
        C.check_solution(sol, t[1:])
        X = np.vstack([self.x, sol.y.T])
        power = []
        peak = 0.0
        for s, x in zip(t, X):
            if self.sample_observer is not None:
                self.sample_observer(s, x, p)
            if "peak_deg" in self.cfg:
                lower, upper = F.relief_limits(x[:4], p)
                link = F.spring_torque(*x.reshape(4, 4), p)
                ratios = link / np.where(link >= 0, upper, lower)
                if not np.isfinite(ratios).all():
                    raise RuntimeError("Singular cylinder leverage")
                peak = max(peak, float(ratios.max()))
            gross, loss = F.drive_power(s, x, p)
            power.append([np.maximum(gross, 0).sum(), np.maximum(-gross, 0).sum(), loss.sum()])
        energy, negative, dissipated = trapezoid(power, t, axis=0)
        self.work += energy / 1000
        self.x = X[-1].copy()
        self.i += 1
        qr, vr = self.ref(self.i * self.dt)
        err = qr[1] - self.x[1]
        reward = -(
            err**2
            + self.cfg.w_velocity * (vr[1] - self.x[5]) ** 2
            + self.cfg.w_energy * energy / (self.dt * POWER_REFERENCE_W)
        )
        info = dict(
            phase=seg["name"],
            controlled=not dig,
            drive_kJ=self.work,
            step_negative_kJ=negative / 1000,
            step_loss_kJ=dissipated / 1000,
            collected_kg=self.soil.m_s,
            boom_error_rad=err,
        )
        if "peak_deg" in self.cfg:
            info["pressure_ratio"] = peak
        return self.obs(), float(reward), self.i == self.n, False, info
