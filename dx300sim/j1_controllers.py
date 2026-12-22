"""J1 per-joint PD, LQR and ADRC on swing, boom, arm and bucket, for tools/j1_retime.simulate_cycle.

Each controller commands the swing, boom and arm actuator torques outside the dig, held for one
control period. The bucket stays on the common actuator loop (under direct torque it left its
cylinder stroke with the payload).

    tau_j = J_j a_j + G_j(q)
G is the gravity torque with the EMPTY bucket (no payload feedforward, no estimator), J_j the frozen
inertia of joint j. The dig keeps the common actuator loop, so every controller reaches the fill
stop in the same state. Relief limits and the pooled flow / power screen act on tau as usual.

Fairness rule: per joint, the three laws have the same nominal -3 dB bandwidth (reference angle to
angle, J qdd = tau, continuous design). They differ only in structure:
    PD    a = k_e e + k_w edot, damping PD_ZETA (the economical boom PD)
    LQR   the same form with the damping of the B1 LQR, Q = diag(3, 1) in relief-torque units
    ADRC  a = wc^2 (r - z1) + 2 wc (rdot - z2) - z3, observer poles at WO_RATIO wc (B1)
"""

import math

import numpy as np
from omegaconf import OmegaConf
from scipy.linalg import solve_continuous_are

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as fd

JOINTS = ("swing", "boom", "arm", "bucket")
LAWS = ("pd", "lqr", "adrc")
CONFIG = "configs/j1_controllers.yaml"
DRIVEN = [0, 1, 2]  # swing, boom, arm; the bucket keeps the common actuator loop
PD_ZETA = 0.85
ADRC_ZETA = 1.0
WO_RATIO = 4.0


def _b1_lqr_zeta():
    """Damping of the B1 LQR: Q = diag(3, 1), R = 1 on u in relief units, qdd = b u.

    b = wn^2 / 0.8 with wn = 1.7 rad/s, the economical boom PD (configs/15_flex8dof_pd.yaml).
    In acceleration units a = b u this is R = 1 / b^2."""
    r = 1.0 / (1.7**2 / 0.8) ** 2
    a, b = np.array([[0.0, 1.0], [0.0, 0.0]]), np.array([[0.0], [1.0]])
    p = solve_continuous_are(a, b, np.diag([3.0, 1.0]), np.array([[r]]))
    k_e, k_w = (b.T @ p).ravel() / r
    return float(k_w / (2.0 * math.sqrt(k_e)))


LQR_ZETA = _b1_lqr_zeta()


def natural_frequency(bandwidth, zeta):
    """wn of (2 zeta wn s + wn^2) / (s^2 + 2 zeta wn s + wn^2) with the given -3 dB bandwidth."""
    a = 1.0 + 2.0 * zeta**2
    return np.asarray(bandwidth, float) / math.sqrt(a + math.sqrt(a * a + 1.0))


def design(bandwidth):
    """Gains of the three laws (acceleration units) for per-joint -3 dB bandwidths [rad/s]."""
    out = {}
    for law, zeta in (("pd", PD_ZETA), ("lqr", LQR_ZETA)):
        wn = natural_frequency(bandwidth, zeta)
        out[law] = dict(k_e=wn**2, k_w=2.0 * zeta * wn)
    wc = natural_frequency(bandwidth, ADRC_ZETA)
    out["adrc"] = dict(wc=wc, wo=WO_RATIO * wc)
    return out


def load_gains(path=CONFIG):
    """Frozen gains written by tools/j1_ctrl_tune.py."""
    cfg = OmegaConf.to_container(OmegaConf.load(path))
    gains = dict(
        bandwidth=np.asarray(cfg["bandwidth"], float), inertia=np.asarray(cfg["inertia"], float)
    )
    for law in LAWS:
        gains[law] = {name: np.asarray(v, float) for name, v in cfg[law].items()}
    return gains


class Controller:
    """One run of one controller: step() gives the held torque, observe() records the response.

    kind "baseline" keeps simulate_cycle's own law and only records."""

    def __init__(self, kind, gains, base, dt):
        if kind not in ("baseline", *LAWS):
            raise ValueError(f"unknown controller {kind!r}")
        self.kind, self.gains, self.base, self.dt = kind, gains, base, float(dt)
        self.J = gains["inertia"]
        self.z = None
        self.u_prev = np.zeros(4)
        self._tau = None
        self._impulse, self._time = np.zeros(4), 0.0
        self._seg = {}
        self._peak = np.zeros(4)
        self._final = np.zeros(4)

    def step(self, x, q_ref, qd_ref):
        """Actuator torques for the next period (None for the baseline); only DRIVEN are applied."""
        if self.kind == "baseline":
            return None
        q, qd = x[:4], x[4:8]
        if self.kind == "adrc":
            a = self._adrc(q, qd, q_ref, qd_ref)
        else:
            k = self.gains[self.kind]
            a = k["k_e"] * (q_ref - q) + k["k_w"] * (qd_ref - qd)
        self._tau = self.J * a + fd.G(q, self.base["P"])
        self._impulse, self._time = np.zeros(4), 0.0
        return self._tau.copy()

    def _adrc(self, q, qd, q_ref, qd_ref):
        wc, wo = self.gains["adrc"]["wc"], self.gains["adrc"]["wo"]
        if self.z is None:
            self.z = np.array([q, qd, np.zeros(4)], float)
        else:
            if self._time > 0:  # what the actuators really delivered (relief, pooled supply)
                self.u_prev = self.u_prev + (self._impulse / self._time - self._tau) / self.J
            for j in range(4):
                self.z[:, j] = C.observe(self.z[:, j], q[j], self.u_prev[j], self.dt, wo[j], 1.0)
        z1, z2, z3 = self.z
        self.u_prev = wc**2 * (q_ref - z1) + 2.0 * wc * (qd_ref - z2) - z3
        return self.u_prev

    def observe(self, segment, grid, states, p, ref):
        """Record one integration interval: tracking error, saturation and torque."""
        free = {k: v for k, v in p.items() if k not in ("supply", "sat")} | {"sat": False}
        err, tau, clipped = [], [], []
        for s, y in zip(grid, states, strict=True):
            applied = F.actuator_torque(s, y, p)
            err.append(ref(s)[0] - y[:4])
            tau.append(applied)
            clipped.append(F.actuator_torque(s, y, free) != applied)
        err, tau = np.array(err), np.array(tau)
        span = float(grid[-1] - grid[0])
        step = np.diff(grid)[:, None]
        if segment != "dig":
            self._impulse += (0.5 * (tau[1:] + tau[:-1]) * step).sum(axis=0)
            self._time += span
        seg = self._seg.setdefault(
            segment,
            dict(time=0.0, square=np.zeros(4), peak=np.zeros(4), saturated=np.zeros(4)),
        )
        seg["time"] += span
        seg["square"] += (0.5 * (err[1:] ** 2 + err[:-1] ** 2) * step).sum(axis=0)
        seg["peak"] = np.maximum(seg["peak"], np.abs(err).max(axis=0))
        seg["saturated"] += (np.array(clipped[1:]) * step).sum(axis=0)
        self._peak = np.maximum(self._peak, np.abs(tau).max(axis=0))
        self._final = np.abs(err[-1])

    def metrics(self):
        """Per joint and per segment: RMS / max error [deg], saturation [s], peak torque [kN m]."""

        def named(values):
            return {j: float(v) for j, v in zip(JOINTS, values, strict=True)}

        def block(parts):
            return dict(
                rms_deg=named(
                    np.degrees(
                        np.sqrt(sum(s["square"] for s in parts) / sum(s["time"] for s in parts))
                    )
                ),
                max_deg=named(np.degrees(np.max([s["peak"] for s in parts], axis=0))),
                saturation_s=named(sum(s["saturated"] for s in parts)),
            )

        return dict(
            **block(list(self._seg.values())),
            final_deg=named(np.degrees(self._final)),
            peak_torque_kNm=named(self._peak / 1000.0),
            segments={name: block([s]) for name, s in self._seg.items()},
        )


def run_flags(summary, preliminary, threshold_pct=1.5):
    """Labels of one run: preliminary until the cycle is frozen, and a share-overshoot flag."""
    share = summary.get("share")
    return dict(
        status="preliminary (cycle not frozen)" if preliminary else "final",
        share_overshoot_exceeded=None
        if share is None
        else bool(share["max_overshoot_pct"] > threshold_pct),
        max_overshoot_threshold_pct=float(threshold_pct),
    )
