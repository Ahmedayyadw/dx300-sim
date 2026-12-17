"""Check accepted dig samples against optimistic pooled flow and net power bounds.

Use both sides of held command changes. Do not feed the screening result back
into the solver or count solver trial evaluations as trajectory observations.
"""

import numpy as np

from dx300sim import flex8dof as F
from dx300sim.j1_cycle_env import CycleEnv
from dx300sim.j1_hydraulics import supply_state
from tools.j1_protocol import config

NET_KW = 147.0  # LCA brochure p12 SAE J1349. Optimistic all-to-pump ceiling.


def demand(t, x, p):
    return inspect_sample(t, x, p)[:2]


def inspect_sample(t, x, p):
    if "supply" in p:
        raise ValueError("Screen unconstrained requests only")
    torque = F.actuator_torque(t, x, p)
    w = x[12:]
    ideal = dict(shaft_kw=NET_KW, efficiency=1.0, reject_shortfall=False)
    d = supply_state(x[:4], w, torque, dict(p, supply=ideal))
    flow = d["demand_lpm"]
    kw = np.maximum(torque * w, 0) / 1000
    # Hypothetical single common pressure, including makeup. No routing claim.
    bar = np.divide(600 * kw, flow, out=np.zeros(4), where=flow > 0)
    request = F.actuator_torque(t, x, dict(p, sat=False))
    link = F.spring_torque(*x.reshape(4, 4), p)
    lo, hi = F.relief_limits(x[:4], p)
    return (
        flow.sum(),
        kw.sum(),
        bar.max() * flow.sum() / 600,
        np.any(request != torque),
        max(link / np.where(link >= 0, hi, lo)),
    )


def time_budget(t, flow, limit_lpm):
    """Fixed actuator path only. Stretch overloaded intervals without speeding others."""
    from tools.j1_duty import excess

    if not np.isfinite(limit_lpm) or limit_lpm <= 0:
        raise ValueError("Invalid flow ceiling")
    extra_l = excess(t, flow, limit_lpm) / 60
    return extra_l, extra_l * 60 / limit_lpm, max(1, max(flow) / limit_lpm)


def screen(factor):
    c = config()
    c.rtol /= factor**2
    c.atol /= factor**2
    data = []

    def record(t, x, p):
        data.append((t, *inspect_sample(t, x, p)))

    env = CycleEnv(c, sample_observer=record)
    env.samples *= factor
    env.reset(seed=c.seed)
    while env.ref.segment_at(env.i * env.dt + 1e-9)["name"] == "dig":
        env.step([0])
    t, flow, power, common, clipped, ratio = np.array(data).T
    print(
        "hypothetical_common_peak_kw",
        max(common),
        "clipped_samples",
        sum(clipped),
        "peak_link_ratio",
        max(ratio),
    )
    limit = env.base["Q"] * 60000
    # Exact same boundary time on both sides of each hold.
    times = np.linspace(0, env.i * env.dt, env.i * env.samples + 1)
    index = np.arange(env.i)[:, None] * env.samples + np.arange(env.samples + 1)
    grid = times[index].ravel()
    np.testing.assert_allclose(t, grid, atol=1e-12, rtol=0)
    print("excess_L, local_extra_s, uniform_stretch", time_budget(grid, flow, limit))
    i = np.argmax(flow > limit)
    if flow[i] > limit:
        print("first_shortfall", data[i])
    print(
        "grid_s",
        env.dt / env.samples,
        "rtol",
        c.rtol,
        "t_end",
        t[-1],
        "peak_lpm",
        flow.max(),
        "peak_kW",
        power.max(),
        "drive_kJ",
        env.work,
    )
    for label, values, limit in [("flow", flow, env.base["Q"] * 60000), ("power", power, NET_KW)]:
        above = t[values > limit]
        print(label, "first_above_s", above[0] if len(above) else None)
    return env.x


if __name__ == "__main__":
    coarse = screen(1)
    fine = screen(2)
    print("max_end_angle_delta_rad", np.max(abs(fine[:4] - coarse[:4])))
