"""Steady shared supply bounds, no assumed storage or regenerative credit."""

import numpy as np

KGF_CM2_PA = 98066.5
SWING_FULL_FLOW_TEST_PA = 275 * KGF_CM2_PA
# Dimensional normalization only. The LCA brochure rates net power at 147 kW.
POWER_REFERENCE_W = (494 / 60000) * (330 * KGF_CM2_PA)


def dispatch(flow, pressure, shaft_kw, max_lpm, efficiency):
    """Proportional delivery under pooled flow and independent branch pressure.

    flow [L/min] and pressure [bar] are positive inlet demands on the last axis.
    This optimistic independent-pressure bound neglects spool losses.
    """
    q, p = np.broadcast_arrays(flow, pressure)
    if (
        not np.isfinite([shaft_kw, max_lpm, efficiency]).all()
        or not (0 < efficiency <= 1 and shaft_kw > 0 and max_lpm > 0)
        or not np.isfinite([q, p]).all()
        or np.any(q < 0)
        or np.any(p < 0)
    ):
        raise ValueError("Need finite nonnegative forward supply demands")
    kw = (p * q).sum(axis=-1) / 600 / efficiency
    ratio = np.maximum(1, np.maximum(q.sum(axis=-1) / max_lpm, kw / shaft_kw))
    return q / ratio[..., None], kw / ratio


def _limit_power(torque, power, budget):
    """Diagnostic equal power ceiling. Small demands retain full torque at reversal."""
    if power.sum() <= budget:
        return torque.copy()
    for count, watts in enumerate(np.sort(power)):
        ceiling = budget / (len(power) - count)
        if watts >= ceiling:
            break
        budget -= watts
    return torque * np.divide(
        ceiling, power, out=np.ones_like(power, dtype=float), where=power > ceiling
    )


def regulated_drive(torque, speed, shaft_kw, efficiency):
    """Power-only destroking approximation. Preserve opposing torque without recovery."""
    if (
        not np.isfinite([torque, speed]).all()
        or not np.isfinite([shaft_kw, efficiency]).all()
        or shaft_kw <= 0
        or not 0 < efficiency <= 1
    ):
        raise ValueError("Invalid engine or pump")
    watts = torque * speed
    capacity = 1000 * shaft_kw * efficiency
    return _limit_power(torque, np.maximum(watts, 0), capacity)


def supply_state(q, speed, torque, p):
    """Ideal pooled inlet allocation. Unserved displacement is infeasible without storage.

    Positive branches share pump capacity. Overrunning branches demand make-up
    flow at zero gauge pressure and supply no power credit. Torque derating
    alone cannot enforce kinematic continuity, so strict mode rejects shortfall.
    """
    from dx300sim.flex8dof import cyl_arms

    cfg = p["supply"]
    if not p["sat"] or not np.isfinite([q, speed, torque]).all():
        raise ValueError("Shared supply requires relief and finite inputs")
    lever = cyl_arms(q, p)
    if np.any(abs(lever) <= 1e-8):
        raise ValueError("Singular inlet displacement")
    bore, rod = p["cyl"][:, :2].T
    velocity = lever * speed[1:]
    area = np.pi / 4 * (bore**2 - np.where(velocity < 0, rod**2, 0))
    flow = np.abs(np.r_[speed[0] * p["Dm"] * p["ig"], velocity * area]) * 60000
    power = np.maximum(torque * speed, 0)
    bar = np.divide(0.6 * power, flow, out=np.zeros(4), where=flow > 0)
    auxiliary = cfg.get("auxiliary_kw", 0.0)
    if not np.isfinite(auxiliary) or auxiliary < 0:
        raise ValueError("Invalid auxiliary load")
    delivered, shaft = dispatch(
        flow,
        bar,
        cfg["shaft_kw"] - auxiliary,
        min(cfg.get("max_lpm", np.inf), p["Q"] * 60000),
        cfg["efficiency"],
    )
    if cfg.get("reject_shortfall", True) and np.any(flow - delivered > 1e-8):
        raise ValueError("Infeasible inlet flow or shaft power")
    # Flow allocation is a feasibility screen. The soft torque surrogate
    # distributes its total power budget independently of branch flow.
    limited = (
        torque
        if np.array_equal(flow, delivered)
        else _limit_power(torque, power, shaft * cfg["efficiency"] * 1000)
    )
    return dict(
        demand_lpm=flow,
        served_lpm=delivered,
        shaft_kw=shaft + auxiliary,
        pump_kw=shaft,
        torque=limited,
    )
