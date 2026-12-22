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


class SupplyInfeasible(ValueError):
    """Shortfall rejection. str() is the legacy message; `diag` holds the limit detail."""

    def __init__(self, message, diag):
        super().__init__(message)
        self.diag = diag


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
    # flow_prop limits flow in the plant (throttle_torque), so only shaft power is allocated here.
    flow_prop = cfg.get("shortfall") == "flow_prop"
    delivered, shaft = dispatch(
        flow,
        bar,
        cfg["shaft_kw"] - auxiliary,
        np.finfo(float).max if flow_prop else min(cfg.get("max_lpm", np.inf), p["Q"] * 60000),
        cfg["efficiency"],
    )
    share = flow_prop or cfg.get("shortfall") == "share"
    if not share and cfg.get("reject_shortfall", True) and np.any(flow - delivered > 1e-8):
        flow_cap = min(cfg.get("max_lpm", np.inf), p["Q"] * 60000)
        shaft_cap = cfg["shaft_kw"] - auxiliary
        requested_kw = float((bar * flow).sum() / 600 / cfg["efficiency"])
        flow_ratio = float(flow.sum() / flow_cap)
        shaft_ratio = requested_kw / shaft_cap
        raise SupplyInfeasible(
            "Infeasible inlet flow or shaft power",
            dict(
                binding="flow" if flow_ratio >= shaft_ratio else "shaft_power",
                flow_ratio=flow_ratio,
                shaft_ratio=shaft_ratio,
                requested_lpm=float(flow.sum()),
                flow_cap_lpm=float(flow_cap),
                requested_kw=requested_kw,
                shaft_cap_kw=float(shaft_cap),
                actuator_demand_lpm=flow.tolist(),
                actuator_served_lpm=np.asarray(delivered).tolist(),
                actuator_bar=bar.tolist(),
            ),
        )
    # Flow allocation is a feasibility screen. The soft torque surrogate
    # distributes its total power budget independently of branch flow.
    limited = (
        torque
        if np.array_equal(flow, delivered)
        else _limit_power(torque, power, shaft * cfg["efficiency"] * 1000)
    )
    served_ratio = float(np.min(np.divide(delivered, flow, out=np.ones(4), where=flow > 0)))
    return dict(
        demand_lpm=flow,
        served_lpm=delivered,
        served_ratio=served_ratio,
        shaft_kw=shaft + auxiliary,
        pump_kw=shaft,
        torque=limited,
    )


# flow_prop: numerical settings, not OEM valve data.
FLOW_CEILING_MARGIN = 0.002  # aim below the cap so throttle compliance stays under it
FLOW_REF_SPEED_FLOOR = 0.01  # rad/s weight of an uncommanded actuator, so it is not frozen
THROTTLE_STIFFNESS = 1e9  # N m s/rad


def flow_ceiling(coeff, speed, v_ref, cap):
    """Speed ceilings [rad/s] that hold sum(coeff * |speed|) [L/min] at `cap`.

    Saturated actuators run at lam * |v_ref| (proportional to the commanded speed). Actuators
    already below that keep their speed and leave the flow to the others. No ceiling below the cap."""
    speed = np.abs(speed)
    if (coeff * speed).sum() <= cap:
        return np.full(speed.shape, np.inf)
    weight = np.maximum(np.abs(v_ref), FLOW_REF_SPEED_FLOOR)
    left, denom = cap, (coeff * weight).sum()
    for i in np.argsort(speed / weight):
        if speed[i] / weight[i] * denom >= left:
            break
        left -= coeff[i] * speed[i]
        denom -= coeff[i] * weight[i]
    return left / denom * weight


def throttle_torque(t, x, p):
    """Motor torque removed by the flow limit (subtract from the actuator torque)."""
    from dx300sim.flex8dof import cyl_arms

    if p.get("flow_ref") is None:
        raise ValueError("flow_prop needs p['flow_ref'] (the commanded reference)")
    speed = x[12:16]
    lever = cyl_arms(x[:4], p)
    bore, rod = p["cyl"][:, :2].T
    area = np.pi / 4 * (bore**2 - np.where(lever * speed[1:] < 0, rod**2, 0))
    coeff = np.abs(np.r_[p["Dm"] * p["ig"], lever * area]) * 60000  # L/min per rad/s
    cap = min(p["supply"].get("max_lpm", np.inf), p["Q"] * 60000) * (1 - FLOW_CEILING_MARGIN)
    ceiling = flow_ceiling(coeff, speed, p["flow_ref"](t)[1], cap)
    return THROTTLE_STIFFNESS * np.sign(speed) * np.maximum(np.abs(speed) - ceiling, 0)


# ESTIMATED / [CHECK] provisional tandem two-bank split (swing, boom, arm, bucket) -> (P1, P2).
# Represents boom/arm two-pump confluence with swing on P1 and bucket on P2. Not an OEM valve map.
PROVISIONAL_CONFLUENCE = np.array(
    [
        [1.0, 0.0],  # swing -> P1
        [0.5, 0.5],  # boom -> P1 + P2 confluence
        [0.5, 0.5],  # arm -> P1 + P2 confluence
        [0.0, 1.0],  # bucket -> P2
    ],
    dtype=float,
)

# ESTIMATED / [CHECK] segment-aware swing-priority routing (dig uses 2-pump bucket confluence;
# lift_swing/swing_back isolates swing on P1 and routes boom/arm/bucket primarily to P2).
SWING_PRIORITY_ROUTING = {
    "dig": np.array([[1.0, 0.0], [0.5, 0.5], [0.5, 0.5], [0.5, 0.5]], dtype=float),
    "lift_swing": np.array([[1.0, 0.0], [0.0, 1.0], [0.5, 0.5], [0.0, 1.0]], dtype=float),
    "dump": np.array([[1.0, 0.0], [0.5, 0.5], [0.5, 0.5], [0.5, 0.5]], dtype=float),
    "swing_back": np.array([[1.0, 0.0], [0.0, 1.0], [0.5, 0.5], [0.0, 1.0]], dtype=float),
}

# ESTIMATED / [CHECK] provisional partial boom confluence routing: routes 35% of boom to P1
# and 65% to P2 during lift_swing/swing_back (50/50 confluence in dig/dump). Achieves
# simultaneous B1<=247 and B2<=247 L/min at f_dig=1.50 across sand/clay/gravel, NOT an OEM map.
PARTIAL_CONFLUENCE_ROUTING = {
    "dig": np.array([[1.0, 0.0], [0.5, 0.5], [0.5, 0.5], [0.5, 0.5]], dtype=float),
    "lift_swing": np.array([[1.0, 0.0], [0.35, 0.65], [0.5, 0.5], [0.0, 1.0]], dtype=float),
    "dump": np.array([[1.0, 0.0], [0.5, 0.5], [0.5, 0.5], [0.5, 0.5]], dtype=float),
    "swing_back": np.array([[1.0, 0.0], [0.35, 0.65], [0.5, 0.5], [0.0, 1.0]], dtype=float),
}


def pump_demand(q, speed, torque, p, engine_rpm, bank_weights=PROVISIONAL_CONFLUENCE, n_pumps=2):
    """Per-branch and provisional dual-bank flow/displacement/power diagnostic.

    Separates powered inlet flow (torque * speed > 0) from overrunning makeup flow.
    Displacement is reported in cm³/rev per pump assuming equal speed share at engine_rpm
    and unity volumetric efficiency (ideal lower bound).
    """
    from dx300sim.flex8dof import cyl_arms

    if (
        not np.isfinite([q, speed, torque]).all()
        or not np.isfinite(engine_rpm)
        or engine_rpm <= 0
        or n_pumps < 1
    ):
        raise ValueError("Invalid kinematic or engine speed input")
    weights = np.asarray(bank_weights, dtype=float)
    if (
        weights.shape[0] != 4
        or weights.ndim != 2
        or not np.isfinite(weights).all()
        or np.any(weights < 0)
        or not np.allclose(weights.sum(axis=1), 1.0, atol=1e-9)
    ):
        raise ValueError("bank_weights must be a (4, n_banks) nonnegative row-stochastic matrix")
    lever = cyl_arms(q, p)
    if np.any(abs(lever) <= 1e-8):
        raise ValueError("Singular inlet displacement")
    bore, rod = p["cyl"][:, :2].T
    velocity = lever * speed[1:]
    area = np.pi / 4 * (bore**2 - np.where(velocity < 0, rod**2, 0))
    flow = np.abs(np.r_[speed[0] * p["Dm"] * p["ig"], velocity * area]) * 60000
    signed_w = torque * speed
    powered_mask = signed_w > 0
    power_kw = np.maximum(signed_w, 0.0) / 1000.0
    bar = np.divide(600.0 * power_kw, flow, out=np.zeros(4), where=flow > 0)
    total_lpm = float(flow.sum())
    powered_lpm = float(flow[powered_mask].sum())
    makeup_lpm = float(flow[~powered_mask].sum())
    bank_flow = flow @ weights  # L/min per bank
    bank_bar = np.array(
        [bar[weights[:, b] > 0].max() if np.any((weights[:, b] > 0) & (flow > 0)) else 0.0 for b in range(weights.shape[1])]
    )
    bank_kw = bank_bar * bank_flow / 600.0
    return dict(
        branch_lpm=flow,
        branch_bar=bar,
        branch_kw=power_kw,
        total_lpm=total_lpm,
        powered_lpm=powered_lpm,
        makeup_lpm=makeup_lpm,
        independent_kw=float(power_kw.sum()),
        common_manifold_kw=float(bar.max() * total_lpm / 600.0) if total_lpm > 0 else 0.0,
        bank_lpm=bank_flow,
        bank_bar=bank_bar,
        bank_kw=bank_kw,
        bank_total_kw=float(bank_kw.sum()),
        disp_per_pump_cc_rev=total_lpm * 1000.0 / float(engine_rpm) / float(n_pumps),
        bank_disp_cc_rev=bank_flow * 1000.0 / float(engine_rpm),
    )
