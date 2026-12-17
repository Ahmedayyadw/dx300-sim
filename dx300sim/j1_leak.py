"""Isolated boom piston bypass experiments for fault audit 08, section 1.

Use flex8dof.params() with its effective dual-cylinder dimensions and ESTIMATED
bulk modulus and dead volume. Conductance is a caller-specified [CHECK] aggregate
linear bypass coefficient in m³/(s Pa). Gauge pressures, SI throughout. No valve,
relief, friction, thermal feedback or fitted machine fault severity is inferred.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class LoadHold:
    head_pa: float
    makeup_m3_s: float
    drift_m_s: float
    rod_return_m3_s: float
    heat_w: float


@dataclass(frozen=True)
class BlockedHold:
    head_pa: float
    rod_pa: float
    heat_j: float


def _geometry(p, *inputs):
    # The equivalent bore and rod already include both boom cylinders.
    bore, rod, stroke, _ = p["cyl"][0]
    if not all(math.isfinite(v) and v >= 0 for v in (bore, rod, stroke, *inputs)):
        raise ValueError("Expected finite, nonnegative inputs")
    if not (bore > rod > 0 and stroke > 0):
        raise ValueError("Invalid boom cylinder geometry")
    head = math.pi * bore**2 / 4
    return head, head - math.pi * rod**2 / 4, stroke


def load_hold(p, load_n, rod_pa, conductance_m3_s_pa):
    """Two local slow-motion limits under a compressive load and regulated rod pressure.

    At rest the supply must replace the bypass flow and the rod port drains it.
    With head supply shut, the piston instead retracts (negative drift) and part
    of the bypass fills the growing rod chamber. rod_return_m3_s refers to this
    second case. The local rate applies inside the stroke, away from end stops.
    """
    head, annulus, _ = _geometry(p, load_n, rod_pa, conductance_m3_s_pa)
    head_pa = (load_n + annulus * rod_pa) / head
    delta = head_pa - rod_pa
    if delta < 0:
        raise ValueError("This load-holding experiment requires head-to-rod flow")
    leak = conductance_m3_s_pa * delta
    drift = -leak / head
    return LoadHold(head_pa, leak, drift, leak + annulus * drift, leak * delta)


def blocked_hold(p, extension_m, head_pa, rod_pa, conductance_m3_s_pa, elapsed_s):
    """Exact linear-compliance response with both ports blocked and piston clamped.

    V_A dp_A/dt = -beta Q and V_B dp_B/dt = beta Q with Q = G (p_A - p_B).
    The clamp carries the changing reaction. The pressure difference decays
    exponentially in either direction. Heat is the integral of G (p_A - p_B)^2.
    """
    dead, beta = p["Vh"], p["beta"]
    head, annulus, stroke = _geometry(
        p, extension_m, head_pa, rod_pa, conductance_m3_s_pa, elapsed_s, dead, beta
    )
    if extension_m > stroke or dead <= 0 or beta <= 0:
        raise ValueError("Check stroke, dead volume and bulk modulus")
    va = dead + head * extension_m
    vb = dead + annulus * (stroke - extension_m)
    compliance = va * vb / ((va + vb) * beta)
    exponent = -conductance_m3_s_pa * elapsed_s / compliance
    delta = head_pa - rod_pa
    # expm1 preserves tiny transferred volumes for short sensor intervals.
    transferred = -delta * math.expm1(exponent)
    heat = -0.5 * compliance * delta**2 * math.expm1(2 * exponent)
    return BlockedHold(
        head_pa - vb / (va + vb) * transferred,
        rod_pa + va / (va + vb) * transferred,
        heat,
    )
