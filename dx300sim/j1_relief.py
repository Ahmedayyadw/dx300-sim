"""Isolated local chamber with explicit discharge. No OEM valve calibration."""

from math import isfinite
from typing import NamedTuple


class Balance(NamedTuple):
    rate_pa_s: float
    makeup_m3_s: float
    discharge_m3_s: float
    relief_w: float


def chamber(pressure_pa, port_m3_s, swept_m3_s, compliance_m3_pa, crack_pa, slope_m3_s_pa, *, strict=True):
    """Fixed compliance C, storage C p²/2 and ideal zero-gauge tank.

    Signed port inflow and positive geometric expansion give C dp/dt =
    port - swept + makeup - discharge. Linear post-crack conductance is
    ESTIMATED. Supply the measured slope and opening pressure separately.
    Stop integration at the zero-pressure event and restart with makeup.
    When strict=False (for implicit ODE trial evaluations such as Radau),
    negative trial pressures are evaluated at p_eff = 0.0 so the solver does
    not abort before reaching the terminal cavitation event.
    """
    if (
        not all(
            map(
                isfinite,
                (pressure_pa, port_m3_s, swept_m3_s, compliance_m3_pa, crack_pa, slope_m3_s_pa),
            )
        )
        or (strict and pressure_pa < 0)
        or min(compliance_m3_pa, crack_pa, slope_m3_s_pa) <= 0
    ):
        raise ValueError("Invalid chamber or relief input")
    p_eff = max(pressure_pa, 0.0)
    discharge = slope_m3_s_pa * max(p_eff - crack_pa, 0.0)
    net = port_m3_s - swept_m3_s - discharge
    makeup = max(-net, 0.0) if p_eff == 0.0 else 0.0
    return Balance((net + makeup) / compliance_m3_pa, makeup, discharge, p_eff * discharge)


def integrate_chamber(
    t_span,
    p0_pa,
    port_fn,
    swept_fn,
    compliance_m3_pa,
    crack_pa,
    slope_m3_s_pa,
    *,
    method="Radau",
    rtol=1e-7,
    atol=1e-4,
    max_step=float("inf"),
):
    """Integrate chamber pressure and relief heat safely across cavitation (p = 0).

    Uses strict=False inside the ODE RHS so implicit solvers (Radau/BDF) do not
    crash on negative trial pressures, while enforcing a terminal zero-pressure
    event and clamping stored pressure at p >= 0.
    """
    import numpy as np
    from scipy.integrate import solve_ivp

    if p0_pa < 0 or not isfinite(p0_pa):
        raise ValueError("Initial pressure must be finite and nonnegative")

    def ode(t, y):
        bal = chamber(
            y[0], port_fn(t), swept_fn(t), compliance_m3_pa, crack_pa, slope_m3_s_pa, strict=False
        )
        return [bal.rate_pa_s, bal.relief_w]

    def hit_zero(t, y):
        return y[0]

    hit_zero.terminal = True
    hit_zero.direction = -1

    t_start, t_end = float(t_span[0]), float(t_span[1])
    sol = solve_ivp(
        ode,
        (t_start, t_end),
        [float(p0_pa), 0.0],
        method=method,
        events=hit_zero if p0_pa > 0 else None,
        rtol=rtol,
        atol=atol,
        max_step=max_step,
    )
    if not sol.success:
        raise RuntimeError(f"Chamber integration failed: {sol.message}")
    cavitated = bool(sol.t_events and len(sol.t_events[0]) > 0)
    t_out = sol.t
    p_out = np.maximum(sol.y[0], 0.0)
    h_out = sol.y[1]
    if cavitated and t_out[-1] < t_end:
        # Hold/resume from p = 0.0 with strict=False (makeup sustains p = 0 until net inflow > 0).
        sol2 = solve_ivp(
            ode,
            (float(t_out[-1]), t_end),
            [0.0, float(h_out[-1])],
            method=method,
            rtol=rtol,
            atol=atol,
            max_step=max_step,
        )
        if not sol2.success:
            raise RuntimeError(f"Post-cavitation chamber integration failed: {sol2.message}")
        t_out = np.concatenate([t_out, sol2.t[1:]])
        p_out = np.concatenate([p_out, np.maximum(sol2.y[0, 1:], 0.0)])
        h_out = np.concatenate([h_out, sol2.y[1, 1:]])
    return dict(t=t_out, pressure_pa=p_out, relief_heat_j=h_out, cavitated=cavitated)
