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
    max_step=None,
    switch_times=(),
):
    """Integrate chamber pressure and relief heat safely across cavitation (p = 0).

    Uses strict=False inside the ODE RHS so implicit solvers (Radau/BDF) do not
    crash on negative trial pressures, enforces terminal zero-pressure events on
    every piecewise segment (supporting repeated cavitation), defaults max_step to
    (t_end - t_start) / 200 to prevent adaptive steppers from skipping short port
    pulses, and splits integration at caller-supplied switch_times to avoid tight-
    tolerance stalls on discontinuous port steps.
    """
    import numpy as np
    from scipy.integrate import solve_ivp

    if p0_pa < 0 or not isfinite(p0_pa):
        raise ValueError("Initial pressure must be finite and nonnegative")
    t_start, t_end = float(t_span[0]), float(t_span[1])
    if not (isfinite(t_start) and isfinite(t_end) and t_end > t_start):
        raise ValueError("Expected finite increasing t_span")
    h_max = (t_end - t_start) / 200.0 if max_step is None else float(max_step)
    if not isfinite(h_max) or h_max <= 0:
        h_max = float("inf")

    def hit_zero(t, y):
        return y[0]

    hit_zero.terminal = True
    hit_zero.direction = -1

    knots = sorted({t_start, t_end, *(float(s) for s in switch_times if t_start < float(s) < t_end)})
    t_parts, p_parts, h_parts = [np.array([t_start])], [np.array([float(p0_pa)])], [np.array([0.0])]
    cavitated = p0_pa == 0.0
    p_cur, h_cur = float(p0_pa), 0.0

    for a, b in zip(knots[:-1], knots[1:], strict=True):
        t_cur = a
        # Small right-offset on switch knots evaluates the incoming branch consistently.
        eps = 1e-12 * max(1.0, abs(a))
        while t_cur < b - 1e-15:
            t_bias = eps if (t_cur == a and a > t_start) else 0.0

            def ode(t, y, tb=t_bias, ta=a):
                te = t + tb if t == ta else t
                bal = chamber(
                    y[0], port_fn(te), swept_fn(te), compliance_m3_pa, crack_pa, slope_m3_s_pa, strict=False
                )
                return [bal.rate_pa_s, bal.relief_w]

            sol = solve_ivp(
                ode,
                (t_cur, b),
                [p_cur, h_cur],
                method=method,
                events=hit_zero if p_cur > 0 else None,
                rtol=rtol,
                atol=atol,
                max_step=h_max,
            )
            if not sol.success and "spacing between numbers" in sol.message:
                # Implicit solvers can stall on an unannounced step discontinuity; try fallback.
                for fb in ("BDF", "Radau", "DOP853"):
                    if fb == method:
                        continue
                    sol = solve_ivp(
                        ode,
                        (t_cur, b),
                        [p_cur, h_cur],
                        method=fb,
                        events=hit_zero if p_cur > 0 else None,
                        rtol=rtol,
                        atol=atol,
                        max_step=h_max,
                    )
                    if sol.success:
                        break
            if not sol.success:
                raise RuntimeError(f"Chamber integration failed: {sol.message}")
            hit = bool(sol.t_events and len(sol.t_events[0]) > 0)
            cavitated = cavitated or hit
            t_parts.append(sol.t[1:])
            p_seg = np.maximum(sol.y[0, 1:], 0.0)
            h_seg = sol.y[1, 1:]
            if hit and len(p_seg):
                p_seg[-1] = 0.0
            p_parts.append(p_seg)
            h_parts.append(h_seg)
            t_cur = float(sol.t[-1])
            p_cur = 0.0 if hit else float(max(sol.y[0, -1], 0.0))
            h_cur = float(sol.y[1, -1])
            if not hit:
                break

    return dict(
        t=np.concatenate(t_parts),
        pressure_pa=np.concatenate(p_parts),
        relief_heat_j=np.concatenate(h_parts),
        cavitated=cavitated,
    )
