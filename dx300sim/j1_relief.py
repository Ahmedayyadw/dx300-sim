"""Isolated local chamber with explicit discharge. No OEM valve calibration."""

from math import isfinite
from typing import NamedTuple


class Balance(NamedTuple):
    rate_pa_s: float
    makeup_m3_s: float
    discharge_m3_s: float
    relief_w: float


def chamber(pressure_pa, port_m3_s, swept_m3_s, compliance_m3_pa, crack_pa, slope_m3_s_pa):
    """Fixed compliance C, storage C p²/2 and ideal zero-gauge tank.

    Signed port inflow and positive geometric expansion give C dp/dt =
    port - swept + makeup - discharge. Linear post-crack conductance is
    ESTIMATED. Supply the measured slope and opening pressure separately.
    Stop integration at the zero-pressure event and restart with makeup.
    Variable compliance and finite tank/backpressure require a new balance.
    """
    if (
        not all(
            map(
                isfinite,
                (pressure_pa, port_m3_s, swept_m3_s, compliance_m3_pa, crack_pa, slope_m3_s_pa),
            )
        )
        or pressure_pa < 0
        or min(compliance_m3_pa, crack_pa, slope_m3_s_pa) <= 0
    ):
        raise ValueError("Invalid chamber or relief input")
    discharge = slope_m3_s_pa * max(pressure_pa - crack_pa, 0.0)
    net = port_m3_s - swept_m3_s - discharge
    makeup = max(-net, 0.0) if pressure_pa == 0 else 0.0
    return Balance((net + makeup) / compliance_m3_pa, makeup, discharge, pressure_pa * discharge)
