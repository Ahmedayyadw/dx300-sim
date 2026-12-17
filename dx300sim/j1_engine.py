"""Positive-speed, firing diesel shaft model for supplied net torque and fuel data.

No DX300 map is bundled. Keep the speed, torque and accessory conventions of one
engine configuration throughout. The caller supplies a controller request and
integrates shaft speed, stopping at either edge of the measured speed range.
The model excludes fuel cut, external motoring, stall, restart and transients
in combustion. It is unsuitable for evaluating fuel from a rated point alone.
"""

from dataclasses import dataclass

import numpy as np


def fuel_rate_kg_s(brake_w: float, bsfc_g_kwh: float) -> float:
    """At positive load, kg/s = (g/kWh) (J/s) / (1000 g/kg × 3.6e6 J/kWh)."""
    if not np.isfinite([brake_w, bsfc_g_kwh]).all() or min(brake_w, bsfc_g_kwh) <= 0:
        raise ValueError("BSFC requires positive finite brake power and specific consumption")
    return float(brake_w / 3.6e9 * bsfc_g_kwh)


@dataclass(frozen=True)
class EnginePoint:
    torque_nm: float
    unserved_nm: float  # request minus achievable engine torque, not hydraulic shortfall
    alpha_rad_s2: float
    brake_w: float
    pump_w: float
    aux_w: float
    fuel_kg_s: float


def _positive(values, shape):
    a = np.array(values, dtype=float, copy=True)
    if a.shape != shape or not np.isfinite(a).all() or np.any(a <= 0):
        raise ValueError(f"Expected positive finite table of shape {shape}")
    a.flags.writeable = False
    return a


class DieselMap:
    """A full-load torque envelope, BSFC grid and separate unloaded fuel curve.

    Each row is one speed. Columns are positive fractions of full-load torque
    at that speed, ending at unity. ESTIMATED interpolation between observations
    is linear along speed and load. Below the first loaded column interpolate
    mass flow from the measured no-load consumption at the same speed, since
    BSFC has a zero denominator at idle. Supply explicit provenance for the map.
    """

    def __init__(self, *, speed_rad_s, max_torque_nm, load_fraction, bsfc_g_kwh, idle_kg_s, source):
        n, m = np.size(speed_rad_s), np.size(load_fraction)
        self.speed = _positive(speed_rad_s, (n,))
        self.load = _positive(load_fraction, (m,))
        if (
            n < 2
            or m < 2
            or np.any(np.diff(self.speed) <= 0)
            or np.any(np.diff(self.load) <= 0)
            or self.load[-1] != 1
        ):
            raise ValueError("Need increasing speed and load axes ending at full load")
        if not isinstance(source, str) or not source.strip():
            raise ValueError("Missing data source")
        self.source = source
        self.limit = _positive(max_torque_nm, (n,))
        self.idle = _positive(idle_kg_s, (n,))
        self.bsfc = _positive(bsfc_g_kwh, (n, m))

    def point(self, speed_rad_s, request_nm, pump_nm, aux_nm, inertia_kg_m2) -> EnginePoint:
        """Evaluate J dω/dt = torque − pump load − additional auxiliaries.

        All torques and inertia are referred to the engine shaft. Exclude from
        aux_nm accessories already deducted in the published net torque curve.
        A load exceeding delivered torque decelerates the shaft. No extrapolation.
        """
        if not np.isfinite([speed_rad_s, request_nm, pump_nm, aux_nm, inertia_kg_m2]).all():
            raise ValueError("Nonfinite shaft input")
        if not self.speed[0] <= speed_rad_s <= self.speed[-1]:
            raise ValueError("Speed outside supplied map")
        if min(request_nm, pump_nm, aux_nm) < 0 or inertia_kg_m2 <= 0:
            raise ValueError("Expected nonnegative torques and positive inertia")

        limit = np.interp(speed_rad_s, self.speed, self.limit)
        torque = min(request_nm, limit)
        fraction = torque / limit
        # Interpolate only the two adjacent speed rows at the requested fraction.
        high = max(1, np.searchsorted(self.speed, speed_rad_s))
        rows = slice(high - 1, high + 1)
        loaded = max(fraction, self.load[0])
        bsfc = np.interp(
            speed_rad_s,
            self.speed[rows],
            [np.interp(loaded, self.load, row) for row in self.bsfc[rows]],
        )
        fuel = fuel_rate_kg_s(speed_rad_s * limit * loaded, bsfc)
        if fraction < self.load[0]:
            idle = np.interp(speed_rad_s, self.speed, self.idle)
            fuel = idle + (fuel - idle) * fraction / self.load[0]
        return EnginePoint(
            torque_nm=torque,
            unserved_nm=request_nm - torque,
            alpha_rad_s2=(torque - pump_nm - aux_nm) / inertia_kg_m2,
            brake_w=torque * speed_rad_s,
            pump_w=pump_nm * speed_rad_s,
            aux_w=aux_nm * speed_rad_s,
            fuel_kg_s=fuel,
        )
