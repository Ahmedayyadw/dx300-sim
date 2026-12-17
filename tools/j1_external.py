"""Recompute Linjama et al. (2024) loader signals, CC BY 4.0, doi:10.5281/zenodo.10639199.

This is a unit, sign and integration check on external data. The provider derives
flows from piston velocities and areas. It is not a DX300 measurement.
"""

import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.io import loadmat

SHA256 = "1eb3beae85909cb7daa9c831d4c2f1de04731e7490ed7fa4c0e6bb200c803998"


def channel(group, key, unit, t):
    signal = group[key]
    data = np.asarray(signal["Data"])
    if signal["Unit"] != unit or data.shape != t.shape or not np.isfinite(data).all():
        raise ValueError(f"Invalid {key}, expected {unit} on original grid")
    return data


def work(t, pump, period):
    if (
        t.ndim != 1
        or len(t) < 2
        or period <= 0
        or not np.isfinite(t).all()
        or not np.allclose(np.diff(t), period, rtol=0, atol=1e-10)
    ):
        raise ValueError("Invalid loader time base")
    p = channel(pump, "pP", "Pa", t)
    q = channel(pump, "FlowEstimate", "m3/s", t)
    power = p * q
    supplied = channel(pump, "HydraulicPowerEstimate", "W", t)
    error = abs(supplied - power)
    return dict(
        samples=len(t),
        seconds=t[-1] - t[0],
        hydraulic_kJ=np.trapezoid(power, t) / 1000,
        published_kJ=np.trapezoid(supplied, t) / 1000,
        max_difference_W=error.max(),
    )


def check(path):
    with path.open("rb") as data:
        if hashlib.file_digest(data, "sha256").hexdigest() != SHA256:
            raise ValueError("Expected original Short_Y_cycle_data.mat")
    d = loadmat(path, simplify_cells=True)["Data"]
    t = d["t"]
    pump = d["WorkPump"]
    result = work(t, pump, d["SamplingPeriod"])
    result["flagged_samples"] = int(np.count_nonzero(channel(pump, "ErrorFlag", "-", t)))
    q = sum(
        channel(d[valve], port, "m3/s", t)
        for valve in ("LiftValve", "TiltValve")
        for port in ("Q_PA", "Q_PB")
    )
    result["max_flow_delta_m3_s"] = abs(q - channel(pump, "FlowEstimate", "m3/s", t)).max()
    for name in ("LiftCylinder", "TiltCylinder", "StabilizerCylinder"):
        c = d[name]
        mechanical = channel(c, "F", "N", t) * channel(c, "v", "m/s", t)
        hydraulic = sum(
            channel(c, "p" + side, "Pa", t) * channel(c, "Q_" + side, "m3/s", t)
            for side in ("A", "B")
        )
        result[name] = dict(
            max_difference_W=abs(mechanical - hydraulic).max(),
            positive_kJ=np.trapezoid(np.maximum(mechanical, 0), t) / 1000,
            negative_kJ=np.trapezoid(np.maximum(-mechanical, 0), t) / 1000,
        )
    return result


if __name__ == "__main__":
    print(json.dumps(check(Path(sys.argv[1])), indent=2))
