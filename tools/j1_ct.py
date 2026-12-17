"""Optional CT-1. Add rigid-body coupling feedforward to the L26 boom loop."""

import numpy as np

from dx300sim import flex8dof_dyn as D
from tools.j1_checks import CFG, start, write


class ComputedBoom:
    def __init__(self, pd, ref, dt, *, legacy_preview=False):
        self.legacy_preview = legacy_preview
        self.base = pd
        self.k_ref, self.kp, self.kd = pd.k_ref, pd.kp, pd.kd
        self.actuator_loop = pd.actuator_loop
        self.dt = dt
        self.ref = ref
        self.times = [
            k * dt
            for k in range(round(ref.T / dt))
            if ref.segment_at(k * dt + 1e-9)["name"] != "dig"
        ]
        self.reset()

    def reset(self):
        self.index = 0

    def boom(self, x, qr, vr, p):
        t = self.times[self.index]
        q0, v0 = self.ref(t)
        if not np.array_equal(q0, qr) or not np.array_equal(v0, vr):
            raise ValueError("Unexpected L26 call schedule")
        self.index += 1
        if self.legacy_preview:
            acceleration = (self.ref(t + self.dt)[1] - vr) / self.dt
        else:
            acceleration = (vr - self.ref(max(0, t - self.dt))[1]) / self.dt
        q, v = x[:4], x[4:8]
        extra = D.M(q, p["P"]) @ acceleration + D.h(q, v, p["P"])
        return self.base.boom(x, qr, vr, p) + extra[1]


if __name__ == "__main__":
    from tools.j1_energy import cycle

    run = start("ct")
    rows = []
    for soil in CFG.soils:
        rows.extend(cycle((soil, "total", CFG.swing_bar[0]), "ct"))
    write("ct", rows)
    run.finish(
        {"soils": len(CFG.soils), "peak_boom_deg": float(max(r["peak_boom_deg"] for r in rows))}
    )
