"""Peak flow per segment with its time and the boom torque step there. Usage (repo root):
python runs/j1-handover-20261220/peaks.py <soil> <step|bumpless>"""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, ".")
import tools.j1_retime as R  # noqa: E402

soil, handover = sys.argv[1], sys.argv[2]
# optional: one factor for dig and lift_swing
factor = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
segs = ("dig", "lift_swing") if len(sys.argv) > 3 else ("dig",)
tag = f"_f{factor}" if len(sys.argv) > 3 else ""
cfg = R.retime_config()
cfg.soil = soil
rec = []
orig = R.pump_demand


def pump(q, speed, torque, p, *a):
    out = orig(q, speed, torque, p, *a)
    if np.any(torque):  # exit_s="auto" also calls this with zero torque on the reference
        rec.append((float(torque[1]), out["branch_lpm"]))
    return out


R.pump_demand = pump
ref = R.RetimedReference(R.CycleEnv(cfg).ref, factor=factor, segments=segs)
held = []
orig_stop = R.RetimedReference.stop_segment


def stop(self, *a, **k):
    held.append(self)
    return orig_stop(self, *a, **k)


R.RetimedReference.stop_segment = stop
res, tr = R.simulate_cycle(
    cfg, ref, cartesian=True, contact_parts=4, supply=R.strict_supply(0.85, 10, share=True),
    target_payload_kg=620.0, exit_phase="curl", exit_s="auto", soil_after_stop=True, post_stop_mode="rhs",
    handover=handover, record_trace=True,
)
out = Path("runs/j1-handover-20261220")
(out / f"{soil}_{handover}{tag}.jsonl").write_text(json.dumps(res) + "\n")
t = tr["t_s"]
torque = np.array([r[0] for r in rec]) / 1e3
flow = np.array([r[1] for r in rec])
total = flow.sum(1)
segments = held[0].segments if held else ref.segments
print(f"{soil} {handover}: fill_stop {res['fill_stop_s']} payload {res['payload_kg']:.1f} "
      f"residual {res['residual_J']:.1f} overshoot {res['share']['max_overshoot_pct']:.1f} "
      f"time_lost {res['share']['total_time_lost_s']:.3f} gross {res['gross_kJ']:.2f} cycle {res['cycle_s']}")
for s in res.get("handover_switches", []):
    print(f"  switch {s['segment']} t {s['t_s']:.3f} from {s['from_Nm'] / 1e3:.1f} to {s['to_Nm'] / 1e3:.1f} kNm")
for s in segments:
    m = np.where((t >= s["t_start"] - 1e-9) & (t <= s["t_end"] + 1e-9))[0]
    # a shared boundary time belongs to the segment whose control step produced the sample
    m = m[~((t[m] <= s["t_start"] + 1e-9) & (np.arange(len(m)) == 0) & (m > 0))]
    if not len(m):
        continue
    i = m[np.argmax(total[m])]
    w = (t >= t[i] - 0.01) & (t <= t[i] + 0.001)
    jump = np.abs(np.diff(torque[w])).max() if w.sum() > 1 else 0.0
    print(f"  {s['name']:11s} peak {total[i]:5.0f} at t {t[i]:7.3f} (+{t[i] - s['t_start']:.3f}) "
          f"sw/bm/arm/bk {flow[i].round()} boom tau {torque[i]:.1f} max step 10ms {jump:.1f} kNm")
