"""Lab B1 + R1: PD vs LQR vs ADRC on 100 unseen moves, 4 payload variants (tools/b1_final.sh outputs)."""
import csv
import os

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FILES = [("PD", "rl/b1_pd_new100_variants.csv"), ("LQR", "rl/b1_lqr_new100_variants.csv"), ("ADRC", "rl/b1_adrc_new100_variants.csv")]
rows = []
for name, f in FILES:
    path = os.path.join(HERE, f)
    if not os.path.exists(path):
        continue
    r = list(csv.DictReader(open(path)))
    for v in ("baseline", "fill_half", "fill", "dump"):
        x = [a for a in r if a["variant"] == v]; e = np.array([float(a["err_boomtip_cm"]) for a in x])
        rows.append(dict(controller=name, variant=v, n=len(x), miss20_pct=100*np.mean(e > 20), err_mean_cm=e.mean(),
                         err_p95_cm=np.percentile(e, 95), E_mech_kJ=np.mean([float(a["E_mech_kJ"]) for a in x]),
                         E_pump_kJ=np.mean([float(a["E_pump_kJ"]) for a in x]),
                         p_max_bar=max(float(a["p_boom_max_bar"]) for a in x),
                         buckettip_max_cm=max(float(a["err_buckettip_cm"]) for a in x)))
with open(os.path.join(HERE, "rl/b1_summary.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader()
    w.writerows([{k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()} for r in rows])
for r in rows:
    print(f"{r['controller']:5s} {r['variant']:10s} miss {r['miss20_pct']:4.1f}%  err {r['err_mean_cm']:5.2f}  p95 {r['err_p95_cm']:5.2f}  "
          f"E {r['E_mech_kJ']:6.1f}  Epump {r['E_pump_kJ']:6.1f}  pmax {r['p_max_bar']:5.0f}")
