"""Lab B1: summary of the tuning sweep (tools/b1_tune.sh) -> one row per controller setting and payload."""
import csv
import glob
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
pattern = sys.argv[1] if len(sys.argv) > 1 else "logs/b1_tune_*.csv"
print(f"{'setting':22s} {'payload':>7s} {'miss20%':>7s} {'err cm':>7s} {'p95 cm':>7s} {'E kJ':>7s} "
      f"{'Epump kJ':>8s} {'pmax bar':>8s} {'tip max cm':>10s}")
for f in sorted(glob.glob(os.path.join(ROOT, pattern))):
    rows = list(csv.DictReader(open(f)))
    name = os.path.basename(f)[8:-4]
    for v in sorted({r["variant"] for r in rows}):
        r = [x for x in rows if x["variant"] == v]
        e = np.array([float(x["err_boomtip_cm"]) for x in r])
        print(f"{name:22s} {v[6:]:>7s} {100*np.mean(e > 20):7.1f} {e.mean():7.2f} {np.percentile(e, 95):7.2f} "
              f"{np.mean([float(x['E_mech_kJ']) for x in r]):7.1f} {np.mean([float(x['E_pump_kJ']) for x in r]):8.1f} "
              f"{max(float(x['p_boom_max_bar']) for x in r):8.1f} {max(float(x['err_buckettip_cm']) for x in r):10.2f}")
