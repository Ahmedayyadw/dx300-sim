# Verified Reproduction Commands (`REPRODUCTION_COMMANDS.md`)

**Repository:** `/home/ahmed/ahmed/dx300-sim` · Branch: `codex/j1-corrections`  
**Verified Anchors:** `70163d6b0795e60c3447e6c9f85862e2fd86018e` (WS01–WS09 baseline) and `414306ae1b8bad5eb7bb33ab13d68ac741895d35` (post-Codex re-verification).  
**Safety Policy:** All commands below are short, read-only/local-sandbox CPU diagnostics (seconds to ~3 min). Zero long RL training, zero 100-move sweeps, zero tracked file mutations.

---

## 1. Environment & Git State Verification
```bash
cd /home/ahmed/ahmed/dx300-sim
source .venv/bin/activate
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 DX300_WANDB=0
git rev-parse HEAD
git status -s --untracked-files=no
python -c "import dx300sim.flex8dof as f; print(f.__file__)"
```
- **Observed at `70163d6`:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`, only `runs/runs.csv` dirty.
- **Observed at `414306a`:** `414306ae1b8bad5eb7bb33ab13d68ac741895d35`, doc/handover files modified by Codex.

---

## 2. Pytest Verification Suites
```bash
# Full baseline suite (executed at 70163d6: 224 passed, 4 warnings in 142.66 s)
.venv/bin/pytest -q -ra

# Codex post-fix targeted verification subset (executed at 414306a: 59 passed, 0 warnings in 134.26 s)
.venv/bin/pytest -q \
  tests/test_j1_energy_audit.py tests/test_j1_p0.py tests/test_j1_relief.py \
  tests/test_j1_engine.py tests/test_j1_leak.py tests/test_j1_ml.py \
  tests/test_j1_moments.py tests/test_j1_replay_guards.py tests/test_j1_screen.py

# Official local verification harness (Radau + BDF cross-check; creates temp dir under runs/)
tools/j1_verify_local.sh quick
tools/j1_verify_local.sh bdf
```

---

## 3. Independent Audit Reproductions (E3 Proofs)

### 3.1 P0/P1 Soil Adhesion & Sticky-Clay Crash (`W01-03`, `W04-01`, `NEW-02`)
```bash
PYTHONPATH=. .venv/bin/python - <<'PY'
from dx300sim import soil as S
clay = S.SOILS["clay"]
print("Standard clay d=0.2, a=45:", S.fee_force(0.2, 45.0, clay))
sticky = S.Soil("sticky_soft_clay", 1800.0, 10e3, 15.0, 10.0, 10e3)
try:
    print(S.fee_force(0.1, 10.0, sticky))
except ValueError as e:
    print("REPRODUCED NEW-02:", e)
PY
```
- **Observed at `414306a`:** Standard clay returns `H = 17,487.55 N, V = 4,424.71 N` (`+4002 / -4002 N` face adhesion restored); sticky soft clay at `10°` still raises `ValueError: No admissible nonnegative cutting force`.

### 3.2 Clay Payload Collapse (`-57.1%`) & Dig Flow Shortfall (`W02-01`, `W03-03`, `NEW-01`)
```bash
PYTHONPATH=. .venv/bin/python -m tools.j1_screen
PYTHONPATH=. .venv/bin/python -m tools.j1_verify
```
- **Observed at `70163d6`:** `j1_screen`: clay first exceeds `494 L/min` at `0.975 s`, peak `611.45 L/min`, `104.44 kW`; `j1_verify`: `485.998 kJ`, `1,467.763 kg` payload, `0.07910 rad` RMS, `-0.857 J` residual.
- **Observed at `414306a` (`docs/j1_corrections.md` + `verify_414306a.py`):** `j1_screen`: clay first exceeds `494 L/min` at `0.900 s`, peak `600.981 L/min`, `0.803081 L` unmet volume (`1.21656×` uniform time stretch); `j1_verify`: `432.655 kJ`, **`629.469 kg` payload (`-57.1%`)**, `0.034841 rad` RMS, **`-22.369 J` residual (`26×` jump)**.

### 3.3 `stiffness_gradient` Spline Smoothness & `pin_forces()` Moment Leak (`W01-04`, `W04-02`, `W05-03`, `NEW-03`)
```bash
PYTHONPATH=. .venv/bin/python - <<'PY'
import math, numpy as np
from scipy.optimize import brentq
from dx300sim import flex8dof as F, flex8dof_pins as P
p = F.params(relief=True, bucket_L=1.802)
p["elastic_gradient"] = True; p["strict_geometry"] = True
q_lo = np.array([0.0, 0.2, math.radians(-85.0001), -0.5])
q_hi = np.array([0.0, 0.2, math.radians(-84.9999), -0.5])
print("Knot jump |dg3| [Nm]:", abs(F.stiffness_gradient(q_hi, q_hi+0.01, p)[2] - F.stiffness_gradient(q_lo, q_lo+0.01, p)[2]))
q2_lo = brentq(lambda q2: F.boom_cyl(q2, p)[0] - 2.010, -1.5, 0.5)
q_edge = np.array([0.0, q2_lo + 2e-7, -1.5, -0.5])
print("Boundary q2_min+2e-7 sg2 [Nm]:", F.stiffness_gradient(q_edge, q_edge+0.01, p)[1])
q_m = np.array([0.0, 0.3, -1.4, -0.6]); th_m = q_m + np.array([0.0, 0.008, -0.008, 0.012])
x_m = np.r_[q_m, np.zeros(4), th_m, np.zeros(4)]
print("pitch_couples elastic (NOT inside pin_forces()) [Nm]:", np.round(P.pitch_couples(x_m, p)[0], 3))
PY
```
- **Observed at `414306a`:** Knot jump `0.000100 N·m` (was `4.23 N·m`); boundary `sg2 = -19,678.0 N·m` (was `ValueError`); `pitch_couples` = `[1583.505, 18.063, -545.339] N·m` (separate from `pin_forces()`).

### 3.4 Standalone Engine/Leak/Relief Coupling Check & Synthetic ML Audit (`NEW-04`, `W08-01..03`)
```bash
PYTHONPATH=. .venv/bin/python -c "
src = open('dx300sim/flex8dof.py').read()
for mod in ('j1_engine', 'j1_leak', 'j1_relief'):
    print(mod, 'coupled in flex8dof.py:', mod in src)
"
.venv/bin/python ml/01_fault_iforest.py
```
- **Observed at `414306a`:** All three (`j1_engine`, `j1_leak`, `j1_relief`) print `False`; `ml/01_fault_iforest.py` prints `historical false alarms (316, 324)` and revised synthetic `{'healthy': 324, 'false_alarms': 5, 'fpr': 0.0154, 'droop_recall': 0.5455, 'pulse_recall': 1.0}` and `0 / 200` on 6 proxy stress sets.

### 3.5 Bibliography Contamination & Research CSV Citation Check (`W04-04`, `W09-01`, `NEW-05`)
```bash
grep -nE 'morphine|GLOSA|V2X|Zotero|noauthor' paper/refs.bib | head -n 20
grep -nE '13134110|SP001749\.pdf[0-9]' docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv
```
- **Observed at `414306a`:** Confirms 12 unrelated `paper/refs.bib` entries (`anderson_maturation_1975` rat morphine + 11 V2X/GLOSA + local `/home/ahmed/Zotero/` paths) and 3 defective lines (`26, 33, 34`) in `RESEARCH_IMPLEMENTATION_TRACEABILITY.csv`.

### 3.6 Preserved Scratch Verification Scripts
Located in `/home/ahmed/.gemini/antigravity/brain/ccf060f4-236b-4872-b1f3-8af508e501d9/scratch/`:
- `verify_414306a.py` — Independent re-audit of Codex `4621642..414306a`
- `build_registers.py` — Generator/validator for `FINDINGS_REGISTER.csv`, `EVIDENCE_REGISTER.csv`, `PARAMETER_VERIFICATION.csv`, `VALIDATION_MATRIX.csv`
- `build_scientific_csvs.py` — Generator/validator for `CRITICAL_DEFECT_REGISTER.csv`, `PARAMETER_EVIDENCE_REGISTER.csv`, `PARAMETER_CONFLICT_REGISTER.csv`, `LABORATORY_VALIDITY_MATRIX.csv`
- Plus per-workstream scripts (`ws01_*` .. `ws08_*`) documented with full reproduction recipes inside `01_MECHANICAL_AUDIT.md` through `08_FAULT_DETECTION_AUDIT.md`.
