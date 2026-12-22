# Controller Energy Comparison — Round 6 (WP05–WP06)

![Nominal comparison](../../../plots/ctrl_nominal_comparison.png)

> **Evidence disclaimer:** Surrogate fuel values (`fuel_opt/nom/con`) come from `tools/j1_diesel_baseline.py` (provisional synthetic map, **NOT an OEM DE08TIS map**, `EXT-4`) under `PARTIAL_CONFLUENCE_ROUTING` (`bank_kw`, **NOT an OEM MCV map**, `EXT-2`). `recovered_kJ = 0.0` explicitly on all runs.

## Mean Energy Across 9 Passing Scenarios (Matched Payloads Within Each Scenario)

| Controller | `E_gross,exact` (kJ) | `E_neg,exact` (kJ) | `E_recovered` (kJ) | Fuel `nom` `[opt, con]` (g/cycle) | Mean RMSE (mrad) |
|---|---:|---:|---:|---|---:|
| **PD** | 429.20 | 252.24 | 0.0 | `69.23 [53.97, 84.72]` | 48.40 *(worst)* |
| **LQR** | 434.26 | 252.94 | 0.0 | `69.89 [54.62, 85.36]` | **25.87** *(best)* |
| **PID** | 443.68 | 259.89 | 0.0 | `70.62 [55.28, 86.10]` | 33.45 |
| **ADRC** | 447.41 | 264.79 | 0.0 | `71.36 [56.02, 86.83]` | 26.34 *(tightest)* |

## Critical Interpretation
1. **Do NOT mistake tracking lag for energy savings**: `PD` consumes `18.21 kJ` (`−4.1%`) less mean work than `ADRC` **solely because it sags `22.06 mrad` further below the reference** under unmodeled payload gravity.
2. **Controller differences (`±2.1 g/cycle`, `±3%`) are completely dwarfed by powertrain surrogate uncertainty (`[54, 87] g/cycle`, `±23%`)**: Claiming a fuel-saving winner among PD/PID/LQR/ADRC is **scientifically indefensible** without an OEM BSFC map (`EXT-4`) and OEM MCV routing (`EXT-2`).
3. **Pareto winner on the surrogate**: `LQR` achieves the lowest mean RMSE (`25.87 mrad`) with only `+1.2%` energy above `PD` (`434.26` vs `429.20 kJ`), while `ADRC` dominates when payload uncertainty is extreme (`clay_proj_fill`).
