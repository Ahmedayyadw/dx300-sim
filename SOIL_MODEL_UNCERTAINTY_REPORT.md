# Soil Model Uncertainty Report — Round 5 (WP04)

Date: 18 December 2026 · Target SHA: `72bae72`

## 1. Cross-Soil Sensitivity (`f_dig = 1.50` / `1.45` clay, `cartesian = True`)

| Soil | `fill_mode` | Payload (kg) | `Q_max` (L/min) | Peak link ratio | `E_gross` (kJ) | `E_neg` (kJ) | `fuel_nom` (`part35`, g) |
|---|---|---:|---:|---:|---:|---:|---:|
| `clay` (`f=1.45`) | `mouth_sweep` | **239.09** | 445.46 | 0.8644 | 402.60 | — | 61.17* |
| `clay` (`f=1.45`) | `vertical_gate` | **659.48** | 452.56 | 0.8644 | 433.47 | 251.64 | 65.37* |
| `clay` (`f=1.45`) | `projected` | **1418.53** | 442.20 | 0.8644 | 481.41 | — | 69.31* |
| `sand` (`f=1.50`) | `vertical_gate` | **834.58** | 423.91 | 0.8644 | 356.39 | 250.22 | 64.22 |
| `sand` (`f=1.50`) | `projected` | **1739.42** | 410.77 | 0.8653 | 413.17 | 252.75 | 69.17 |
| `gravel` (`f=1.50`) | `vertical_gate` | **830.59** | 488.61 | 0.8644 | 417.50 | 252.05 | 68.35 |
| `gravel` (`f=1.50`) | `projected` | **1742.24** | 493.04 | 0.8657 | 475.01 | 255.11 | 73.41 |

\* Under `SWING_PRIORITY_ROUTING` (`clay` `f=1.45` from Round 4 campaign; `clay_1.50` `vertical_gate` under `part35` gives `648.00 kg`, `432.90 kJ`, `69.49 g`).

## 2. Physical Root Cause & Downstream Impact
1. **Why the three modes diverge by up to `5.9×` (`239` vs `1419 kg` clay) and `+110%` (`831` vs `1742 kg` gravel)**:
   - `vertical_gate` drops fill to zero whenever `v_z > 0`, discarding **`45.8%`** of submerged dig time (`0.93 / 2.03 s`) during upward-submerged scooping.
   - `mouth_sweep` projects tip velocity onto the reversed straight tip-to-pivot chord `-bl` (`L3 = 1.802 m`), which is nearly orthogonal to the arc during rapid bucket curl (`q4: 0° → −70°`), severely under-counting fill (`10.5%` bucket capacity).
   - `projected` retains all forward-projected submerged sweep (`62–76%` bucket fill).
2. **Downstream coupling**:
   - **Payload**: `+108%` (`sand`), `+110%` (`gravel`), `+115%` (`clay`, `vg → proj`).
   - **Gross cycle energy**: `+11–16%` (`+48 to +58 kJ`).
   - **Surrogate diesel fuel**: `+4.0 to +5.1 g/cycle` (`+6–8%`).
   - **Peak pressure ratio**: Nearly invariant (`0.8644–0.8657`, dominated by `swing_back`).
   - **Negative work / potential hybrid recovery (`E_neg`)**: Nearly invariant (`250–255 kJ`) because the bucket dumps before empty lowering in `swing_back`!
   - **Note on parallel Evidence Handover inversion**: `audits/scientific_evidence_consolidation/ENGINEERING_EVIDENCE_HANDOVER.md:13` erroneously swaps `mouth_sweep` and `vertical_gate` (`659.48` vs `239.09`); the actual values are **`mouth_sweep = 239.09 kg`** and **`vertical_gate = 659.48 kg`**.
3. **Selection decision**: Do **not** declare any of the three modes physically correct without weighbridge quarry payload data and bucket CAD opening geometry (`EXT-1`, `EXT-6`). Carry the full bracket in UQ.
