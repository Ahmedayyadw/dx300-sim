# Hydraulic Feasibility Report — Round 4 (WP01)

Date: 17 December 2026 · Branch: `feat/round-04-closure` · Raw archive: `runs/r4-closure/campaign.jsonl`

## 1. Root Cause of `gravel` `dig_1.35` Abort (`D7`)

Round 3 showed `dig_1.35` passed strict pooled supply (`494 L/min`, `147 kW` net, `eta = 0.85`, `aux = 10 kW`) on `clay` and `sand`, but aborted on `gravel` at `k = 56, t0 = 2.8000 s`.  
Unconstrained replay of `gravel` at `f = 1.35` revealed the exact limiting constraint:
- **Peak pooled flow**: **`526.21 L/min`** at `t = 2.875 s` (**exceeds `494 L/min` by `+32.21 L/min`**).
- **Peak independent hydraulic power**: `65.55 kW` at `t = 6.430 s` (well below the `116.45 kW` cap at `eta = 0.85, aux = 10 kW`).
- **Physical cause**: Cohesionless `gravel` (`c = 0, ca = 0`) offers less initial cutting resistance than cohesive `clay`, allowing faster arm/bucket acceleration and higher volumetric flow demand.

## 2. Multi-Soil Retiming & Swing-Priority Routing Results

All runs use `cartesian_tip_force = True`, strict shared supply (`147 kW` net, `eta = 0.85`, `aux = 10 kW`, `494 L/min`, `reject_shortfall = True`), and `SWING_PRIORITY_ROUTING` (`dig`: boom/arm/bucket 50/50 confluence; `lift_swing`/`swing_back`: swing → P1, boom → P2, arm 50/50).

| Case | Soil | `f_dig` | `T` (s) | Strict feasible | `Q_max` (L/min) | `B1` (L/min) | `B2` (L/min) | Payload (kg) | Gross (kJ) | Exact (kJ) | Quad bias (J) |
|---|---|---:|---:|:---:|---:|---:|---:|---:|---:|---:|---:|
| `base_18s_frozen` (control) | clay | 1.00 | 18.00 | **FAIL** | 600.97 | 262.82* | 430.10* | 629.47 | 432.66 | — | — |
| `clay_1.45_vg_strict` | clay | 1.45 | 19.60 | **PASS** | 452.56 | **226.28** | 325.61 | 659.48 | 433.47 | 433.46 | +6.28 |
| `sand_1.45_vg_strict` | sand | 1.45 | 19.60 | **PASS** | 422.93 | **198.72** | 320.64 | 840.74 | 356.58 | 356.57 | +11.80 |
| `gravel_1.45_vg_strict` | gravel | 1.45 | 19.60 | **FAIL** | 470.14† | 235.07† | 235.07† | 787.85† | 106.09† | 106.09† | +1.13† |
| **`gravel_1.50_vg_strict`** | **gravel** | **1.50** | **19.80** | **PASS** | **488.61** | **244.31** | 322.07 | 830.59 | 417.50 | 417.48 | +18.98 |

\* `PROVISIONAL_CONFLUENCE` (bucket on P2 alone). † Partial trace before abort at `k = 62, t0 = 3.1000 s (dig)`.

## 3. Key Findings
1. **Common 3-soil pooled-feasible factor**: **`f_dig = 1.50` (`T = 19.80 s`, `+1.80 s` vs 18 s)** is the first tested dig-only retiming factor that passes strict pooled supply across all three soils (`clay`, `sand`, `gravel`) without artificially increasing pump capacity.
2. **Dual-bank routing trade-off (`EXT-2`)**:
   - Under `SWING_PRIORITY_ROUTING` (boom 100% P2 during `lift_swing`), `B1` drops **below `247 L/min`** on every passing case (`198.72–244.31 L/min`), and `B2` drops below `247 L/min` during `dig` (`244.31 L/min`).
   - However, during `lift_swing`, routing 100% of boom to P2 pushes `B2` to `320.64–325.61 L/min > 247`. Because total `lift_swing` demand is `426.47 L/min ≤ 494`, a proportional partial confluence (`boom ≈ [0.35, 0.65]`) is mathematically feasible for both banks, confirming that the actual OEM MCV spool/confluence curve (`EXT-2`) governs per-pump feasibility.
