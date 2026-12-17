# Hydraulic Dual-Bank Verification — Round 5 (WP03)

Date: 18 December 2026 · Target SHA: `72bae72` · Raw archive: `runs/r5-verify/campaign.jsonl`

## 1. Exact Independent Reproduction of Round 4 Headlines (`SWING_PRIORITY_ROUTING`)

| Case | Round 4 `Q_max` | Round 5 `Q_max` | Match? | `B1` (L/min) | `B2` (L/min) | Dual `≤ 247`? |
|---|---:|---:|:---:|---:|---:|:---:|
| `sand_1.45` | 422.93 | **422.93** | EXACT | 198.72 | 320.64 | **FAIL** (`B2 > 247`) |
| `clay_1.45` | 452.56 | **452.56** | EXACT | 226.28 | 325.61 | **FAIL** (`B2 > 247`) |
| `gravel_1.50` | 488.61 | **488.61** | EXACT | 244.31 | 322.07 | **FAIL** (`B2 > 247`) |

**Verdict on Round 4's `SWING_PRIORITY_ROUTING`**: Fails individual pump-bank compliance (`B2 = 320.64–325.61 L/min > 247 L/min`) during `lift_swing` because routing 100% of boom to `P2` overloads `P2`.

## 2. Partial Boom Confluence (`PARTIAL_CONF`: `boom → [0.35, 0.65]` in `lift_swing`/`swing_back`, `50/50` in `dig`)

| Case | Solver / Contact | Strict (`0.85 / 10 kW`) | `Q_max` (L/min) | `B1` (L/min) | `B2` (L/min) | Dual `≤ 247`? | `fuel_nom` (g) |
|---|---|:---:|---:|---:|---:|:---:|---:|
| `clay_1.50_part35` | Radau / 50 ms | **PASS** | 440.01 | **220.00** | **220.00** | **PASS** | 69.49 |
| `sand_1.50_part35` | Radau / 50 ms | **PASS** | 423.91 | **214.29** | **210.79** | **PASS** | 64.22 |
| `gravel_1.50_part35` | Radau / 50 ms | **PASS** | 488.61 | **244.31** | **244.31** | **PASS** | 68.35 |
| `gravel_1.50_bdf` | **BDF** / 50 ms | **PASS** | **488.61** | **244.31** | **244.31** | **PASS** | 68.35 |
| `gravel_1.50_p4` | Radau / **12.5 ms** | — (unc.) | 489.92 | **244.96** | **244.96** | **PASS** | 68.24 |
| `sand_1.50_proj` | Radau / 50 ms | — (unc.) | 410.77 | **209.94** | **200.86** | **PASS** | 69.17 |
| `gravel_1.50_proj` | Radau / 50 ms | — (unc.) | 493.04 | **246.52** | **246.52** | **PASS** *(0.48 margin)* | 73.41 |

## 3. Conditional vs. Fully Demonstrated Feasibility
- **Conditional numerical feasibility (PROVEN)**: Under `f_dig = 1.50` (`19.80 s`) and `PARTIAL_CONF`, **all three soils** pass both strict pooled flow (`≤ 494 L/min`) AND individual pump-bank flow (`B1 ≤ 247` AND `B2 ≤ 247 L/min`), including `gravel` under `12.5 ms` contact refinement (`489.92 L/min`), exact Radau/BDF agreement (`488.61 L/min`), and `projected` fill (`493.04 L/min`, tight `0.48 L/min` per-bank margin).
- **Metering-loss trade-off**: Sharing 35% of boom back onto `P1` raises `P1`'s manifold pressure, adding `+4.02 g` surrogate fuel on `gravel_1.50` (`64.33 → 68.35 g`).
- **Fully demonstrated OEM feasibility (NOT PROVEN)**: `PARTIAL_CONF` is a provisional split matrix, not the measured DX300LCA MCV (`SP001752`) spool/confluence map (`EXT-2`). Add `PARTIAL_CONF` (or `boom → [0.35, 0.65]`) only as an opt-in diagnostic until `EXT-2` is obtained.
