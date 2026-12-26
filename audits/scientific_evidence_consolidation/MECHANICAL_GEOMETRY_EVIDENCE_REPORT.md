# Mechanical Geometry and Mass Properties Evidence Report — WP04

**Target Machine:** Doosan DX300LCA (S/N 5001+, `6.245 m` boom, `3.100 m` arm, `1.27 m³` GP bucket)  
**Key Conflicts Addressed:** `C06`, `C07`, `C08`, `C09`, `C11`, `C12`, `C15`, `C16`, `C17`, `EXT-1`, `EXT-5`

---

## 1. Strict Separation: OEM Verified Dimensions vs. Reconstructed / Surrogate Geometry

| Component | OEM Verified (`E1` — Safe) | Reconstructed / Surrogate (`E4/E5` — Unverified) | Critical Discrepancy & Consequence |
|---|---|---|---|
| **Boom (`L1`, mass)** | `L1 = 6.245 m` (`SP002026 p.13`), `m1 = 2,330 kg` (`SP002026 p.14`) | `lc1 = 2.90 m`, `Ic1 = 7,572.5 kg·m²` (`mL²/12`), `Bpin/Cref` pins, `2,250 kg` Scribd lead (`C06`) | `2,330 kg` takes precedence over unhashed Scribd `2,250 kg`; full inertia tensor unknown. |
| **Arm (`L2`, mass)** | `L2 = 3.100 m` (`SP002026 p.13`), `m2 = 1,050 kg` (`SP002026 p.14`) | **Design A pin chain = `2.9705 m`** (`-129.5 mm`, `-4.18%`!), `lc2 = 1.30 m`, `Ic2 = 840.9 kg·m²` | Design A pins cannot close `2.345 m` closed-length lead and fail connected L23 reach/depth (`C08`). |
| **Bucket (`L3`, `w`, mass, cap.)** | Heaped cap. `1.27 m³` (`LCA p.15`), `w = 1.334 m` (`Dx300.pdf`) | `L3 = 1.802 m` (ISO fit) vs `1.600 m` (P1/B1); `m3 = 1,120 kg` (`LC-5` match) vs `1,090` lead; `w = 1.442 m` (`C15`); `lc3 = 0.70 m` fixed under `2,286 kg` payload! | `1,120 kg` mislabeled `OFFICIAL` in `paper/`; omitted axial roll inertia (`505.1 kg·m²` full = `54.8%` of `Ic3`); `L3` is fitted, not validated (`C09`). |
| **Cylinders (bore/rod/stroke)** | Boom `2×(140/95×1440)`, Arm `150/105×1755`, Bucket `140/90×1150 mm` (`LCA p.13`) | Closed lengths `2.010/2.984/1.665 m` (Design A mid-stroke) vs Scribd `2.000/2.345/1.710 m`; Simscape strokes `1450/1500/1000 mm` (**WRONG**, `C12`) | Python bores/rods/strokes match LCA `E1`; Simscape strokes are `-255 mm` (arm) & `-150 mm` (bucket) wrong; closed lengths unresolved (`C08`). |
| **Cylinder Masses (`1,080 kg`)** | `2×260 + 340 + 220 = 1,080 kg` (`SP002026 p.14`) | **Currently `0 kg` in 8-DOF dynamics!** Barrel/rod mass splits & CoGs unpublished. | **`-19.35%` missing real front mass** (`-24.0%` relative to `4,500 kg` modeled); biases boom gravity torque & regeneration low by `~12–18%` (`C17`). |
| **Boom Foot & Joint Limits** | None published for DX300LCA | Foot `(0.120, 1.850) m`, arm `[-160, -30]°`, bucket `[-145, 47]°` — borrowed from non-peer-reviewed **DX300LC-5 preprint** (`Shahna 2026`) | Old lower limits over-stroke Design A by `+254 / +238 mm`; bucket 4-bar hits toggle (`a4 = 0`) at `+29.286°` and branch flip at `+51.1°` (`W01-02`). |
| **Upper / Lower / Operating Mass** | `29,300 kg` (`LCA p.12`), `29,600 kg` (`p.1`), `29,200 kg` shipping (`SP002026 p.14`); counterweight `5,300`, turntable `7,700`, lower `10,660 kg` | `I1 = 60,000 kg·m²` (`±30%`); fixed base (**`TIP-1` tipping absent**; WS01 estimates over-side SF `≈ 1.26` at reach B). | `300 kg` OEM internal conflict (`C16`); cannot certify tipping stability or lift charts (`ISO 10567`) until `EXT-5`. |

---

## 2. Working Envelope & Minimum Digging Reach `L` Forensic Proof (`R03` + `L23`)

Direct audit of `R03` (L87–124) reconciled with `SP002026 p.13`, `LCA p.15`, and `rl/j1_inverse.csv` proves why connected-stroke L23 fails:

| Arm Variant | `A` Max Reach (m) | `B` Ground Reach (m) | `C` Max Depth (m) | `F` Max Height (m) | `G` Pin Height (m) | `L` Min Ground Reach (m) |
|---|---:|---:|---:|---:|---:|---:|
| `2,500 mm` Short Arm (`SP002026` / LCA) | — | — | — | — | — | **`+1.995` / `+1.975`** |
| **`3,100 mm` Std Arm (`SP002026` / LCA)** | **`10.745`** | **`10.550`** | **`7.380` / `7.360`** | **`10.310` / `10.330`** | **`8.855` / `8.845`** | **`+0.625` / `+0.595`** |
| `3,750 mm` Long Arm (`SP002026` / LCA) | — | — | — | — | — | **`-0.305` / `-0.350`** |
| **J1 Connected Stroke Model (`Design A`, `L3=1.802`)** | `10.985` (`+2.24%`) | `10.827` (`+2.62%`) | `7.629` (`+3.38%`) | `10.278` (`-0.31%`) | `8.739` (`-1.31%`) | **`+2.576` (`+312.2%` FAIL!)** |

- **Geometric Proof:** The **negative** `L` (`-305 mm` / `-350 mm`) for the `3.75 m` arm proves `L` is the signed horizontal coordinate from the **slew center axis** to the tooth tip when fully crowded back under the boom foot. A longer arm swings further back *past* the slew axis (`L < 0`). Our Design A arm cylinder bottoms out at `q3 = -129.9°` (instead of `~-155°` to `-160°`), trapping the tooth at `+2.576 m`!
- **Identifiability Proof (`rl/j1_rank.csv`):** Fitting 6 geometry unknowns (`3` closed lengths, `L3`, `r0`, `z0`) to 4 held-in brochure dims (`A, C, G, L`) has data Jacobian rank **`4 / 6`** (`cond = 198.3` even on all 6 dims) and misses held-out `F` by **`-591 mm` (`-5.73%`)**. Therefore **no optimization fit can replace physical pin metrology (`EXT-1`)**.

---

## 3. Uncertainty-Aware Mechanical Parameter Manifest (For Global LHS UQ — `Lab 29`)

| Parameter Group | Nominal Value | Recommended UQ Range (Distribution) | Dominant Sensitivity Output |
|---|---|---|---|
| Boom / Arm / Bucket mass | `2330 / 1050 / 1120 kg` | `[2250, 2335]`, `[1030, 1070]`, `[1090, 1120]` (Uniform) | Static gravity torque, boom pressure |
| Front cylinder mass inclusion | `0 kg` (legacy) vs `1,080 kg` (OEM) | Discrete `{0, 1080 kg}` split 50/50 barrel/rod | Boom lift work (`+12–18%`), regen potential |
| Link axial CoMs (`lc1, lc2, lc3`) | `2.90 / 1.30 / 0.70 m` | `±15%` (Truncated Normal), + payload-shifted `lc3` | Gravity FF error, pin moments |
| Link pitch inertias `Ic` & `I1` | `mL²/12`; `I1 = 60,000 kg·m²` | `±25%` (`Ic`); `[45,000, 80,000]` (`I1`) | Flexible modes, swing torque & ADRC margins |
| Bucket radius `L3` & width `w` | `1.802 m`; `1.334 m` | `[1.60, 1.91] m`; `[1.334, 1.442] m` | Digging resistance, fill volume, working range |
| Pin coordinates & closed lengths | Design A surrogate | **Discrete/Blocked (`EXT-1`)** — do NOT randomize unclosed 4-bars | Envelope (`A, B, C, L`) & mechanical advantage |
