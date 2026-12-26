# Hydraulic Pump Forensic Evidence Report — WP02

**Target Machine:** Doosan DX300LCA (S/N 5001+) · **Reconciled Commits:** `92a2186` (`codex/j1-corrections`) & `d1a8b22` (`feat/round-04-closure`)  
**Key Conflicts Addressed:** `C03`, `C13`, `C19`, `D5`, `D7`, `EXT-2`

---

## 1. Pump Identity & Conflicting Suffixes (`C19`)

| Evidence Source | Model Code | Pump Type | Classification | Notes |
|---|---|---|---|---|
| Doosan Shop Manual `SP000068 p.6` (`SHA256: affdc8d0`) | **`K5V140DT-1C9R-9N01`** | Kawasaki tandem bent/swash axial-piston | **E1 (Primary OEM Diagram)** | Identification drawing in 950106-00075E; regulator suffix `-9N01`. |
| `R10` L76 (`K1012341`, supplier catalogs) | **`K5V140DTP1N9R-9N07-V`** | Kawasaki tandem (`P` = PTO/gear-pump mount) | **E5 (Secondary Catalog)** | Different regulator suffix `-9N07-V`; likely reflects serial-number or pilot-pump PTO revision. |
| `DX300LC-5` News Specsheet p. 10 | `Flutek K5V140DTP1NFR-9N39-V` | Licensed Kawasaki-type (`138 cc/rev`) | **E1 (Wrong Variant — LC-5)** | **Do NOT transfer** to DX300LCA (`1800 rpm` rating). |
| Simscape `Excavator_Init_Params.m:152` | Generic `maxPumpDisp = 525 cc/rev` | Lossless unregulated block @ `2000 rpm` | **E4 (Invalid Default)** | `1.875×` larger than `2 × 140 cc`; drives `288–544 kW` power violations. |

**Forensic Conclusion:** Both primary and aftermarket sources agree on the **Kawasaki K5V140DT/DTP tandem 2-section axial-piston frame** (`140 cm³/rev` nominal frame per section, `280 cm³/rev` total). However, the exact regulator suffix (`-9N01` vs `-9N07-V`) determines the KR3H/KR3G torque-control spring preload and EPPR gain and remains **Unresolved (`C19`)** pending a physical nameplate photo (`EXT-2`).

---

## 2. Geometric vs. Effective Displacement & Dimensional Checks (`C03`)

Let $N_\text{eng} = 1900\text{ rpm}$ ($\omega = 198.9675\text{ rad/s}$), $p_\text{main} = 330\text{ kgf/cm}^2 = 32.361945\text{ MPa}$ (`323.62 bar`), $p_\text{boost} = 350\text{ kgf/cm}^2 = 34.323275\text{ MPa}$ (`343.23 bar`), and rated delivery $Q_\text{rated} = 2 \times 247 = 494.0\text{ L/min}$ ($8.2333 \times 10^{-3}\text{ m}^3/\text{s}$):

| Quantity | Formula | `140 cc/rev` Frame (`E1` Kawasaki) | `131 cc/rev` Lead (`E5` Scribd) | `525 cc/rev` Simscape (`E4` Wrong) | Physical Assessment |
|---|---|---:|---:|---:|---|
| Ideal geometric delivery (`1900 rpm`) | $2 V_g N / 1000$ | **`532.00 L/min`** | `497.80 L/min` | `1050.0 L/min` (@ `2000 rpm`) | K5V140 frame max is `532 L/min` (`266/section`). |
| Apparent delivery ratio | $494 / Q_\text{geom}$ | **`0.9286` (92.86%)** | **`0.9924` (99.24%)** | `0.4705` | **`99.24%` is unphysical** as full-load axial-piston $\eta_v$ (typically `92–96%` new, `88–93%` aged @ high $p$). Proves **`131 cc/rev` is an effective / swashplate-stopped catalog rating**, NOT geometric displacement at $\eta_v = 1$. |
| Hydraulic corner power (`323.62 bar`) | $p_\text{main} Q_\text{rated} / 600$ | **`266.447 kW`** | `266.447 kW` | `566.33 kW` (`@ 1050 L/min`) | `266.45 kW` is **`1.813×`** DE08TIS net power (`147.0 kW`). |
| Max pooled flow @ `323.62 bar` (`147 kW`) | $600\,\eta_p (P_\text{net} - P_\text{aux}) / p_\text{main}$ | **`272.54 L/min`** (`\eta_p=1, aux=0`) / **`215.96 L/min`** (`\eta_p=0.85, aux=10 kW`) | Same | Unbounded | Hyperbolic P-Q destroking (`e-EPOS` cross-sensing) is mandatory above `~155–175 bar`. |
| Kawasaki K5V pressure rating (`K` p. 6) | Catalog limit | `34.3 MPa` rated / `39.2 MPa` peak | Same | `400 bar` fcnPRV | Matches DX300LCA `32.36` normal / `34.32 MPa` boost. |

**Key Engineering Finding (Reconciled with Round 4 `CONVENTIONAL_BASELINE_REPORT.md`):** On the retimed `dig_1.35_cart_strict` cycle (`19.25 s`, `Q_max = 476.72 L/min`, `484.87` at `25 ms`), required pooled displacement at `1900 rpm` is **`125.45 cc/rev` (`127.60 cc/rev` @ `25 ms`) per pump** — which sits cleanly inside **both** the `131 cc/rev` and `140 cc/rev` candidates!

---

## 3. Pump Regulation, Efficiency, Dual-Bank Power Sharing & Bucket Confluence

1. **e-EPOS Regulation Architecture (`SP000068`, `SP001751`, `SP002030 pp.57–58`, `E1`):**
   - **Cross-sensing total-horsepower control:** Each section's swashplate reacts to the sum $(p_1 + p_2)/2$ so total pump torque stays inside the DE08TIS net torque envelope (Power mode `~100%`, Standard mode `~85%`).
   - **Negative control (open-center MCV):** Neutral bypass pressure signals destroking to minimum standby displacement when joysticks are centered.
   - **EPPR speed-sensing feedback:** Two service high-idle check points exist (`2000 rpm / 250 mA / 3.67 bar` Power; `1950 rpm / 400 mA / 15 bar` Standard, `SP001751 p.17`), which **do NOT define a continuous current-to-pressure curve** (`EXT-2`).
   - **Blank OEM P-Q worksheet:** `SP001751 p.24` lists test pressures `100 / 135 / 180 / 240 / 320 kgf/cm²` (`98.1 / 132.4 / 176.5 / 235.4 / 313.8 bar`), but the flow columns are **blank** (`E1` gap).
2. **Dual-Bank Routing & Bucket Confluence (`PROVISIONAL_CONFLUENCE` & Round 4 `6aab233`):**
   - `SP001752` (hydraulic schematic) is missing (`EXT-2`). Under provisional routing (swing → P1, boom 50/50, arm 50/50, bucket → P2 alone), Round 4 proved `B2` peaks at **`336.35 L/min > 247 L/min`** even on pooled-feasible `dig_1.35` (`476.72 L/min`), and moving from independent-branch (`432.2 kJ`) to 2-bank load-sensing (`674.2 kJ`) adds **`+242.0 kJ` (`+56%`)** valve-metering loss!
   - Round 4 commit `6aab233` added swing-priority routing (`swing -> P1`, non-swing rebalanced across `P1/P2`) and Round 3 (`D7`) proved `dig_1.35` **still fails strict supply on `gravel`** even with dynamic 50/50 bucket confluence (`EXT-2` + soil-specific retiming required).
3. **Auxiliary Pilot Gear Pump (`E1`):** `15 cm³/rev @ 1900 rpm = 28.5 L/min` @ `40 kgf/cm² = 39.23 bar` → **`1.863 kW` hydraulic** (`2.329 kW` shaft @ `0.80` eff.). Must remain separate from the `494 L/min` main pump pool.

---

## 4. Justified Parameter Ranges for the Implementation Agent (WP02 Handover)

| Parameter | Recommended Baseline | Justified Sensitivity Range | Classification | Implementation Rule |
|---|---|---|---|---|
| Pooled max delivery $Q_{\max}$ | **`494.0 L/min`** (`247/bank`) | `[480, 494] L/min` (aged wear) | **OEM verified (`E1`)** | Keep `reject_shortfall=True` default; enforce per-bank `≤ 247 L/min` diagnostic. |
| Per-section displacement $V_g$ | **`140.0 cm³/rev`** frame (`131` eff. cap) | **`[131.0, 140.0] cm³/rev`** | **Contradicted (`C03`)** | Never infer $\eta_v$ from `494/Q_geom`; fix Simscape `525 cc/rev`. |
| Overall pump efficiency $\eta_p$ | **`0.85`** (full/mid load) | **`[0.78, 0.90]`** (drops to `0.60` at `<25%` disp.) | **Literature (`E2/E4`)** | Use bracketed sweeps (`optimistic/nominal/conservative`); never set `1.0`. |
| Volumetric efficiency $\eta_v$ | **`0.93`** (`@ 200 bar`) | **`[0.88, 0.95]`** (pressure-slip dependent) | **Literature (`E2/E4`)** | Model slip $Q_\text{slip} = C_s p$ when two-chamber hydraulics are coupled. |
| Rated shaft speed $N_\text{rated}$ | **`1900 rpm`** (`198.97 rad/s`) | `[1700, 2000] rpm` (mode/droop) | **OEM verified (`E1`)** | Enforce speed-map bounds cleanly (fixed in Round 4 `538412f`). |
| Valve-bank routing | `PROVISIONAL_CONFLUENCE` | Test both `P2-only` & `50/50` bucket confluence + `swing_priority` | **Provisional (`E4`)** | Report `ind_kw`, `bank_kw`, and `common_kw` side by side until `SP001752` (`EXT-2`). |
