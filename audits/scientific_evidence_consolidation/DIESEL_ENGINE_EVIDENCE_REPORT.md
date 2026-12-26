# Diesel Engine Scientific Foundation Report — WP05

**Target Engine:** Doosan **DE08TIS** (6-cylinder inline, `8,071 cm³`, 4-stroke, water-cooled, turbocharged & air-to-air intercooled, direct injection, mechanical/e-EPOS governed)  
**Reconciled Commits:** `4621642` (`dx300sim/j1_engine.py`), `3384457` (`tools/j1_diesel_baseline.py`), Round 4 `538412f` (clean speed-boundary termination fixing `D9`)  
**Key Conflicts Addressed:** `C01`, `C02`, `C10`, `C20`, `D9`, `EXT-4`

---

## 1. Verified OEM Specifications vs. Unverified / Missing Engine Data

| Quantity | Verified Value (`E1`) | Competing / Unverified Values | Status & Scientific Boundary |
|---|---|---|---|
| **Engine Family & Disp.** | **DE08TIS**, `8,071 cm³` (`SP002026 p.17`, `LCA p.12`) | `DL08` (`7,640 cc`, DX300LC; **erroneously cited in `R17 L4`**); `DL08P/V` (`202 kW`, LC-5/-7) | **OEM verified (`E1`)** — Reject `DL08` / `DL08P/V` completely (`C10, C20`). |
| **Rated Net Power** | **`147.0 kW` (`197 hp` SAE J1349) / `200 PS` (`147.10 kW`) @ `1,900 rpm`** (`198.97 rad/s`, `738.81 N·m`) | `146 kW` net / `151 kW` gross (inaccessible Comreivic PDF, `C01`) | **OEM verified (`E1`)** — Use `147.0 kW` net as optimistic ceiling (`[146, 151] kW` spread). |
| **Maximum Torque** | **`86 kgf·m = 843.37 N·m` @ `1,300 rpm`** (`136.14 rad/s`, `14.15%` torque reserve) | `90 kgf·m = 882.60 N·m` (`+4.65%`, Comreivic); WP09 confirmed DE08TIS industrial suffixes span `85–92 kgf·m` (`833–902 N·m`) | **Contradicted (`C02`)** — Pair `843.37 N·m` with `147 kW` brochure; propagate `+4.65%` in sensitivity. |
| **Idle Speeds** | Low idle `980 ± 20 rpm`; High idle `2,050 ± 60 rpm` (`R16 L31`, `SP001751 p.17` `1950/2000 rpm` mode checks) | None | **OEM verified (`E1`)** for speed range; governor droop slope is unpublished (`E4`). |
| **Rated-Point BSFC** | **`165 g/(PS·h) = 224.34 g/kWh`** @ `200 PS` (`1900 rpm`) → `33.0 kg/h` (`~39.5 L/h` @ `0.835 kg/L`), `37.6%` BTE (`LCA p.5`) | WP09 confirmed DE08TIS family minimum BSFC hovers near `213–214 g/kWh` (`156–158 g/PS·h`) near peak torque | **Single OEM point ONLY (`E1`)** — **NEVER extrapolate a full verified BSFC map from one point!** |
| **2D BSFC Surface, Idle Fuel, Inertia & Auxiliaries** | **MISSING (`EXT-4`)** — Zero published 2D speed×load BSFC map, zero unloaded idle fuel flow, zero flywheel inertia `J_eng`, zero cooling-fan/alternator/AC duty curve, zero turbo-lag transient fuel map | Surrogate brackets in `tools/j1_diesel_baseline.py` (`idle = 0.45–0.90 g/s`, `aux = 0–15 kW`, `J = 1.8–3.5 kg·m²`, `bsfc_scale = 0.70–1.35`) | **Unverified Surrogate (`E4`)** — Strictly bounded sensitivity tool, never OEM truth. |

---

## 2. Non-Extrapolation Principle & Quantitative Uncertainty Analysis

1. **Why Single-Point BSFC Fails on Excavator Digging Cycles:**
   - At `147 kW` rated power, `224.34 g/kWh` gives `39.5 L/h`. However, on the retimed `19.25 s` clay digging cycle (`dig_1.35_cart_strict`), mean brake shaft power is only **`~34–60 kW`** (`23–41%` engine load factor!).
   - By Willans-line diesel physics ($\dot{m}_f = \dot{m}_{f,0}(\omega) + P_b / (\eta_\text{ind} Q_\text{LHV})$, `Heywood 2018`), constant friction mean effective pressure (FMEP) + parasitic fan/pilot drag pushes effective cycle BSFC up from `224.3 g/kWh` to **`260–285 g/kWh`** (`+16%` to `+27%` above rated BSFC).
2. **Reconciliation of Independent Surrogate Fuel Estimates (WS03 Willans vs Round 4 `tools/j1_diesel_baseline.py`):**
   - **Round 4 `dig_1.35_cart_strict` (`637.9 kg` clay, `19.25 s`, `bank_kw` 2-bank LS):** `E_hyd = 674.2 kJ`, `E_brake = 749.4 / 947.4 / 1,153.2 kJ` (`optimistic / nominal / conservative`), fuel = **`54.4 / 69.2 / 84.3 g/cycle`** = **`12.18 / 15.49 / 18.88 L/h`** (`eff. BSFC = 261–263 g/kWh`), **0.000 s torque limiting**, max droop `16.3–18.7 rpm`.
   - **WS03 Independent Willans Surrogate (`1,467.8 kg` clay, `18.00 s` pre-exit-cutoff):** `E_brake = 808–1,335 kJ`, fuel = **`13.5 / 18.1 / 24.0 L/h`** (`eff. BSFC = 261.7 g/kWh`).
   - **Cross-Check Agreement:** Both independent methodologies converge on **`~261–263 g/kWh` effective cycle BSFC** and confirm an irreducible **`±25–35%` epistemic fuel uncertainty** dominated by (a) valve-bank metering loss (`+56%` / `+242 kJ` from `ind_kw` to `bank_kw`), (b) auxiliary fan/pilot load (`0–15 kW`), and (c) unmeasured idle/part-load BSFC curvature.
3. **Round 3 Defect `D9` Closed in Round 4 `538412f`:** Round 3 caught that `tools/j1_diesel_baseline.py:224` silently clamped $\omega$ at `850 rpm` on extreme overload (`400 kW`), injecting `-912.6 kJ` phantom energy. Round 4 commit `538412f` fixed this by terminating integration cleanly at the speed-map boundary.

---

## 3. Defensible Provisional Engine Modeling Rules for Implementation
- **Safe to use:** Brochure anchors (`147 kW @ 1900`, `843.37 N·m @ 1300`, `224.34 g/kWh` rated), clean boundary termination (`538412f`), and energy-closed `DieselMap` shaft ODE ($|E_\text{res}| \le 0.01\text{ J}$).
- **Mandatory bracketing:** Always report **all three** surrogate brackets (`optimistic / nominal / conservative`) AND clearly separate `ind_kw`, `bank_kw`, and `common_kw` power channels.
- **Hard scientific prohibition:** Never claim verified L/h fuel burn, emissions, or `2–5%` controller fuel savings until measured `DE08TIS` J1939 fuel-flow / dynamometer maps (`EXT-4`) and `SP001752` valve routing (`EXT-2`) are acquired.
