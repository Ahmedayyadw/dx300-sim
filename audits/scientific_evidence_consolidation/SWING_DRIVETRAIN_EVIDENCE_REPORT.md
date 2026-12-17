# Swing Drivetrain Forensic Evidence Report — WP03

**Target Machine:** Doosan DX300LCA (S/N 5001+) · **Key Conflicts Addressed:** `C04`, `C05`, `C11`, `D2`, `D6`, `EXT-3`, `EXT-5`

---

## 1. Forensic Reconciliation of Competing Swing Ratios (`129.293` vs `133.377` vs `270.0`)

All numerical checks below were verified independently in Python (`build_evidence_consolidation_csvs.py` assertions passed to `< 1e-6`):

- **Swing Motor Displacement (`E1`):** `Dm = 194.5 cm³/rev` (`3.09556 × 10⁻⁵ m³/rad`, `SP000031 p.12`, `R10 L86 DWG 10/29`). *Note:* `172.1 cm³/rev` belongs to `DX300LC-5` (wrong variant); `180.0 cm³/rev` is Simscape's generic MathWorks default!
- **Rated Swing Speed (`E1`):** `N_swing = 9.9 rpm` (`1.0367 rad/s`, `LCA Brochure p.12`, `R20 L1`).
- **Brochure Maximum Swing Torque (`E1`):** `T_oem = 10,363 kgf·m = 101.6263 kN·m` (`R20 L1`, `10,363 × 9.80665`).
- **Single-Pump Flow Delivery to Swing (`247 L/min`):** At `247 L/min` and `194.5 cm³/rev`, theoretical motor speed is $N_m = 247000 / 194.5 = \mathbf{1269.92\text{ rpm}}$ (at `95%` $\eta_v$: `1206.4 rpm`; note `1280 rpm` in `flex8dof.py` implies `248.96 L/min` or `1.008×` rated single-pump flow).

| Quantity | Python Current (`flex8dof.py:40`) | `R10` Tooth Reconstruction (`21.968 × 85/14`) | Simscape (`Excavator_Init_Params.m:117-118`) | Engineering Diagnosis |
|---|---:|---:|---:|---|
| Motor displacement $D_m$ | `194.5 cc/rev` (`E1`) | `194.5 cc/rev` (`E1`) | `180.0 cc/rev` (`E4` **WRONG**) | Simscape uses generic default. |
| Reduction ratio $i_g$ | `1280 / 9.9 = 129.2929` | `21.968 × 85/14 = 133.3771` (`+3.16%`) | **`270.0000` (`+108.8%` WRONG!)** | Simscape `270` originates from a generic MathWorks 20-t demo, NOT a DX300 variant! |
| Slew speed @ `247 L/min` ($\eta_v=1$) | `9.822 rpm` (`-0.8%` vs `9.9`) | `9.521 rpm` (`-3.8%` vs `9.9`) | `5.082 rpm` (`-48.7%` **WRONG!**) | With `133.377`, hitting `9.9 rpm` requires `N_m = 1320.4 rpm` → `256.8 L/min` (> `247 L/min` single pump!). |
| Ideal torque @ `269.683 bar` (`275 kgf/cm²`) | **`107.936 kN·m`** | **`111.346 kN·m`** | **`208.598 kN·m`** (`@ 269.7 bar`; `201.1 kN·m @ 260 bar`) | Simscape swing torque is **`2.05×`** too high! |
| Ideal torque @ `275.0 bar` (legacy Py) | `110.064 kN·m` | `113.541 kN·m` | `212.711 kN·m` | `+1.97%` unit error vs `275 kgf/cm²`. |
| Ideal torque @ `279.490 bar` (`285 kgf/cm²` surge) | `111.861 kN·m` | `115.394 kN·m` | `216.184 kN·m` | Surge discussion ceiling (`SP001751 p.12`). |
| Implied mech. eff. vs `101.626 kN·m` (`@ 269.68 bar`) | **`94.15%`** | **`91.27%`** | **`48.72%`** (`45.09%` w/ `194.5 cc`) | Both `91.3%` (realistic 2-stage planetary + slew ring!) and `94.2%` are physically credible; `45–49%` proves Simscape `270` is invalid! |
| Reflected motor inertia scaling ($i_g^2$) | `1.000×` baseline | **`1.0642×` (`+6.42%`)** | **`4.361×` (`+336.1%`!)** | `i_g^2` magnifies motor/rotor inertia & swing hydraulic stiffness $K_0 \propto i_g^2$! |

---

## 2. Origin of Each Discrepancy

1. **`270` in Simscape (`C05`, `W01-09`, `W02-05`):** Pure **unmodified MathWorks template artifact** (`Excavator_Init_Params.m:117` `swingGearRatio = 270`, line 118 `swingDisplacement = 180`, line 146 `swingPRV = 260 bar`). Must be replaced immediately.
2. **`129.293` vs `133.377` (`C05`, `D6`):**
   - `129.2929` comes from assuming `1280 rpm` motor speed ÷ `9.9 rpm` brochure slew speed (`flex8dof.py:40`).
   - `133.3771` (`R10` L93) multiplies the 2-stage planetary reduction `21.968` (`SP002028` secondary citation) by an unverified swing-pinion/slew-ring tooth ratio `85 / 14 = 6.0714`.
   - **Critical Physical Check:** While `133.377` yields a very realistic `91.27%` mechanical efficiency against `101.63 kN·m`, it predicts only `9.52 rpm` at `247 L/min` (even at `100%` $\eta_v$, and `~9.0 rpm` at `95%` $\eta_v$), falling `-4%` to `-9%` short of the brochure's `9.9 rpm` unless swing receives slight dual-pump bleed or `256+ L/min` at `2000 rpm` high-idle! Therefore **neither `129.293` nor `133.377` can be declared OEM verified** without counting the physical pinion/ring teeth or measuring motor-to-house speed ratio (`EXT-5`).
3. **Relief Pressure Spread (`269.68` vs `275.0` vs `279.49 bar`, `C04`):**
   - `269.683 bar` (`275 kgf/cm²` at `250 L/min` full-flow / cracking in `SP000031 p.12` and Scribd p. 10) vs `270–280 bar` locked service interval (`SP001751 p.26`) vs `285 kgf/cm² = 279.49 bar` surge (`SP001751 p.12`). All reflect **different test conditions** (full-flow crossover vs locked stall vs dynamic pressure surge), NOT proven separate valve stages.
4. **Swing Oil-Spring Stiffness Bug (`D2`, Fixed in Round 4 `522e6a2`):**
   - At `92a2186`, `flex8dof.py:182` never recomputed `k[0] = 2 * beta * (Dm/(2*pi))^2 / Vm * ig^2` when `beta`, `ig`, or `Vm` changed! Round 4 commit `522e6a2` fixed this by recomputing `k[0]` dynamically using explicit `Vh_swing`.
5. **Upper-Structure Swing Inertia `I1` (`C11`):**
   - Python estimates `I1 = 60,000 kg·m²` (`E4`, `±30%` uncertainty: `[45,000, 80,000] kg·m²`). Simscape's isotropic `[Ic, Ic, Ic]` link tensors add `+5,628.4 kg·m²` (`+2.65%`) spurious yaw inertia at `lift_swing` (`W01-09`).

---

## 3. Actionable Guidance for Implementation Agent
- **Safe to implement immediately:** Fix Simscape `swingDisplacement = 194.5 cc/rev`, `swingGearRatio = 129.293` (matching Python baseline), and `swingPRV = 269.683 bar`; retain Round 4 `522e6a2` dynamic `k[0]` recomputation.
- **Requires sensitivity analysis:** Sweep `ig ∈ [129.293, 133.377]`, `p_swing ∈ [269.683, 279.490] bar`, and `I1 ∈ [45,000, 80,000] kg·m²` (and remember `WS07`: test quarry swing speeds `0.70 rad/s` alongside Lab 24's slow `0.40 rad/s`!).
- **Blocked (`EXT-5`):** Switching Python default from `129.293` to `133.377` requires parts-book / physical tooth-count confirmation.
