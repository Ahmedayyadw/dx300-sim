# DX300 Digital Twin — Independent Scientific Verification Round 3

Date: 17 December 2026 · Target SHA: `92a2186cffed5dfdbc1d9f9f62d5234641f26db0` (`codex/j1-corrections`)  
Isolated verification worktree: `/home/ahmed/.gemini/antigravity/scratch/dx300-sim-verify-r3` · Branch: `verify/round-03`  
Primary repo status: **Untouched** (zero files edited on `codex/j1-corrections`).

> [!NOTE]
> **Independence & Provenance Disclosure:** This verification round was executed adversarially in an isolated git worktree (`verify/round-03`) from first principles and reproduced every defect directly with fresh probes. For strict governance transparency, note that this same conversation session also authored commits `3ea5c54..92a2186` earlier in the thread; a separate fresh reviewer session should still sign off before any formal release or thesis submission.

## 1. Evidence Recovered

Located and read locally (all `R01–R22` primary-body exports were already completed at `23:18` tonight by the deep audit; zero Drive calls required):
- `audits/comprehensive_verification/RESEARCH_ROUNDS_R01_R22_DEEP_AUDIT.md` (34/34 Drive files, 32 unique after SHA-256 deduplication of `R05` and `R13`, 10 high-impact errors `GR-01..GR-10`)
- `audits/comprehensive_verification/MASTER_SCIENTIFIC_AUDIT.md`
- `audits/comprehensive_verification/EXTERNAL_EVIDENCE_BLOCKERS.md` (`EXT-1..EXT-8`)
- `audits/comprehensive_verification/PARAMETER_CONFLICT_REGISTER.csv` (**22** conflicts: `C01–C22`)
- `docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv`
- `paper/refs.bib`
- `matlab/excavator3d/dx300_excavator/Scripts_Data/Excavator_Init_Params.m`
- Latest commits `3ea5c54..92a2186` and `runs/j1-retime-20261217/` artifacts.

**Minor forensic discrepancies found in prior audit docs (for record hygiene):**
1. `MASTER_SCIENTIFIC_AUDIT.md:103` states `PARAMETER_CONFLICT_REGISTER.csv` holds `18` conflicts (`C01–C18`); the actual file holds `22` (`C01–C22`).
2. `PARAMETER_CONFLICT_REGISTER.csv` row `C13` cites `Excavator_Init_Params.m:28` for `maxPumpDisp = 525`; it is actually on **line 152** (line 28 is `swingMaxQ = 300`).

## 2. Adversarial Verification of All 10 Critical Defects

Full structured table in [CRITICAL_DEFECT_VERIFICATION_MATRIX.csv](CRITICAL_DEFECT_VERIFICATION_MATRIX.csv). Executable suite in [tests/test_verify_round03.py](../../../tests/test_verify_round03.py): **`7 passed, 5 xfailed in 3.75s`** (every strict `xfail` reproduces an active defect).

### Highlights of New & Confirmed Findings
- **`D1` [P1, OPEN] — Radau crashes `j1_relief.chamber()` even with a terminal zero-pressure event:** Because implicit Radau evaluates negative trial states (`p < 0`) during a step *before* `solve_ivp` checks event functions, `j1_relief.py:30` raises `ValueError: Invalid chamber or relief input` on both bare and event-guarded cavitation runs.
- **`D2` [P1, OPEN] — Stale cached swing stiffness `k[0]`:** `flex8dof.py:182` copies `p["k"]` and recomputes `k[1..3]` from `beta/Vh/cyl`, but **never recomputes `k[0]`** from `beta/Dm/ig` (and hardcodes `0.002 m³`). Lowering `beta` from `1.5` to `1.0 GPa` scales `k[1]` by `0.6667×`, while `k[0]` stays frozen at `2.4028e7 N·m/rad`. Changing `ig` to `133.377` also leaves `k[0]` stale instead of `1.7047e7 N·m/rad`.
- **`D3` [P1, OPEN] — Soil payload collapse & sticky-clay crash (`NEW-01/02`):**
  - `S.fee_force(0.1, 10.0, Soil("sticky_soft_clay", 1800, 10e3, 15, 10, 10e3))` still crashes (`soil.py:85` rejects `P < 0` before adding positive tangential blade adhesion `c_a w d cot α`).
  - On the 18 s reference dig, `0.93 s / 2.03 s` (**`45.8%`** of submerged time, `24.7%` of total dig) is upward-submerged scooping (`d > 0, v_z > 0`). The `v_z <= 0` cutoff (`bucket_soil.py:151`) drops clay payload from `1467.763` to `629.469 kg` (`−57.11%`, `27.54%` bucket fill).
- **`D4` [P2, LOW @ 2.5 ms] — Sign-crossing quadrature overestimate:** On `[+100, −100]` over `50 ms`, `trapezoid(max(P, 0))` gives `2.50` vs. exact `1.25` (**`2.00×`**). On the 3.8 s clay dig (`2.5 ms` grid, 25 crossings across 4 axes), bias is **`+0.3902 J`** on both positive (`+0.00027%`) and negative (`+0.01378%`) channels (canceling in `pos − neg`). On `50 ms` coarse sampling, positive bias rises to **`+85.6545 J`**.
- **`D5` [P0, EXT-2] & `D6` [P1, EXT-5] — Pump & swing arithmetic:** `2 × 131 cc @ 1900 rpm = 497.8 L/min` (`494/497.8 = 99.24%` unphysical full-load $\eta_v$), vs. `2 × 140 cc = 532.0 L/min` (`92.86%`). At `269.68 bar` and `10,363 kgf·m`, implied swing mechanical efficiency is `94.15%` (`ig = 129.293`), `91.27%` (`ig = 133.377`, `+6.42%` reflected `J0`), and `45.09%` (Simscape `ig = 270`).
- **`D7` [P0, NEW ADVERSARIAL CATCH] — `dig_1.35` FAILS strict supply on `gravel`!**
  Independent execution of `dig_1.35` (`cartesian=True`, dynamic 2-pump bucket confluence `bucket -> [0.5, 0.5]`):
  | Soil | Contact | Strict (`0.85 / 10 kW`) | `Q_max` (L/min) | `B1` (L/min) | `B2` (L/min) | Payload (kg) | Gross (kJ) | Note |
  |---|---:|:---:|---:|---:|---:|---:|---:|---|
  | `sand` | 50 ms | **PASS** | 423.42 | 261.44 | 210.56 | 804.35 | 354.22 | Feasible pooled |
  | `gravel` | 50 ms | **FAIL** | 382.32* | 191.16* | 191.16* | 810.49* | 102.98* | Aborted `k=56, t0=2.8000 s (dig)`: `Infeasible inlet flow or shaft power` |
  | `clay` | 50 ms | — (unconstrained) | 476.72 | 262.74 | **238.36** | 637.89 | 432.23 | `B2 <= 247` with bucket confluence |
  | `clay` | 12.5 ms | — (unconstrained) | 481.46 | 262.77 | **240.73** | 635.24 | 431.64 | Survives 12.5 ms refinement |

  \* Partial trace before abort. Dynamic bucket confluence fixes `B2` (`336.35 → 238.36 L/min <= 247`), leaving only `B1` (`262.74 > 247`) during `lift_swing` (resolvable with swing-priority boom routing to `P2`).
- **`D8` [P1] — Energy conservation & `Vh` ambiguity:** `−22.369 J` residual is confirmed $O(\Delta t^2)$ post-hoc quadrature. `Vh = 0.003 m³` applied to combined dual-boom area inflates stiffness **`1.9510×`** (`x=0`), **`1.1447×`** (`x=s/2`), and **`1.7279×`** (`x=s`) vs. `0.006 m³`.
- **`D9` [P1, NEW ADVERSARIAL CATCH] — Diesel speed-boundary clamp breaks energy balance:** Inside `[850, 2050] rpm`, `j1_diesel_baseline.simulate_shaft()` closes within `|residual| ≤ 0.0055 J`. Under `400 kW` overload, clamping `w` to `850 rpm` (`j1_diesel_baseline.py:224`) without stopping integration or logging boundary-clamp work yields **`shaft_residual_J = −912,598.91 J` (`−912.6 kJ`)**.
- **`D10` [P2, OPEN] — Reference integrity (`NEW-05`):** Confirmed `zenodo.13134110` (insect traps) and glued URLs `SP001749.pdf4`/`.pdf17` in `docs/research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv`, and 12 unrelated entries (`11` V2X/GLOSA + `anderson_maturation_1975` morphine paper) plus `/home/ahmed/Zotero/` local path leaks in `paper/refs.bib`.

## 3. Parameter Conflict Resolution (`C01–C22`)

See [PARAMETER_EVIDENCE_SCORECARD.csv](PARAMETER_EVIDENCE_SCORECARD.csv):
- **OEM verified (4):** `C01`, `C10`, `C12`, `C17`
- **Mathematically derived (1):** `C09`
- **Provisional assumption (5):** `C05`, `C07`, `C11`, `C14`, `C18`
- **Contradicted (9):** `C02`, `C03`, `C06`, `C13`, `C15`, `C16`, `C20`, `C21`, `C22`
- **Unresolved (3):** `C04`, `C08`, `C19`
- **Experimentally verified (0)** · **Literature supported (0)**

## 4. Prioritized Implementation Recommendations (For Active Branch)

1. **P1 — Fix `D2` (`flex8dof.py:182`):** Recompute `k[0] = 2 * beta * Dm**2 / Vh_swing * ig**2` inside `kvec()` with named `Vh_swing = 0.002` (takes 5 lines, fixes silent bug in `beta` and `ig` sweeps).
2. **P1 — Fix `D1` (`j1_relief.py:30`):** Add safe negative-trial-state handling (or `strict=False` ODE mode) so Radau can hit a terminal `p = 0` event cleanly without crashing before event detection.
3. **P1 — Fix `D3` (`soil.py:85` & `bucket_soil.py:151`):** Check total drag/normal admissibility after adding tangential blade adhesion `c_a w d cot α`; replace raw `v_z <= 0` gate with a bucket-mouth inward-sweep criterion so upward submerged scooping collects soil realistically.
4. **P1 — Fix `D9` (`tools/j1_diesel_baseline.py:224`):** Terminate integration when `w` reaches `w_min_map`/`w_max_map` (or return explicit `boundary_clamp_J` so `shaft_residual_J` always closes).
5. **P1 — Diagnose `gravel` abort at `dig_1.35` (`D7`):** Inspect `k=56, t0=2.8000 s` on `gravel` (unconstrained) to determine whether it hits shaft power (`137 kW` net @ `eta=0.85, aux=10 kW`) or a flow spike, and find the minimum factor feasible across all three soils (`clay`, `sand`, `gravel`) before proposing a new L27 reference.
6. **P2 — Clean `D10` (`paper/refs.bib` & traceability CSV)** and switch sign-separated work channels (`D4`) to `tools.j1_duty.excess` before any publication table regeneration.
7. **P2 — Resolve `C14` (`Vh = 0.006 m³` vs `1.5 L/cyl`) and `C12/C13` Simscape defaults** once `EXT-7` (Fluids license) is available.
