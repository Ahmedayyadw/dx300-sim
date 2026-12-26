# Workstream 05 — Software and Numerical Engineering Audit

**Audit Scope:** Repository architecture, software modularity, configuration & CI hygiene, numerical integration & stiffness, time-step/tolerance convergence, 8-category adversarial stress testing, SW-001..SW-013 verification, runtime profiling, and determinism.
**Repository:** `/home/ahmed/ahmed/dx300-sim`
**Branch:** `codex/j1-corrections`
**Audited Commit SHA:** `70163d6b0795e60c3447e6c9f85862e2fd86018e`
**Audit Date:** 2026-12-17
**Auditor Role:** Workstream 05 — Senior Scientific Computing & Simulation Software Engineer

---

## 1. Executive Summary & Audited State

### 1.1 Baseline Verification State

| Check | Command | Outcome | Notes |
|---|---|---|---|
| Unit & integration test suite | `pytest -q` | **224 passed, 4 warnings** (`142.66 s`) | All 4 warnings are Gymnasium `UserWarning`s from `-inf/+inf` `Box` bounds in `FlexBoomEnv` and `FlexBoomResidualEnv` (`tests/test_flex8dof_env.py`). |
| Accepted-sample flow screen | `.venv/bin/python -m tools.j1_screen` | **PASS** (`24 s`) | Reproduces dig flow shortfall: `peak_lpm = 611.45 L/min > 494 L/min` at `t = 0.975 s`, `peak_kW = 104.44 kW < 147 kW`, `max_end_angle_delta_rad = 2.754e-10`. |
| Matched zero-residual parity | `.venv/bin/python -m tools.j1_verify` | **PASS** (`111 s`) | `CycleEnv`/`Protocol` zero-residual `drive_kJ = 485.997726 kJ`, `payload_kg = 1467.763370 kg` matches `j1_energy.cycle("pd")` to `rtol < 1e-6`; energy ledger residual `-0.000857 kJ` (`0.000176%`). |
| Static lint (`ruff`) | `.venv/bin/python -m ruff check dx300sim/ tools/j1_verify.py tools/j1_screen.py` | **FAIL (276 errors)** | Mostly `E501` (line length > 100), `E702` (semicolons), and unused locals `F841` (`tmin_all`, `tmax_all` in `dx300sim/bucket_soil.py:55`). |
| Formatting (`black --check`) | `.venv/bin/python -m black --check dx300sim/ tools/j1_verify.py tools/j1_screen.py` | **FAIL (11 / 17 files)** | 11 core `dx300sim/*.py` modules would be reformatted; `.pre-commit-config.yaml` is not enforced in CI. |
| Working tree hygiene | `git status --short` | **Dirty + >50 untracked files** | Tracked `M runs/runs.csv` plus untracked `.npz`, `.csv`, `.png`, `.slx`, `relief_cap.patch`, and `docs/j1_resolution.md`. |

### 1.2 Overall Engineering Assessment

The 7 Codex commits (`38d7373..70163d6`) substantially hardened the solver wrappers (`check_solution`, trapezoidal quadrature, causal holds, discrete ESO, aligned pins, and energy-channel separation). At nominal operating conditions, the `Radau` integrator converges cleanly with tolerance (`Linf(q) = 1.16e-9 rad` at `rtol=1e-6` vs `1e-10` on a 2 s loaded move), exhibits exact bitwise determinism across repeated runs, and sustains 60 s and 54 s multi-cycle runs with zero memory leak (`RSS` stable at `603.4 MB`).

However, **passing the 224 tests does not establish software robustness or numerical soundness**. Independent adversarial testing, stiffness analysis, and code inspection uncovered **15 findings (3 P1, 6 P2, 5 P3, 1 P4)**, led by three high-severity defects:

1. **W05-01 (P1) — Stale L27 Protocol Gate Permanently Fails Convergence:** `configs/27_j1_protocol.yaml` still holds pre-correction reference metrics (`payload_kg = 1380.526 kg`, `angle_rad = 0.01349 rad`, `drive_kJ = 507.454 kJ`, `peak_deg = 2.247°`), whereas the live post-correction clay cycle produces `payload_kg = 1467.763 kg` (`+6.32%`), `rms_rad = 0.07910 rad` (`5.86×`), `drive_kJ = 485.998 kJ`, and `peak_boom_deg = 8.684°`. Consequently, `tools/j1_protocol.py:235` (`np.isclose(result["payload_kg"], c.payload_kg, rtol=1e-6)`) evaluates to **`False` on every episode**, permanently blocking `plateau()` convergence and distorting the RL tracking reward weight by **`34.4×`**.
2. **W05-02 (P1) — Missing Physical-Domain Guards Cause Silent Corruption or Solver Hang:** `dx300sim/flex8dof.py` and `flex8dof_ctrl.py` accept negative masses (`min_eig(M) = -1.46e5`), negative bulk modulus `beta`, negative/zero dead volume `Vh` (producing `K = inf`), `NaN` states, `v_eps = 0` (**hanging Radau indefinitely** on discontinuous `tanh(v/0)`), coinciding pins (`boom_cyl` returns `(0.0, nan)`), and invalid `Reference` speeds/accelerations (`vmax=0`, `amax<0`). `FlexBoomEnv.step([np.nan])` leaks `NaN` into Radau instead of rejecting it at the API boundary.
3. **W05-03 (P1) — `stiffness_gradient` Boundary Crash, Knot Discontinuities & Nested Finite-Difference Cancellation:** `F.stiffness_gradient(q, th, p, step=1e-6)` (`flex8dof.py:246-250`) crashes with `ValueError` at strictly valid interior poses within `1e-6 rad` of `strict_geometry` stroke limits; jumps discontinuously by `4.23 N·m` across every `0.05°` `cyl_tab` linear-interpolation knot; and suffers nested finite-difference cancellation (`step=1e-6` over `arm_cyl`/`bucket_cyl`'s `e=1e-6`, causing `1.4–8.8 N·m` derivative noise that stalls Radau when tables are bypassed).

### 1.3 Findings Severity Summary

| Severity | Count | Finding IDs |
|---|---:|---|
| **P0 (Critical)** | 0 | — |
| **P1 (High)** | 3 | `W05-01`, `W05-02`, `W05-03` |
| **P2 (Medium)** | 6 | `W05-04`, `W05-05`, `W05-06`, `W05-07`, `W05-08`, `W05-09` |
| **P3 (Low)** | 5 | `W05-10`, `W05-11`, `W05-12`, `W05-13`, `W05-14` |
| **P4 (Info)** | 1 | `W05-15` |

---

## 2. Software Architecture, Modularity, Config & CI Audit

### 2.1 Repository Layout & Packaging

The core simulation library (`dx300sim/`, 15 modules) cleanly separates closed-form symbolic dynamics (`flex8dof_dyn.py`), flexible-joint plant & hydraulics (`flex8dof.py`, `j1_hydraulics.py`, `flex8dof_pump.py`), planar pin statics (`flex8dof_pins.py`, `boom_geometry.py`), soil cutting & contact (`soil.py`, `bucket_soil.py`), discrete controllers & cycle runners (`flex8dof_ctrl.py`, `flex8dof_cycle.py`), Gymnasium environments (`flex8dof_env.py`, `j1_cycle_env.py`), parameters (`dx300_params.py`), and experiment logging (`runlog.py`).

Key architectural and packaging gaps observed:

- **Non-installable package (`pyproject.toml:1-12`):** `pyproject.toml` contains only `[tool.pytest.ini_options]`, `[tool.black]`, and `[tool.ruff]`. There is no `[build-system]`, `[project]`, or `requires-python` declaration. `dx300sim` is not installed in `.venv`; running any Python script outside the repo root fails with `ModuleNotFoundError: No module named 'dx300sim'` unless `PYTHONPATH=.` is manually injected or `sys.path` is patched (as done in `rl/*.py`).
- **Mutable dictionary state contract:** The plant configuration `p` is an untyped plain `dict` mutated in place across callers (e.g., `p['tau_fn']`, `p['tau_ext']`, `p['F_tip_ext']`, `p['payload_kg']`, `p['elastic_gradient']`, `p['relief_cap']`, `p['strict_geometry']`, `p['supply']`). Several subtle coupling bugs trace directly to this:
  - Changing `p['beta']` does **not** update cached swing stiffness `p['k'][0]` inside `kvec()` (`flex8dof.py:171`), so `kvec` returns mixed positive swing / negative cylinder stiffness if `beta` is changed post-`params()`.
  - Changing `p['m']` or `p['g']` does **not** automatically rebuild the packed tuple `p['P'] = fd.params_vector(p)` — callers must remember to manually update `p['P']` and `p['Ic']`.
  - `_TABS` (`flex8dof.py:15`) is a process-global cache populated on the first `params()` call using the default `q4_lim_deg` and `pins_ab`. Although `_pin_signature()` detects pin edits, edits to `q4_lim_deg` are silently ignored by `_TABS`.
- **Duplicate kinematic/acceleration code:**
  - `flex8dof_pins._accels()` (`flex8dof_pins.py:160-174`) duplicates the link-COM acceleration loop in `flex8dof.forces()` (`flex8dof.py:307-316`) and calls `F.dyn()` a second time inside `pin_forces()`.
  - `bucket_soil.kin()` (`bucket_soil.py:33-41`) duplicates `flex8dof_pins.tip_jacobian()` (`flex8dof_pins.py:83-89`) and `flex8dof.tip()` (`flex8dof.py:285-288`).
  - `tools/j1_energy.py:17-23` and `tests/test_j1_energy_audit.py:11-16` duplicate the Hamiltonian storage energy function rather than importing a shared helper from `dx300sim`.

### 2.2 Dependency Management, CI & Formatting

- **Zero CI automation:** `.github/` contains only `ISSUE_TEMPLATE/{lab,task}.md` and `pull_request_template.md`. There is no `.github/workflows/` directory, so pytest, ruff, black, and `tools/j1_verify_local.sh` are never run automatically on push or PR.
- **Pinned dependencies vs `.venv`:**
  - All 26 entries in `requirements.txt` match `.venv` (`Python 3.12.3`) exactly (`numpy==2.5.4`, `scipy==1.18.1`, `torch==2.14.1`, `gymnasium==1.4.0`, `stable_baselines3==2.9.0`, `pytest==9.1.1`, `pandas==3.1.0`, `hydra-core==1.3.8`).
  - `requirements-math.txt` lists `casadi==3.8.2`, which is **not installed** in `.venv`, and its header comment (`line 3`) states `Python 3.13`, contradicting `.venv` (`Python 3.12.3`) and `AGENTS.md` (`Python 3.12+`).
  - `.pre-commit-config.yaml:23` pins `black` `rev: 24.10.0`, while `.venv` has `black==26.12.0`.
- **Lint & formatting debt:** Running `ruff check dx300sim/` fails with **276 errors** (including unused locals `tmin_all`, `tmax_all` in `dx300sim/bucket_soil.py:55`), and `black --check dx300sim/` flags **11 of 15** package files (only `__init__.py`, `j1_cycle_env.py`, `j1_hydraulics.py`, and `runlog.py` pass).

### 2.3 Configuration, Protocol & Reproducibility Hygiene

- **Stale L27 protocol constants (`configs/27_j1_protocol.yaml:5-9` vs live `tools/j1_verify.py`):**

| Key | `configs/27_j1_protocol.yaml` | Live `tools.j1_verify` (SHA `70163d6`) | Relative Drift | Impact in `tools/j1_protocol.py` |
|---|---:|---:|---:|---|
| `payload_kg` | `1380.526063` | `1467.763370` | `+6.319%` | `ok_mass = np.isclose(..., rtol=1e-6)` is **always `False`** (`line 235`), breaking `plateau()`. |
| `drive_kJ` | `507.453666` | `485.997726` | `-4.228%` | Energy term in `score()` under-scaled by `4.2%`. |
| `angle_rad` | `0.013490` | `0.079100` (RMS) | `5.86×` | Squared tracking penalty `(err / angle_rad)^2` inflated **`34.4×`** (`reward = -12,723` for zero-residual PD). |
| `peak_deg` | `2.2467` | `8.6835` | `3.87×` | Stale reference; also used as an implicit boolean switch (`if "peak_deg" in self.cfg:`) in `j1_cycle_env.py:119,148`. |
| `terminal_rad` | `0.025794` | `0.025486` | `-1.2%` | Currently passes (`ok_term = True`), but close to threshold (`98.8%`). |

- **Incomplete hash pinning in `tools/j1_verify_local.sh:16-18`:** The `sha256sum` manifest hashes `dx300sim/{flex8dof*,j1_*,bucket_soil,soil}.py` (60 files total), **omitting `dx300sim/dx300_params.py`** (which directly defines `BOOM_LENGTH_OFFICIAL_M = 6.245` and `LCA_STROKE_M = 1.440` imported by `flex8dof.py:13,30,32`), as well as `dx300sim/boom_geometry.py`, `dx300sim/runlog.py`, and `dx300sim/__init__.py`.
- **`dx300sim/runlog.py` reproducibility flaws:**
  1. Line 55: `os.environ["PYTHONHASHSEED"] = str(seed)` has **no effect** on the running CPython process (CPython reads `PYTHONHASHSEED` only at interpreter startup).
  2. Line 65: `torch.manual_seed(seed)` omits `torch.cuda.manual_seed_all(seed)` and `torch.use_deterministic_algorithms(True)` (CUDA libraries are present in `.venv`).
  3. Line 85: `_git_dirty()` passes `--untracked-files=no`, so untracked `.py`/`.yaml` modules that get imported or loaded do not flag a run as dirty.
  4. Line 144: Appending to `runs/runs.csv` uses no advisory lock (`fcntl.flock`), creating a race/truncation hazard under parallel runs.
- **Hydra & runlog gaps in legacy labs (`SW-012`):** `rl/20_p1_summary.py`, `rl/20b_seed_stats.py`, `rl/22_bucket_soil.py`, `rl/23_working_range.py`, `rl/25_cycle_soil.py`, `rl/25b_pin_loads_soil.py`, and `rl/26_cycle_controllers.py` do not use Hydra or `runlog.start_run()`.
- **Broken documentation link:** `docs/j1_resolution.md:15` links to `[run record](j1_corrections.md)`, which does not exist in `docs/`.

---

## 3. Numerical Integration, Stiffness & Time-Step Convergence Assessment

### 3.1 Solver Architecture & Stiffness Spectrum

All four primary simulation runners (`flex8dof_ctrl.run_move`, `flex8dof_cycle.run_cycle`, `flex8dof_env.FlexBoomEnv.step`, `j1_cycle_env.CycleEnv.step`) plus `tools/j1_link.py` integrate each control hold `[t0, t0 + dt]` (`dt = 0.05 s`) using `scipy.integrate.solve_ivp(..., method="Radau")` with:
- Default `rtol = 1e-6`, `atol = 1e-8` (hardcoded in `run_move`, `run_cycle`, `FlexBoomEnv`; configurable via YAML in `CycleEnv` and `tools/j1_link.py`).
- **No analytical Jacobian (`jac=None`)** — Radau relies on finite-difference dense Jacobians (`_dense_num_jac`, 16 extra RHS evaluations per refresh).
- **No `max_step`** and **no event location (`events=None`)** for non-smooth regime transitions.

At the nominal loaded pose (`q0 = [0, 30°, -80°, -60°]`, `payload = 2286 kg`), the coupled two-mass actuator–oil–link natural frequencies `f_i = sqrt(K_i (1/J_i + 1/M_ii)) / (2π)` are:

| Axis | `K_ii` [N·m/rad] | `J_ii` [kg·m²] | `M_ii` [kg·m²] | Natural Freq `f_n` [Hz] | Period [ms] |
|---|---:|---:|---:|---:|---:|
| Swing | `2.403e7` | `835.8` | `184,105.2` | `27.05` | `36.97` |
| Boom | `5.162e7` | `192.0` | `131,448.3` | `82.58` | `12.11` |
| Arm | `3.758e7` | `73.5` | `16,660.8` | `114.05` | `8.77` |
| Bucket | `1.211e7` | `25.0` | `851.9` | `112.40` | `8.90` |

Central finite-difference Jacobian eigenvalue spectra (`ws05_adversarial_1_to_6.py`, `CAT5`):

| Operating Regime | `min Re(λ)` [s⁻¹] | `max Re(λ)` [s⁻¹] | `max |Im(λ)|` [rad/s] | Stiffness Ratio `|λ_max|/|λ_min|` |
|---|---:|---:|---:|---:|
| Nominal (`boom_losses=False`) | `-19,038.1` | `-2.20` | `93.4` | **`3.11 × 10³`** |
| `boom_losses=True` at `v = 0` (`tanh(v/1e-3)`) | `-24,935.2` | `-2.20` | `93.4` | **`4.07 × 10³`** |
| `boom_losses=True` above flow limit (`thd2 = 0.6 rad/s`, `c_flow = 1e8`) | **`-522,252.1`** | **`+0.18`** | `93.5` | **`2.90 × 10⁶`** |
| `beta × 10` (`boom_losses=True`) | `-24,837.7` | `-4.36` | `62.7` | `3.87 × 10³` |
| `beta × 100` (`boom_losses=True`) | `-23,816.8` | `-4.38` | `6,537.3` | `3.79 × 10³` |

**Assessment:** Selecting implicit `Radau` (A-stable, L-stable, 5th-order stiffly accurate) is strictly necessary; an explicit solver like `RK45` would face a stability ceiling of `Δt ~ 3.8 µs` whenever the boom flow throttle activates (`λ = -5.22×10⁵ s⁻¹`). However, the RHS contains **seven unlocated discontinuities/non-smooth kinks** inside `[t0, t0 + dt]`:
1. Actuator relief clipping (`np.clip(tau, tmin, tmax)`, `flex8dof.py:205`) — `C⁰` kink.
2. Stiff piecewise-linear flow throttle (`c_flow = 1e8`, `flex8dof.py:223`) — `C⁰` kink with `5×10⁵ s⁻¹` slope jump.
3. Optional spring relief clipping (`relief_cap=True`, `flex8dof.py:242`) — `C⁰` kink (breaks energy conservation and causes Radau order reduction).
4. Stroke clamp in `kvec()` (`min(max(L - Lclosed, 0), s)`, `flex8dof.py:175,181`) — `C⁰` kink in permissive mode.
5. `cyl_tab` linear interpolation knots (`0.05°` spacing) — `C⁰` kink in `kvec()`, becoming a **`4.23 N·m` step discontinuity** in `stiffness_gradient()`.
6. Nested finite-difference noise when `cyl_tab` falls back to `arm_cyl`/`bucket_cyl` (`e = 1e-6`) inside `stiffness_gradient(step = 1e-6)` — `1.4–8.8 N·m` non-smooth jitter.
7. Continuous-time `ref(t)` trapezoid velocity corners (`qd_ref` is `C⁰` at `t_start`, `t_start + ta`, `t_start + ta + tc`, `t_move`) inside `CyclePD.actuator_loop`.

Between holds, `u['boom']`, `tau_ext` (soil), and `m[2]` (bucket payload step jumps) change discontinuously at `t = k * dt`, which is properly handled by restarting `solve_ivp` on each hold interval `[k*dt, (k+1)*dt]`.

### 3.2 Time-Step & Tolerance Convergence Tables (Evidence Level E3)

Executed via `ws05_convergence.py` and `ws05_conv_partb.py` on SHA `70163d6`.

#### Table 3.1 — Loaded Boom Move Tolerance Convergence (`payload = 2286 kg`, `boom_losses = True`, `elastic_gradient = True`, `T = 2.0 s`, `dt = 0.05 s`, `fine = 0.005 s`)
Reference: `rtol = 1e-10, atol = 1e-12` (`E_mech = 211.143000 kJ`, `q2_end = 0.57131243 rad`, `nfev = 92,288`, `wall = 65.50 s`).

| `rtol` | `atol` | `L2(q)` [rad] | `Linf(q)` [rad] | `L2(x)` | `Linf(x)` | `|ΔE_mech|` [kJ] | Rel. `ΔE` [%] | `nfev` | Wall [s] |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `1e-4` | `1e-6` | `6.647e-09` | `8.978e-08` | `2.499e-07` | `5.097e-06` | `4.895e-07` | `2.32e-07` | `7,031` | `4.98` |
| `1e-6` *(default)* | `1e-8` | `9.468e-11` | `1.157e-09` | `3.600e-09` | `7.141e-08` | `4.810e-08` | `2.28e-08` | `11,823` | `6.45` |
| `1e-8` | `1e-10` | `5.714e-12` | `6.637e-11` | `2.294e-10` | `6.030e-09` | `2.298e-09` | `1.09e-09` | `30,069` | `11.67` |

#### Table 3.2 — Loaded Boom Move Control Hold `dt` Convergence (`rtol = 1e-8, atol = 1e-10`, `T = 2.0 s`, evaluated on common `0.05 s` grid)
Reference: `dt = 0.00625 s` (`E_mech = 210.129324 kJ`, `q2_end = 0.56858883 rad`, `nfev = 62,668`, `wall = 48.63 s`).

| Hold `dt` [s] | `L2(q)` [rad] | `Linf(q)` [rad] | Observed Order `p` | `E_mech` [kJ] | `|ΔE|` [kJ] (`%`) | `nfev` | Wall [s] |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `0.0500` *(default)* | `1.068e-03` | `2.769e-03` | — | `211.19143` | `1.0621` (`0.505%`) | `30,069` | `10.89` |
| `0.0250` | `4.437e-04` | `1.176e-03` | `1.27` | `210.58206` | `0.4527` (`0.215%`) | `34,309` | `13.48` |
| `0.0125` | `1.546e-04` | `4.045e-04` | `1.52` | `210.28462` | `0.1553` (`0.074%`) | `45,565` | `21.72` |

*Note:* Because the boom PD controller is a sampled zero-order hold (`ZOH`), changing `dt` changes the physical closed-loop discrete-time system; the observed order `p ≈ 1.3–1.5` matches first-order ZOH discretization convergence to the continuous-time limit, and `dt = 0.05 s` differs from `dt = 0.00625 s` by `0.505%` in energy and `0.159°` peak angle.

#### Table 3.3 — Clay Cycle (`CycleEnv`) Tolerance Convergence (`4.0 s = 80 holds`, full 3.8 s dig + lift start, `dt = 0.05 s`)
Reference: `rtol = 1e-8, atol = 1e-10` (`drive = 156.243522 kJ`, `payload = 1467.763353 kg`, `wall = 74.87 s`).

| `rtol` | `atol` | `L2(q)` [rad] | `Linf(q)` [rad] | `Linf(x)` | `|ΔE_drive|` [kJ] (`%`) | `|Δpayload|` [kg] | Wall [s] |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `1e-4` | `1e-6` | `5.673e-08` | `5.416e-07` | `4.375e-05` | `1.357e-04` (`8.69e-05%`) | `6.374e-04` | `6.52` |
| `1e-6` *(default)* | `1e-8` | `1.386e-09` | `9.447e-09` | `1.899e-06` | `8.297e-07` (`5.31e-07%`) | `2.783e-05` | `14.57` |

#### Table 3.4 — Full 18.0 s Clay Cycle (`Y.run_cycle`) Control/Soil Hold `dt` Convergence (`fine = 0.0125 s`, `rtol = 1e-6, atol = 1e-8`)
Reference: `dt = 0.0125 s` (`E_drive = 485.829 kJ`, `E_neg = 252.494 kJ`, `E_loss = 3.379 kJ`, `payload = 1470.11 kg`, `wall = 80.94 s`).

| Hold `dt` [s] | `L2(q)` [rad] | `Linf(q)` [rad] (`deg`) | `E_drive` [kJ] | `ΔE_drive` [kJ] (`%`) | `payload` [kg] | `Δpayload` [kg] (`%`) | Wall [s] |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `0.0500` *(default)* | `4.225e-04` | `4.548e-03` (`0.261°`) | `486.294` | `+0.465` (`+0.096%`) | `1467.76` | `-2.35` (`-0.160%`) | `78.14` |
| `0.0250` | `1.699e-04` | `3.053e-03` (`0.175°`) | `486.158` | `+0.329` (`+0.068%`) | `1469.00` | `-1.11` (`-0.075%`) | `70.25` |

**Convergence Verdict:** Default `rtol = 1e-6, atol = 1e-8` is **well-converged** for both loaded moves (`Linf(q) = 1.16e-9 rad`, `ΔE = 2.3e-8%`) and loaded clay digging (`Linf(q) = 9.45e-9 rad`, `ΔE = 5.3e-7%`), and is `5.1×` faster than `rtol = 1e-8`. Default `dt = 0.05 s` introduces `< 0.10%` energy difference and `-0.16%` (`-2.35 kg`) first-order Euler fill discretization difference relative to `dt = 0.0125 s`.

### 3.3 Energy Conservation & Zero-Crossing Quadrature Bias

On a `0.5 s` undamped isolated release (`B = 0, D = 0`, constant holding torque `hold = G(q0)`, `ws05_cat5e_cat6.py` & `ws05_cat6_fast.py`):

| Configuration | `rtol = 1e-4` Peak / End Drift [J] (`nfev`) | `rtol = 1e-6` Peak / End Drift [J] (`nfev`) | `rtol = 1e-8` Peak / End Drift [J] (`nfev`) |
|---|---|---|---|
| `elastic_gradient=True, relief_cap=False, sat=False` | `1.045 / 1.027` (`7,628`) | `3.652e-3 / 2.742e-3` (`23,890`) | `2.324e-5 / 1.385e-5` (`76,608`) |
| `elastic_gradient=False, relief_cap=False, sat=False` | `56.88 / 56.88` (`7,666`) | `57.87 / 57.87` (`23,612`) | `57.87 / 57.87` (`76,702`) |
| `elastic_gradient=False, relief_cap=True, sat=True` *(large deflection)* | `19,793 / 866.9` (`23,367`) | `20,966 / 8,811.5` (`48,477`) | `21,011 / 9,571.1` (`99,216`) |

- With `elastic_gradient=True`, Hamiltonian energy drift converges monotonically (`1.04 J → 3.65 mJ → 23.2 µJ`).
- With `elastic_gradient=False`, energy drift converges to a physical modeling defect of `57.87 J` (omitted `0.5 * dK/dq * (th - q)^2` work).
- With `relief_cap=True` on large deflections, hard `np.clip` breaks energy conservation (`~21 kJ` peak) **and** destroys solver convergence (`end_drift_J` shifts from `867 J` at `1e-4` to `8,812 J` at `1e-6` to `9,571 J` at `1e-8`).
- **Sign-separated quadrature bias (`flex8dof_cycle.py:248`, `j1_cycle_env.py:128`, `tools/j1_energy.py:169`):** Applying `max(±P, 0)` to endpoints *before* trapezoidal integration overestimates both positive and negative work by **100%** on any interval where power crosses zero (e.g., linear `P(t) = 100 → -100 kW` on `[0, 1]`: exact `pos = neg = 25.0 kJ`, `phase_summary` returns `50.0 kJ`). On the saved `0.01 s` clay cycle (`rl/25_cycle_clay_stiffdig.npz`, 134 crossing intervals across 4 axes), the aggregate overestimate is `+0.0292 kJ` (`+0.0057%`), because `fine = 0.01 s` is fine; however, the error decays only at `O(dt_eval)` rather than `O(dt_eval^2)` and grows proportionally on coarser evaluation grids.

---

## 4. Independent Adversarial Test Suite Results (All 8 Categories)

All adversarial scripts were placed outside the repo in scratch storage and executed against audited SHA `70163d6`:
- `ws05_adversarial_1_to_6.py` + `ws05_cat5e_cat6.py` + `ws05_cat6_fast.py` (Categories 1–6)
- `ws05_long_perf_fast.py` (Category 7, Profiling & Determinism)
- `ws05_convergence.py` + `ws05_conv_partb.py` (Category 8)

Exact invocation template: `OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=. .venv/bin/python -u <script>`

| Cat | Test Case | Expected Behavior | Observed Result | Verdict |
|---|---|---|---|---|
| **1** | `0 kg` payload boom move (`T=2 s`) | Clean convergence | `err=39.58 cm`, `E=90.65 kJ`, `p_max=206.7 bar`, finite | **PASS** |
| **1** | `10,000 kg` payload boom move (`4.4×` full) | Relief-limited, finite | `err=260.9 cm`, `p_max=323.8 bar`, `q2_end=10.44°`, finite | **PASS** |
| **1** | `500 kN` drag tip force (`0.5 s`) | Fails closed on toggle or finite | `ValueError: Bucket four-bar cannot close or is singular` | **PASS (safe fail)** |
| **1** | `500 kN` downward tip force (`strict_geometry=True`) | Fails closed on stroke limit | `ValueError: Outside connected stroke or singular lever` | **PASS (safe fail)** |
| **1** | Zero gravity (`g = 0.0`) boom move | Zero static load, finite | `R_static = 0.0000 kN`, `E = 27.67 kJ`, finite | **PASS** |
| **2** | Negative mass (`payload_kg = -5000`, `m[2] = -3880 kg`) | Reject via `ValueError` | **ACCEPTED SILENTLY**: `min_eig(M) = -145,911.3`, `F.dyn` runs | **FAIL (W05-02)** |
| **2** | Zero bucket mass (`payload_kg = -1120`, `m[2] = 0`) | Reject via `ValueError` | Uncaught `numpy.linalg.LinAlgError: Singular matrix` in `F.dyn` | **FAIL (W05-02)** |
| **2** | Negative bulk modulus (`beta = -1.5e9`) | Reject via `ValueError` | **ACCEPTED SILENTLY**: `diag(K) = [+2.40e7, -5.16e7, -3.76e7, -1.21e7]` (swing un-updated!) | **FAIL (W05-02)** |
| **2** | Zero dead volume (`Vh = 0.0`, `q2 = -1.2 rad`) | Reject via `ValueError` | **ACCEPTED SILENTLY**: `RuntimeWarning: divide by zero`, returns `K[1,1] = inf` | **FAIL (W05-02)** |
| **2** | Negative dead volume (`Vh = -0.05`) | Reject via `ValueError` | **ACCEPTED SILENTLY**: negative `K` diagonal | **FAIL (W05-02)** |
| **2** | `NaN` state (`x[1]=nan` or `x[5]=nan`) in `F.dyn` | Reject via `ValueError` | **ACCEPTED SILENTLY**: returns 8–9 `NaN` entries in `dx` | **FAIL (W05-02)** |
| **2** | `NaN` action in `FlexBoomEnv.step([nan])` | Reject via `ValueError` upfront | Leaks `NaN` through `np.clip` into Radau; crashes deep in `cyl_tab` with `Invalid cylinder coordinate` | **FAIL (W05-02)** |
| **2** | `NaN` action in `CycleEnv.step([nan])` | Reject via `ValueError` upfront | `ValueError: Expected one finite normalized residual` | **PASS** |
| **2** | `dt <= 0` in `run_move` and `SoilContact.step` | Reject via `ValueError` | Both raise `ValueError` (`Invalid sample interval` / `Expected finite state and positive step`) | **PASS** |
| **2** | `Reference` with `vmax[0]=0` (moving joint) or `amax[1]=-0.5` | Reject via `ValueError` | **ACCEPTED SILENTLY**: `RuntimeWarning` div-by-zero / `inf - inf = nan`; silently corrupts trajectory | **FAIL (W05-02)** |
| **2** | High adhesion shallow rake (`ca=200 kPa, α=10°`) | Reject inadmissible wedge | Both `fee_force` and `SoilContact.fee` raise `ValueError` | **PASS** |
| **2** | Negative soil density (`rho = -100`) | Reject via `ValueError` | Raises `ValueError: Invalid wedge inputs or beta grid` | **PASS** |
| **2** | Off-grid `payload_step=(0.075, 2000)` at `dt=0.05` | Apply or reject off-grid time | **SILENTLY DROPPED**: `actual_payload = 0.0` (never triggers) | **FAIL (W05-06)** |
| **2** | Coinciding boom pins (`Bpin == Cref` at `thref`) | Raise `ValueError` (like `boom_geometry`) | `RuntimeWarning`, returns `(0.0, nan)` | **FAIL (W05-02)** |
| **2** | Non-integer `T/dt` (`T=0.125, dt=0.05`) in `run_move` | Reject or integrate final partial step | **SILENTLY TRUNCATED** to `t_end = 0.10 s` | **FAIL (W05-06)** |
| **3** | `+10×` relief command (`relief_cap=False/True`) | Bounded or safe toggle fail | Both raise `ValueError: Bucket four-bar cannot close or is singular` | **PASS (safe fail)** |
| **3** | `-10×` relief command (`relief_cap=False`) | Bounded pressures | Bucket pressure spikes to **`-74,834.9 bar`** (`231×` relief!), boom `-331.7`, arm `+376.5`, swing `323.7 bar` | **ANOMALY (W05-04)** |
| **3** | `-10×` relief command (`relief_cap=True`) | Bounded at `323.6 / 275.0 bar` | Strictly capped (`[-323.6, 323.6] / 275.0`), `nfev` nearly doubles (`3568 → 6871`) | **PASS (caveat W05-04)** |
| **3** | `elastic_gradient=True` + `relief_cap=True` + `sat=True` | Explicit conflict error | Raises `ValueError: Conservative stiffness requires unclipped elastic torque` | **PASS** |
| **3** | `supply_state` with `auxiliary_kw=150 > shaft_kw=147` | Reject via `ValueError` | Raises `ValueError: Need finite nonnegative forward supply demands` | **PASS** |
| **4** | Drive boom/arm/bucket past stroke (`strict_geometry=False`) | Permissive clamp | Boom/arm/bkt-low clamped silently; bkt-high (`+55°`) raises `ValueError` (toggle) | **PASS (documented)** |
| **4** | Drive boom/arm/bucket past stroke (`strict_geometry=True`) | Reject all 6 out-of-stroke poses | All 6 raise `ValueError` | **PASS** |
| **4** | `stiffness_gradient` at valid pose `2e-7 rad` inside stroke (`strict_geometry=True`) | Succeed (pose is strictly valid) | **CRASHES** with `ValueError: Boom outside connected stroke or singular` (`q - 1e-6` exits stroke) | **FAIL (W05-03)** |
| **4** | Legacy `pin_positions(q4=+65°)` vs `aligned_pins` | Reject non-closing four-bar | `aligned_pins` raises `ValueError`; legacy `pin_positions` **silently returns `1.284 m` rocker & `1.401 m` link error** | **FAIL (W05-07)** |
| **5** | High bulk modulus `10×` / `100×` (`0.2 s` Radau) | Stable integration | Both succeed (`nfev = 2,101 / 4,682`, `wall = 1.14 / 2.23 s`) | **PASS** |
| **5** | Small dead volume `Vh = 1e-4 / 1e-5` (`0.2 s` Radau) | Stable integration | Both succeed (`nfev = 898 / 907`, `K_max = 6.91e7`) | **PASS** |
| **5** | Sharp Coulomb `v_eps = 1e-6 / 1e-8` (`0.1 s` Radau) | Stable integration | Both succeed (`nfev = 1,028 / 1,122`) | **PASS** |
| **5** | Discontinuous Coulomb `v_eps = 0.0` (`0.1 s` Radau) | Reject `v_eps <= 0` via `ValueError` | **SOLVER HANG (>120 s on 0.1 s interval!)** after `RuntimeWarning: divide by zero` | **FAIL (W05-02)** |
| **5** | Stiff soil (`c=1 MPa, pen=100 MPa`) | Bounded or safe fail | Raises `ValueError: Bucket four-bar cannot close or is singular` | **PASS (safe fail)** |
| **6** | Isolated release (`eg=True/False`, `rc=True/False`, `rtol=1e-4..1e-8`) | Convergent energy when `eg=True` | `eg=True`: `1.045 J → 3.65 mJ → 23.2 µJ`; `eg=False`: `57.87 J`; `rc=True`: non-convergent end drift `867→9571 J` | **PASS / W05-04** |
| **6** | `stiffness_gradient` across `0.05°` `cyl_tab` knot & exact fallback | Smooth derivative | `tab` has `4.23 N·m` step jump; `exact` fallback has `1.4–8.8 N·m` nested finite-diff cancellation noise (`exact` Radau stalled) | **FAIL (W05-03)** |
| **6** | `phase_summary` zero-crossing power (`+100 → -100 kW`) | `25.0 kJ` pos & neg | Returns `50.0 kJ` (`+100%` overestimate on crossing interval; `+0.0057%` on `0.01 s` clay cycle) | **ANOMALY (W05-12)** |
| **7** | `60 s` boom move (`1200` holds, payload drop at `30 s`) | Stable, no drift/leak | `wall=51.85 s` (`1.16×` RT), `RSS 600.6→603.4 MB`, `q2_ptp(50..60s)=2.34e-8 rad`, finite | **PASS** |
| **7** | `3×` consecutive `18 s` cycles (`54.04 s`, `1081` holds) | Stable, repeatable, no leak | `wall=212.54 s` (`0.25×` RT), `RSS=603.4 MB` (+0 MB), `E_drive=[378.47, 382.34, 383.20] kJ`, finite | **PASS** |
| **8** | `dt` & `rtol` convergence (boom move + clay cycle) | Monotone convergence | Clean tolerance (`Linf(q)=1.16e-9 / 9.45e-9 rad` at `1e-6`) and 1st-order ZOH `dt` convergence (Tables 3.1–3.4) | **PASS** |

---

## 5. Test Coverage Gap Analysis & Verification of Codex SW-001..013 Claims

### 5.1 Independent Verification of Codex SW-001..013 (`docs/j1_resolution.md`)

| ID | Codex Claimed State | Independent Audit Verdict | Live Code Evidence & Remaining Gaps |
|---|---|---|---|
| **SW-001** | Verified | **Confirmed with Caveat (`W05-03`)** | `flex8dof.py:246-263` & `test_j1_energy_audit.py` pass (`peak drift = 2.3e-5 J` at `1e-8`). Caveat: finite-diff `stiffness_gradient` crashes near `strict_geometry` bounds, jumps at `cyl_tab` knots, and suffers cancellation on exact fallback. |
| **SW-002** | Verified | **Confirmed** | `tools/j1_calibrate.py:144-168` (`ground_nodes`, `saved_cases`) selects by column/row name, rejects duplicates and inconsistent poses (`test_j1_mechanics.py:11-20`). |
| **SW-003** | Verified | **Confirmed** | `flex8dof.py:227-233` (`drive_power`) separates pre-loss gross power from `boom_losses`; `j1_cycle_env.py:126-127` clips gross before subtracting losses (`test_j1_supply.py:11-20,88-96`). |
| **SW-004** | Verified | **Confirmed with Gap (`W05-07`)** | `flex8dof_env.py:78-86` and `flex8dof_ctrl.py:231-242` match trapezoidal link work and mean torque (`test_j1_controls_v2.py:100-109`). Gap: `tools/j1_link.py:119` still uses unweighted `np.mean()` instead of trapezoidal mean. |
| **SW-005** | Verified | **Confirmed with Caveat (`W05-12`)** | `flex8dof_cycle.py:226-265` splits off-grid boundaries, uses `left_power_kW`, clips to `t[-1]`, and returns `NaN` for empty-sample peaks. Caveat: zero-crossing intervals overestimate pos/neg work (`O(dt_eval)`). |
| **SW-006** | Verified | **Confirmed with Gap (`W05-07`)** | `flex8dof_ctrl.py:19-22` (`check_solution`) guards `run_move`, `run_cycle`, `FlexBoomEnv`, and `CycleEnv`. Gap: `tools/j1_link.py:107` does **not** call `check_solution` (only checks `sol.success`). |
| **SW-007** | Verified | **Confirmed with Critical Gap (`W05-01`)** | `j1_hydraulics.py:8` (`POWER_REFERENCE_W`) is cleanly documented as normalization-only. Critical gap: `configs/27_j1_protocol.yaml` "frozen numerical scales" are stale (`payload_kg` drift `+6.3%`, `angle_rad` drift `5.86×`), breaking `tools/j1_protocol.py:235`. |
| **SW-008** | Verified | **Confirmed with Caveat (`W05-11`)** | `soil.py:60-80` validates inputs and allows `width_m=0`; `bucket_soil.py:128-134` calls direct FEE for `d > 1.0 m`. Caveat: `fee_table` does not mask `P < 0` before `.min(axis=2)` and `fee()` rounds `alpha` to nearest `1°`. |
| **SW-009** | Verified | **Confirmed** | `bucket_soil.py:149-151` projects fill velocity onto commanded travel (zero fill on reverse/dwell), and `cutting_vector` uses orthogonal basis (`test_j1_mechanics.py:61-75`). |
| **SW-010** | Verified | **Confirmed with Gap (`W05-07`)** | `flex8dof_pins.py:102-157` defaults to `aligned_pins`, clips `arccos`, guards `_u` and `cond(matrix) >= 1e8`. Gap: legacy `pin_positions()` (`line 58-72`) still silently clamps non-closing four-bars (`1.40 m` link error). |
| **SW-011** | Verified | **Confirmed** | `flex8dof.py:30,32` imports `DP.BOOM_LENGTH_OFFICIAL_M` (`6.245`) and `DP.LCA_STROKE_M` (`1.440`); `dx300_params.py:30` preserves historical `STROKE_M = 1.450`. |
| **SW-012** | Partial | **Confirmed Partial (`W05-08, W05-13`)** | `rl/20_p1_summary.py` pins `BC_RUN`; `rl/16` guards replay buffer; `rl/15` checks both pressure signs; `rl/26` uses `p["relief"]/1e5`; `flex8dof.py:81-84,148` locks `_TABS` read-only and checks `_pin_signature`. Legacy `rl/20-26` still lack `runlog`/Hydra; `j1_verify_local.sh` omits `dx300_params.py` from `inputs.sha256`. |
| **SW-013** | Verified | **Confirmed** | `flex8dof_cycle.py:190,197-212` delegates saturation to `F.drive_power` and records `pp.get('payload_kg', 0.0)`; `flex8dof_ctrl.py:187-192` (`with_payload`) preserves `bucket_empty_kg` across repeated updates (`test_j1_controls_v2.py:112-122`). |

### 5.2 Test Coverage Gap Analysis

Despite 50 test files (224 tests), critical software and numerical edge cases have **zero test coverage**:
1. **No negative/invalid parameter tests** for `F.params`, `C.setup`, `F.kvec`, `F.dyn`, `F.boom_cyl`, `Y.Reference`, or `FlexBoomEnv.step([np.nan])`.
2. **No boundary-proximity tests** for `stiffness_gradient` near `strict_geometry` stroke limits or across `cyl_tab` knots / pin-modified exact fallback.
3. **No test for `tools/j1_protocol.py:232-237`** against live `configs/27_j1_protocol.yaml` zero-residual PD evaluation — which is why `W05-01` (`ok_mass = False` on every episode!) went undetected by `test_j1_protocol_v2.py`!
4. **No test for off-grid `payload_step`** or non-integer `T / dt` in `run_move` / `FlexBoomEnv`.
5. **No test for `v_eps <= 0`** in `boom_losses` (causes infinite hang in Radau).
6. **No test for `tools/j1_verify_local.sh` hash completeness** or clean-tree/non-mutating execution.
7. **No automated CI or regression test for `ruff` / `black` cleanliness** or `pyproject.toml` editable installation.

---

## 6. Performance & Determinism Profiling

### 6.1 Full Clay Cycle Runtime Profile (`ws05_long_perf_fast.py`)

Single full `18.0 s` clay cycle (`24_flex8dof_cycle_fast`, `dt = 0.05 s`, `fine = 0.01 s`, `pin_every = 2`, `elastic_gradient = True`, `nominal_control = True`, `OMP_NUM_THREADS=1`):
- **Wall-clock time:** **`62.715 s`** (`174.21 ms / 50 ms hold`, **`0.29×` real-time**; `60,960,882` Python calls).
- **Solver work:** `360` `solve_ivp` calls → `10,754` Radau steps (`~29.9` steps per 50 ms hold, mean internal step `1.67 ms`), `965` finite-difference Jacobians, `103,240` `F.dyn` evaluations (`99,637` inside Radau + `3,603` inside `_history` / `forces` / `pin_forces`).

| Function (`file:line`) | Calls | Self Time [s] | Cum. Time [s] | % Total | Root Cause / Optimization Lever |
|---|---:|---:|---:|---:|---|
| `flex8dof.kvec` (`:170`) | `419,264` | `6.314` | `27.339` | **43.6%** | Called **4.06× per `dyn()`**: `1×` in `spring_torque`, `2×` in `stiffness_gradient`, `1×` in `actuator_loop`! |
| `flex8dof.cyl_tab` (`:143`) | `1,057,614` | `4.361` | `20.435` | **32.6%** | `2.12M` `np.interp` binary searches on a uniform `0.05°` grid + `1.06M` `_pin_signature` calls! |
| `flex8dof.stiffness_gradient` (`:246`) | `103,240` | `1.142` | `14.621` | **23.3%** | Two full `kvec()` calls + two 4×4 `np.diag` allocations per RHS evaluation. |
| `flex8dof_cycle.actuator_loop` (`:117`) | `106,841` | `1.165` | `13.198` | **21.0%** | Calls `kvec(q_ref)` + dense 4×4 `np.linalg.solve(K, G)` inside Radau RHS! |
| `radau._dense_num_jac` | `965` | `0.053` | `8.178` | **13.0%** | 16 finite-difference RHS calls per Jacobian refresh (no analytical/block-sparse `jac`). |
| `numpy.linalg.solve` | `210,983` | `2.192` | `4.414` | **7.0%** | Over half (`106,841`) are trivial **diagonal** solves `G / k` inside `actuator_loop`! |
| `flex8dof._pin_signature` (`:138`) | `1,057,614` | `2.052` | `3.489` | **5.6%** | Allocates 10 nested tuples via generator (`9.52M` genexpr calls) on every single `cyl_tab` lookup! |
| `numpy.diag` | `626,709` | `1.532` | `2.635` | **4.2%** | Repeated 4×4 dense diagonal matrix creation/extraction instead of 1D vector `k * (th - q)`. |

Additionally, in `flex8dof_cycle._history()` (`:205-221`), `F.forces()` calls `F.dyn()` once per sample (`1,801` calls), and `P.pin_forces()` (`flex8dof_pins.py:137-138`) calls `F.forces()` **and** `_accels()` (each calling `F.dyn()` again) — **3× redundant `F.dyn()` evaluations** per pin sample.

**Estimated Speedup Without Changing Physics:** Returning 1D `k_diag` internally, replacing `np.interp` on uniform `tab3`/`tab4` with O(1) index interpolation + cubic spline/analytical `dk/dq` (eliminating `stiffness_gradient`'s 2× `kvec()`), caching `_pin_signature` once per `run_cycle`/`step`, and replacing diagonal `np.linalg.solve(K, G)` with `G / k_diag` eliminates ~65–75% of wall-clock time (**`62.7 s → ~16–20 s`, ~1× real-time**) — critical if L27 SAC training (`270 cycles × 3 seeds = 810 cycles`, currently `~14 hours` on CPU!) is ever resumed.

### 6.2 Determinism & Long-Duration Stability

- **Repeated clay cycle (`Y.run_cycle`):** Bitwise identical across all 8 channels (`q, qd, th, thd, pressure_bar, power_kW, loss_kW, payload`, `max_abs_diff = 0.0`).
- **Seeded `CycleEnv` with reset jitter (`initial_boom_span_rad = 0.01`, `seed = 42`, 10 steps):** Bitwise identical observations and rewards.
- **60 s boom move (`1,200` holds, payload step at `30 s`):** `51.85 s` wall (`1.16×` real-time), `RSS 600.6 → 603.4 MB`, steady-state `q2` peak-to-peak `2.34e-8 rad`, `max |qd| = 1.08e-8 rad/s`.
- **54.04 s `3×` consecutive cycles (`1,081` holds):** `212.54 s` wall (`0.25×` real-time), `RSS = 603.4 MB` (0.0 MB growth), `E_drive = [378.47, 382.34, 383.20] kJ` (first cycle starts from rest; cycles 2–3 repeat cleanly).

---

## 7. Findings Register

Evidence levels: **E1** = static code inspection; **E2** = unit/regression verification; **E3** = quantitative convergence/profiling experiment; **E4** = adversarial failure/crash reproduction; **E5** = analytical/mathematical proof.

| ID | Sev | Location (`file:line`, SHA `70163d6`) | Evidence | Summary & Repro | Consequences | Recommended Fix & Acceptance Criteria | Deps / Owner |
|---|---|---|---|---|---|---|---|
| **W05-01** | **P1** | `configs/27_j1_protocol.yaml:5-9`, `tools/j1_protocol.py:30-31,232-237` | E1, E3, E4 | **Stale L27 protocol baselines permanently break convergence gate and distort reward `34.4×`.** Repro: run `.venv/bin/python -m tools.j1_verify` → live clay zero-residual PD gives `payload_kg = 1467.763370`, `drive_kJ = 485.997726`, `rms_rad = 0.079100`, `peak_deg = 8.6835`, vs config `1380.526063`, `507.453666`, `0.013490`, `2.2467`. `np.isclose(1467.763, 1380.526, rtol=1e-6)` is `False`. | Every training/evaluation episode fails `ok`, so `plateau()` is permanently `False`; RL tracking term is over-weighted `34.4×` relative to energy (`reward = -12,723`). | Re-derive `27_j1_protocol.yaml` scales from the frozen post-correction PD baseline (or compute dynamically on init) and add a pytest asserting zero-residual `Protocol` passes `ok` on `configs/27_j1_protocol.yaml`. **AC:** `ok == True` for zero-residual PD; reward components balanced (`O(1)` per hold). | Gate 2 / Codex |
| **W05-02** | **P1** | `dx300sim/flex8dof.py:18,97,170,212,253`, `dx300sim/flex8dof_ctrl.py:54,187`, `dx300sim/flex8dof_env.py:65`, `dx300sim/flex8dof_cycle.py:67` | E1, E4 | **Missing physical-domain & input validation causes silent corruption and a Radau hang.** Repro (`ws05_adversarial_1_to_6.py`): (a) `v_eps=0` hangs Radau `>120 s` on `0.1 s`; (b) `payload_kg=-5000` gives `min_eig(M)=-1.46e5` silently; (c) `beta<0`, `Vh<=0` give negative/`inf` `K`; (d) `NaN` in `x` or `FlexBoomEnv.step([nan])` leaks into Radau; (e) `Reference` accepts `vmax=0`, `amax<0` with `inf-inf=nan`; (f) `boom_cyl` coinciding pins return `(0.0, nan)`. | Silent unphysical trajectories, cryptic internal crashes, or indefinite hangs in sweeps/RL exploration. | Add `validate_params(p)` called in `setup`/`run_move`/`run_cycle`/`Env.__init__`, guard `L <= 0` in `boom_cyl`, `v_eps <= 0` in `boom_losses`, finite action in `FlexBoomEnv.step`, and `vmax > 0, amax > 0` in `Reference.__init__`. **AC:** All 11 CAT2/CAT5 invalid cases raise explicit `ValueError`. | None / Codex |
| **W05-03** | **P1** | `dx300sim/flex8dof.py:112-135,143-160,246-250` | E1, E3, E4, E5 | **`stiffness_gradient` crashes inside valid `strict_geometry` domain, jumps `4.23 N·m` at `0.05°` table knots, and suffers nested finite-diff cancellation on exact fallback.** Repro: `q2 = q2_min + 2e-7` with `strict_geometry=True, elastic_gradient=True` raises `ValueError`; crossing `tab3` knot `-84.99°` jumps `4.23 N·m`; bypassing `tab` (`arm_cyl` `e=1e-6` inside `step=1e-6`) yields `1.4–8.8 N·m` cancellation noise and stalls Radau. | False stroke-violation crashes near physical limits, Radau step-size chatter across knots, and solver failure whenever pins are edited with `elastic_gradient=True`. | Compute `dL/dq` analytically in `arm_cyl` and `bucket_cyl` (closed-form four-bar velocity ratio); replace linear `cyl_tab` with cubic spline (`CubicSpline`) providing exact `C¹` `L(q)`, `a(q)`, and `da/dq`; compute `dk/dq` analytically from `(L, a, da/dq)` inside `kvec`/`stiffness_gradient` (zero extra `kvec` calls, zero boundary overshoot). **AC:** Valid boundary pose succeeds; `tab` vs `exact` gradient matches `< 1e-4 N·m`; `test_j1_energy_audit.py` passes with lower `nfev`. | W05-09 / Codex |
| **W05-04** | **P2** | `dx300sim/flex8dof.py:236-243`, `dx300sim/flex8dof.py:291-306` | E3, E4 | **Unbounded dynamic pressures (`-74,835 bar`) with `relief_cap=False`, vs tolerance-sensitive non-smooth switching with `relief_cap=True`.** Repro (`CAT3`, `CAT6`): `-10×` relief command produces `-74,834.9 bar` on bucket when `relief_cap=False`; with `relief_cap=True`, `end_drift_J` varies `867 → 8,812 → 9,571 J` across `rtol=1e-4..1e-8` and `nfev` doubles (`3,568 → 6,871`). | Misleading pressure peaks in unconstrained runs and unreliable solver sensitivity in `relief_cap=True` mode without valve states. | Document explicitly in `spring_torque`/`forces` that `relief_cap=False` allows unbounded oil-column pressures; if relief clipping is retained, smooth transition or add solver event detection, and keep physical chamber pressure ODEs tracked under HYD-005. **AC:** Regression test documents bounded vs unbounded pressure behavior and smooth relief transition converges monotonically with `rtol`. | HYD-005 / Codex |
| **W05-05** | **P2** | `dx300sim/flex8dof.py:54,212-224` | E3, E4, E5 | **Stiff non-smooth flow throttle (`c_flow = 1e8`) induces stiffness ratio `2.90×10⁶` and local `+0.18 s⁻¹` eigenvalue without event handling.** Repro (`CAT5`): Jacobian at `thd2 = 0.6 rad/s` yields `min Re(λ) = -522,252 s⁻¹`, `max Re(λ) = +0.18 s⁻¹`, stiffness ratio `2.90e6`. | Severe Radau step shrinkage and Jacobian refresh overhead whenever boom velocity exceeds `Q/A`; precludes non-stiff integrators. | Keep `supply` allocation mode (HYD-002/004) as the replacement for the legacy `c_flow` penalty; if legacy `boom_losses` is kept for historical replay, document its `~2 µs` stiff time constant and optionally smooth the `w_hi`/`w_lo` corner. **AC:** Spectrum and solver `nfev` documented; `supply` mode remains free of `c_flow`. | HYD-004 / Codex |
| **W05-06** | **P2** | `dx300sim/flex8dof_ctrl.py:215,219`, `dx300sim/flex8dof_env.py:66`, `dx300sim/flex8dof_cycle.py:156`, `dx300sim/j1_cycle_env.py:41` | E1, E4 | **Off-grid `payload_step` silently dropped and non-integer `T/dt` silently rounded.** Repro (`CAT2`): `FlexBoomEnv(payload_step=(0.075, 2000))` at `dt=0.05` never switches payload (`actual=0.0`); `run_move(..., T=0.125, dt=0.05)` stops at `t=0.10 s`. | Silent experiment misconfiguration when `dt` or `payload_step` is varied in sweeps. | Validate `payload_step[0]` lies on the `dt` grid (or trigger once on `k*dt >= t_step - 1e-9` and raise if `not isclose` when strict); validate `T` / `ref.T` is an integer multiple of `dt` (or warn/handle final partial step explicitly). **AC:** Unit tests verify off-grid `payload_step` raises `ValueError` (or triggers deterministically) and non-integer `T/dt` is rejected/handled cleanly. | None / Codex |
| **W05-07** | **P2** | `tools/j1_link.py:107-119`, `dx300sim/flex8dof_pins.py:58-72` | E1, E4 | **Incomplete solver guard & quadrature parity in `tools/j1_link.py`; unguarded non-closing four-bar in legacy `pin_positions()`.** Repro: `tools/j1_link.py:107` omits `C.check_solution` and line 119 uses unweighted `np.mean(link)` instead of `trapezoid/dt`; `P.pin_positions(q4=+65°)` silently returns `1.284 m` rocker and `1.401 m` link length violations. | `j1_link.py` can silently accept truncated/NaN solver outputs and endpoint-biased means; legacy `aligned_pins=False` silently fabricates broken geometry. | Replace `if not sol.success` with `C.check_solution(sol, grid[1:])` and `np.mean(...)` with `trapezoid(..., t) / dt` in `tools/j1_link.py`; add the `abs(L_ROCKER - L_LINK) < dd < L_ROCKER + L_LINK` closure check to `flex8dof_pins.pin_positions()`. **AC:** `test_j1_controls_v2`-style monkeypatch fails closed on `j1_link.py`; `pin_positions(q4=+65°)` raises `ValueError`. | None / Codex |
| **W05-08** | **P2** | `.github/`, `pyproject.toml:1-12`, `.pre-commit-config.yaml`, `tools/j1_verify_local.sh:16-18` | E1, E2 | **No CI workflow, non-installable package, 276 ruff / 11 black failures in `dx300sim/`, and `j1_verify_local.sh` omits `dx300_params.py` from hash manifest.** Repro: `ls .github/workflows` fails; running any script outside repo root fails without `PYTHONPATH=.`; `comm -23` shows `dx300_params.py`, `boom_geometry.py`, `runlog.py` omitted from `inputs.sha256`. | Regressions, lint errors, and unhashed parameter edits (`BOOM_LENGTH_OFFICIAL_M`, `LCA_STROKE_M`) can land undetected. | Add `[build-system]` + `[project]` to `pyproject.toml` (`pip install -e .`), add GitHub Actions CI running `pytest` + `ruff` + `black --check` on `dx300sim/` & `tools/j1_*.py`, clean unused locals in `bucket_soil.py:55`, and change `tools/j1_verify_local.sh:17` to hash `dx300sim/*.py`. **AC:** `pip install -e .` works, CI green, `inputs.sha256` includes all 15 `dx300sim/*.py` files. | None / Codex |
| **W05-09** | **P2** | `dx300sim/flex8dof.py:138-183,246`, `dx300sim/flex8dof_cycle.py:117-122,205-221`, `dx300sim/flex8dof_pins.py:137-138` | E3 | **Severe hot-path performance bottlenecks (`62.7 s` / `0.29×` RT per clay cycle).** Repro (`ws05_long_perf_fast.py` `cProfile`): `kvec` called `419k` times (43.6% runtime), `cyl_tab` `1.06M` times (32.6%) with `2.12M` `np.interp` + `1.06M` `_pin_signature` allocations (5.6%), `107k` dense `np.linalg.solve` on diagonal `K` in `actuator_loop` (7.0%), and `3×` redundant `F.dyn` in `_history`/`pin_forces`. | Slows verification suites and makes 270-cycle × 3-seed L27 RL training take `~14 h` on CPU. | Add 1D `kvec_diag(q, p)` + O(1) uniform-grid spline lookup + cached pin signature + analytical `dk/dq` (joint with W05-03) + `G / k_diag` in `actuator_loop` + pass `acc`/`qdd` from `F.forces` to `pin_forces`. **AC:** Clay cycle runtime drops `>= 3×` (`< 20 s`) with trajectory match `< 1e-9 rad` (except intentional spline smoothness improvement). | W05-03 / Codex |
| **W05-10** | **P3** | `dx300sim/j1_cycle_env.py:119,148` | E1 | **Implicit config-key coupling gates pressure-ratio monitoring on `"peak_deg" in self.cfg`.** Repro: `CycleEnv(OmegaConf.load("configs/27_j1_cycle.yaml"))` omits `info["pressure_ratio"]`, while `27_j1_protocol.yaml` enables it solely because it happens to contain `peak_deg`. | Fragile hidden contract; editing unrelated protocol metadata silently breaks `Protocol` (`frame.pressure_ratio.max()`). | Replace `"peak_deg" in self.cfg` with an explicit boolean config/constructor flag `monitor_pressure: bool = True` (default `True` or passed explicitly by `Protocol`). **AC:** `pressure_ratio` presence controlled explicitly, independent of `peak_deg`. | None / Codex |
| **W05-11** | **P3** | `dx300sim/bucket_soil.py:89-99,125-134` | E1, E5 | **Nearest-neighbor `1°` rounding in `SoilContact.fee()` and unmasked negative `P` in `fee_table()`.** Repro: `i = int(round(alpha - self.al[0]))` hardcodes `1°` spacing and jumps discontinuously at `k + 0.5°`; `fee_table` takes `P.min(axis=2)` without masking `P < 0`, unlike `soil.fee_force`. | Artificial step discontinuities in cutting resistance during digging; custom soils with negative adhesion factors fail inconsistently between `fee_force` and `fee_table`. | Use bilinear interpolation in `(alpha, d)` (via `np.searchsorted` / `RegularGridInterpolator`) in `SoilContact.fee()` and mask `P < 0` or document domain alignment with `soil.fee_force`. **AC:** `SoilContact.fee(d, alpha)` is continuous in `alpha` and agrees with `soil.fee_force` within `< 0.1%`. | MECH-08 / Codex |
| **W05-12** | **P3** | `dx300sim/flex8dof_cycle.py:245-248`, `dx300sim/j1_cycle_env.py:127-128`, `tools/j1_energy.py:169` | E3, E5 | **Sign-separated power quadrature overestimates positive & negative work on zero-crossing intervals.** Repro: on `P(t) = 100 → -100 kW` over `[0, 1]`, `phase_summary` returns `50.0 kJ` vs exact `25.0 kJ` (`+100%`). On `0.01 s` clay cycle (`rl/25_cycle_clay_stiffdig.npz`), bias is `+0.0292 kJ` (`+0.0057%`). | First-order `O(dt_eval)` positive/negative energy bias whenever power changes sign; negligible at `2.5–10 ms` but noticeable on `50 ms` grids. | Compute exact piecewise-linear split on sign-crossing intervals (`a*b < 0`: `pos = 0.5*dt*a^2/(a-b)` when `a>0`) in a shared helper used by `phase_summary`, `CycleEnv`, and `j1_energy`. **AC:** Exact `25.0 kJ` on synthetic linear crossing test; preserves energy ledger identity `pos - neg == trapezoid(P)`. | None / Codex |
| **W05-13** | **P3** | `dx300sim/runlog.py:55,65,85,144`, `rl/20..26*.py` | E1 | **`runlog.py` provenance & concurrency gaps.** `PYTHONHASHSEED` set post-startup (no-op in current process); no CUDA seed; `_git_dirty()` ignores untracked `.py`/`.yaml` files; concurrent `runs.csv` appends have no file lock; legacy `rl/20–26` scripts bypass `runlog`/Hydra. | Incomplete provenance if untracked code is imported or parallel jobs write `runs/runs.csv` simultaneously. | Add `torch.cuda.manual_seed_all(seed)` (if `torch.cuda.is_available()`), wrap `runs.csv` append in `fcntl.flock`, and report untracked `.py`/`.yaml` files in `meta.json` (`untracked_code`). **AC:** Parallel `start_run`/`finish` stress test writes intact CSV rows; `meta.json` records untracked code files. | None / Codex |
| **W05-14** | **P3** | `dx300sim/flex8dof_env.py:38,107` | E2 | **Unbounded `-inf/+inf` observation spaces emit 4 Gymnasium warnings on every pytest run.** Repro: `pytest tests/test_flex8dof_env.py -W default` emits 4 `UserWarning`s from `env_checker.py:372,376`. | Noisy test output that masks real warnings during CI/development. | Replace `-np.inf, np.inf` with generous finite physical bounds (e.g., `low=[-np.pi, -20.0, -2*np.pi]`, `high=[np.pi, 20.0, 2*np.pi]`, plus `[-1.0, 1.0]` for `integ` in `FlexBoomResidualEnv`). **AC:** `pytest -W error::UserWarning tests/test_flex8dof_env.py` passes with 0 warnings. | None / Codex |
| **W05-15** | **P4** | `docs/j1_resolution.md:15`, `requirements-math.txt:3,6`, `.pre-commit-config.yaml:23` | E1 | **Broken documentation link & minor environment spec drift.** `docs/j1_resolution.md:15` links to missing `docs/j1_corrections.md`; `requirements-math.txt` claims Python 3.13 (`.venv` is 3.12.3) and lists uninstalled `casadi==3.8.2`; `.pre-commit-config.yaml` pins `black 24.10.0` vs `.venv` `26.12.0`. | Broken audit trail link and minor onboarding friction. | Fix or add `docs/j1_corrections.md`, align `requirements-math.txt` comment/install state and `.pre-commit-config.yaml` black version. **AC:** All markdown links in `docs/j1_resolution.md` resolve; dependency files match `.venv`. | None / Codex |

---

## 8. Recommended Concrete Patches for Codex

> **Note:** Per audit rules, none of the patches below have been applied to the repository. They are specification-grade diffs for Codex to apply, test, and verify on a feature branch.

### Patch 1 — Refresh Stale L27 Protocol Scales & Gate (`W05-01`)

```diff
--- a/configs/27_j1_protocol.yaml
+++ b/configs/27_j1_protocol.yaml
@@ -2,11 +2,11 @@
 seeds: [0,1,2]
 soil: clay
 holds: 360
-angle_rad: 0.013489639126034058
-drive_kJ: 507.4536656057874
-terminal_rad: 0.025794013812935918
-peak_deg: 2.246652347819798
-payload_kg: 1380.5260625274225
+# Re-baselined on post-correction deterministic PD clay cycle (SHA 70163d6, tools.j1_verify):
+angle_rad: 0.07910032539448733
+drive_kJ: 485.99772627000067
+terminal_rad: 0.025485881428826296
+peak_deg: 8.683500580659478
+payload_kg: 1467.7633695451216
 mass_rtol: 1e-6
```
*(Also add `monitor_pressure: true` and decouple `j1_cycle_env.py:119,148` from `"peak_deg" in self.cfg` per `W05-10`.)*

### Patch 2 — Core Physical-Domain & Input Guards (`W05-02`, `W05-06`)

```diff
--- a/dx300sim/flex8dof.py
+++ b/dx300sim/flex8dof.py
@@ -98,9 +98,11 @@ def boom_cyl(t, p):
     """Boom cylinder length L(q2) and moment arm dL/dq2 (closed form)."""
     a = t - p['thref']; c, s = math.cos(a), math.sin(a)
     cx, cy = p['Cref']; bx, by = p['Bpin']
     dx, dy = c*cx - s*cy - bx, s*cx + c*cy - by
     L = math.hypot(dx, dy)
+    if not math.isfinite(L) or L <= 1e-12:
+        raise ValueError(f"Invalid boom cylinder length L={L}")
     dL = (dx*(-s*cx - c*cy) + dy*(c*cx - s*cy))/L
     return L, dL
@@ -170,6 +172,10 @@ def cyl_arms(q, p):
 def kvec(q, p):
+    if not np.isfinite([p['beta'], p['Vh']]).all() or p['beta'] <= 0 or p['Vh'] <= 0:
+        raise ValueError("Bulk modulus beta and dead volume Vh must be finite and positive")
     k = p['k'].copy(); b, r, s, _ = p['cyl'][0]; AA = math.pi/4*b**2; AB = AA - math.pi/4*r**2
+    k[0] = 2 * p['beta'] * p['Dm']**2 / 0.002 * p['ig']**2
@@ -212,6 +218,8 @@ def boom_losses(q, thd, p):
     """Torque lost on the boom actuator: cylinder friction (Coulomb + viscous) and the pump-flow
     limit -Q/A_rod <= v <= Q/A_head on the rod speed v = r thd2, as a stiff throttle."""
+    if not math.isfinite(p['v_eps']) or p['v_eps'] <= 0:
+        raise ValueError("Smooth Coulomb scale v_eps must be finite and positive")
     b, rr, _, _ = p['cyl'][0]; AA = math.pi/4*b**2; AB = AA - math.pi/4*rr**2
@@ -253,6 +261,10 @@ def stiffness_gradient(q, th, p, step=1e-6):
 def dyn(t, x, p):
+    if not np.isfinite(x).all():
+        raise ValueError("Nonfinite state passed to dyn()")
+    if np.any(np.asarray(p['m']) <= 0) or np.any(np.asarray(p['Ic']) <= 0) or p['I1'] <= 0:
+        raise ValueError("Link masses and inertias must be strictly positive")
     q, qd, th, thd = x[:4], x[4:8], x[8:12], x[12:16]
```

```diff
--- a/dx300sim/flex8dof_env.py
+++ b/dx300sim/flex8dof_env.py
@@ -35,7 +35,7 @@ class FlexBoomEnv(gym.Env):
         self.payload0, self.payload_step = float(payload_kg), payload_step
         self.base = C.setup(payload_kg=0.0, relief=True, boom_losses=boom_losses, arm_bucket_pins=arm_bucket_pins)
         self.action_space = spaces.Box(-1.0, 1.0, (1,), np.float32)
-        self.observation_space = spaces.Box(-np.inf, np.inf, (3,), np.float32)
+        self.observation_space = spaces.Box(
+            np.array([-np.pi, -20.0, -2*np.pi], np.float32),
+            np.array([np.pi, 20.0, 2*np.pi], np.float32),
+            dtype=np.float32,
+        )
@@ -62,7 +66,12 @@ class FlexBoomEnv(gym.Env):
     def step(self, action):
+        a_arr = np.asarray(action, dtype=float).ravel()
+        if a_arr.size != 1 or not math.isfinite(a_arr[0]):
+            raise ValueError(f"Expected one finite scalar action, got {action!r}")
-        u = float(np.clip(action[0], -1, 1))
+        u = float(np.clip(a_arr[0], -1, 1))
```

```diff
--- a/dx300sim/flex8dof_cycle.py
+++ b/dx300sim/flex8dof_cycle.py
@@ -67,6 +67,10 @@ class Reference:
     def __init__(self, waypoints, vmax, amax, dwell=0.5):
+        if len(waypoints) < 2:
+            raise ValueError("Reference requires at least two waypoints")
         self.wp = [np.radians(np.asarray(w['q_deg'], float)) for w in waypoints]
         self.vmax, self.amax = np.asarray(vmax, float), np.asarray(amax, float)
+        if not (np.isfinite(self.vmax).all() and np.isfinite(self.amax).all()
+                and np.all(self.vmax > 0) and np.all(self.amax > 0) and dwell >= 0):
+            raise ValueError("vmax and amax must be finite positive; dwell >= 0")
```

### Patch 3 — Analytical Lever Derivative, Cubic-Spline Table & Exact `dk/dq` (`W05-03`, `W05-09`)

1. Replace finite-difference `arm_cyl` (`flex8dof.py:112-117`) with closed-form `L = hypot(dx, dy)`, `dL/dq3 = ((r_C1 x d) · z_hat) / L`, and `d²L/dq3²` analytically.
2. Replace finite-difference `bucket_cyl` (`flex8dof.py:120-135`) with exact four-bar velocity-ratio differentiation (differentiating the circle-intersection closure equations `(E - C3)·(E - C3) = l1²` and `(E - D)·(E - D) = l2²` gives a 2×2 linear solve for `dE/dq4`, hence exact `dL/dq4 = (E - C2)·(dE/dq4) / L` with zero finite-difference step `e`).
3. Fit `scipy.interpolate.CubicSpline` to `L(q)` (or store uniform-grid cubic spline coefficients) for `tab3`/`tab4`, returning `(L, dL/dq, d²L/dq²)` in O(1) index arithmetic without binary search or per-call `_pin_signature` allocation.
4. Compute `dk_i/dq_i` analytically by differentiating `k_i(x, a) = beta * (A^2/(A*x + Vh) + B^2/(B*(s-x) + Vh)) * a^2` with respect to `q_i`:
   $$\frac{dk_i}{dq_i} = 2\,\frac{k_i}{a_i}\,\frac{da_i}{dq_i} + \beta\,a_i^2\left(\frac{B^3}{(B(s-x)+V_h)^2} - \frac{A^3}{(Ax+V_h)^2}\right) a_i \cdot \mathbf{1}_{0 < x < s}$$
   This eliminates **all** boundary-overshoot crashes under `strict_geometry=True`, eliminates the `4.23 N·m` knot jumps, eliminates nested finite-diff cancellation, and removes `206,480` `kvec()` calls (`~14.6 s`) per clay cycle!

### Patch 4 — Solver Guard, Legacy Pin Closure & Verification Hash Completeness (`W05-07`, `W05-08`)

```diff
--- a/tools/j1_link.py
+++ b/tools/j1_link.py
@@ -100,14 +100,15 @@
         sol = solve_ivp(
             lambda t, y: F.dyn(t, y, plant),
             (t0, t0 + dt),
             x,
             method="Radau",
-            t_eval=np.linspace(t0, t0 + dt, n + 1)[1:],
+            t_eval=(grid := np.linspace(t0, t0 + dt, n + 1))[1:],
             rtol=cfg.rtol,
             atol=cfg.atol,
         )
-        if not sol.success:
-            raise RuntimeError(sol.message)
+        C.check_solution(sol, grid[1:])
         X = np.vstack([x, sol.y.T])
         t = np.r_[t0, sol.t]
         ...
         if mode in ("raw", "transmitted"):
-            ctrl.measured(factor * np.mean(raw if mode == "raw" else link))
+            ctrl.measured(factor * float(trapezoid(raw if mode == "raw" else link, t) / dt))
```

```diff
--- a/dx300sim/flex8dof_pins.py
+++ b/dx300sim/flex8dof_pins.py
@@ -65,6 +65,8 @@ def pin_positions(q):
         pos[k] = pos['B3'] + _rot(ph2, LOC[k])
     pos['D1'] = pos['C4'] + _rot(ph3, LOC['D1'])
     v = pos['D1'] - pos['C3']; dd = float(np.linalg.norm(v))
+    if not abs(L_ROCKER - L_LINK) < dd < L_ROCKER + L_LINK:
+        raise ValueError("Four-bar closure lost in pin_positions")
     a = (L_ROCKER**2 - L_LINK**2 + dd**2)/(2*dd); h = math.sqrt(max(L_ROCKER**2 - a**2, 0.0))
```

```diff
--- a/tools/j1_verify_local.sh
+++ b/tools/j1_verify_local.sh
@@ -14,7 +14,7 @@ git diff HEAD -- dx300sim tools tests configs matlab/flex8dof > "$out/local.diff
 python -V
 python -m pip freeze > "$out/packages"
 sha256sum configs/{27_j1_cycle,27_j1_protocol,24_flex8dof_cycle_fast,j1_checks}.yaml \
-    dx300sim/{flex8dof*,j1_*,bucket_soil,soil}.py tools/j1_*.py rl/{j1_inverse,j1_fit}.csv \
+    dx300sim/*.py tools/j1_*.py rl/{j1_inverse,j1_fit}.csv \
     > "$out/inputs.sha256"
```

---

*End of Workstream 05 Audit Report.*
