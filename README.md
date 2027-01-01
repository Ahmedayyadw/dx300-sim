# DX300 excavator digital twin

![stable-baselines3](https://img.shields.io/badge/stable--baselines3-2.9.0-blue)
![PyTorch](https://img.shields.io/badge/PyTorch-2.14-EE4C2C?logo=pytorch&logoColor=white)
![MATLAB Simscape](https://img.shields.io/badge/MATLAB-Simscape-orange)
![tests](https://img.shields.io/badge/tests-pytest-green)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)

This repo simulates the front attachment of a Doosan DX300LCA excavator: swing, boom, arm and bucket. It answers one main question: **how much hydraulic work and pump flow does one full digging cycle need, and how does that change with the soil?**

It is the master's thesis work of Ahmed Ayyad (Automotive Mechatronics M.Sc., Istanbul Okan University, advisor Dr. Can Gökçe).

**All results are simulated. The model has not been validated on a real machine.**

**Contents:** [What it simulates](#what-it-simulates) · [How the model works](#how-the-model-works) · [Current results (J1)](#current-results-j1-22-december-2026) · [Uncertain inputs](#do-the-results-survive-uncertain-inputs-27-december-2026) · [How the results were checked](#how-the-results-were-checked) · [Limits](#limits) · [Install](#install) · [Repository structure](#repository-structure) · [Earlier results](#earlier-results-full-front-attachment-labs-1426) · [Boom-only study](#archive-boom-only-study-labs-0313)

## What it simulates

One full working cycle, in five phases:

| Phase | What happens |
|---|---|
| 1. Dig | The bucket cuts into the soil and fills. Digging stops near a target payload of 620 kg. |
| 2. Curl exit | The bucket curls and leaves the soil. |
| 3. Lift and swing | The boom lifts the load while the machine swings to the truck. |
| 4. Dump | The bucket opens and empties. |
| 5. Swing back | The machine returns to the start position. |

The same cycle runs in three soils: **clay, gravel and sand**.

## How the model works

1. **Motion.** Each of the four joints has two moving parts, the actuator and the link, with a spring between them. The spring stands for the compressible oil. This gives eight degrees of freedom.
2. **Soil.** The cutting force comes from the fundamental earthmoving equation. Friction and the force on the bucket teeth are added. The load in the bucket grows while it digs.
3. **Hydraulics.** The model turns joint speeds into oil flow and compares the total with what the two pumps can supply: 2 × 247 = 494 L/min.
4. **Control.** A controller follows the planned motion. Relief limits cap the actuator torque.
5. **Energy.** The positive work of the four actuators is added up over the cycle. This is hydraulic work, not fuel.

The equations are in [Equations and scope](#equations-and-scope).

## Current results (J1, 22 December 2026)

At the original speed, the cycle needs 5.0 to 6.6 % more flow than the pumps can supply. Making the dig and the lift-swing 12 % longer fixes this in all three soils and adds about 1 second.

| Soil | Payload [kg] | Cycle [s] | Positive hydraulic work [kJ] | Work per tonne [kJ/t] | Peak flow [L/min] |
|---|---:|---:|---:|---:|---:|
| Clay | 623.2 | 19.00 | 409.9 | 657.7 | 481.3 |
| Gravel | 620.8 | 18.95 | 385.4 | 620.9 | 489.3 |
| Sand | 618.2 (target 620) | 18.90 | 346.7 | 560.8 | 493.2 |

**How to read it:** clay needs the most work per tonne and sand the least. Sand comes closest to the 494 L/min flow limit.

![Left: peak pump flow in each phase for clay, gravel and sand against the 494 L/min limit. Right: share of positive work per actuator](docs/figures/j1_freeze_v1.png)

*Left: peak pump flow in each phase. Lift and swing needs the most flow. Right: share of the work per actuator for the original speed (1), the J1 cycle (1.12) and a slower cycle (1.35). In the J1 cycle the boom does 56 to 67 % of the work.*

See the [evidence for each number](docs/j1/evidence_ledger.md) and the [figures](figures/j1). The exact version that produced this table is the tag [`j1-freeze-v1`](https://github.com/Ahmedayyadw/dx300-sim/tree/j1-freeze-v1).

## Do the results survive uncertain inputs? (27 December 2026)

34 uncertain inputs were varied together in 128 input sets, in all three soils. The decision rule was written before the study ran.

| Statement | True in the sets that finished |
|---|---:|
| The boom does the most work | 62 of 62 |
| Work: clay, then gravel, then sand | 51 of 62 |
| Both pumps together stay under 494 L/min | 24 of 62 |

**How to read it:** the cycle finished in all three soils in only 62 of the 128 sets, because strong clay often did not fill the bucket. No statement passes the strict rule. The flow result above is true for the nominal inputs, but it has almost no reserve.

Method, raw data and known weak points: [J1 uncertainty study](studies/j1_uncertainty/README.md). A second study that repairs some of the weak points is running.

## How the results were checked

- **Second model.** The same motion, soil force and payload were replayed in Simscape. Boom, arm and bucket torque errors (NRMSE) are at most 10 % in every phase. Swing is not included.
- **Energy balance.** The unexplained energy is below 0.4 J at a 0.25 ms output step, out of 347 to 410 kJ per cycle.
- **Automated tests.** The full test run of the frozen version gave 452 passed and 1 skipped. After J1 was merged into `master`, the three J1 cases were rerun and gave identical values.

## Limits

- There are no measurements from a real machine. Simscape uses the same motion and loads, so it checks the calculation and not reality.
- Some arm and bucket pin positions are estimated.
- The J1 cycle is designed for the total flow of the two pumps, not for each pump. Whether the bucket fits one pump depends on how much oil its circuit reuses, which is unknown ([details](studies/j1_uncertainty/README.md#one-assumption-that-was-never-varied)).
- Sand stops 1.8 kg below the target payload.
- PD, LQR and ADRC were also tried on this cycle. They need more flow than the pumps can supply, so they are not compared here.

The full list is in the [J1 limitations](docs/j1/limitations.md).

## Install

Run everything from the repo root.

```bash
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt -r requirements-math.txt
python -m pytest -q
```

The Lab 13 offline learners (BC, CQL, IQL) run in a separate environment, `.venv-d3rlpy`, with d3rlpy 2.8.1 ([docs/13_benchmark.md](docs/13_benchmark.md)). It is separate because d3rlpy pins gymnasium 1.0.0, while `.venv` has 1.4.0:

```bash
python -m venv .venv-d3rlpy
.venv-d3rlpy/bin/pip install -r requirements-d3rlpy.txt
```

## Repository structure

```
dx300-sim/
├── dx300sim/            parameters and models
│   ├── flex8dof.py        8-DOF model: parameters, cylinder kinematics, oil-spring stiffness, relief limits, dynamics, forces
│   ├── flex8dof_dyn.py    closed-form M(q), G(q), h(q, q̇) (generated by matlab/flex8dof/gen_fastdyn.py)
│   ├── flex8dof_pins.py   pin forces of every link (Newton, bucket inward)
│   ├── flex8dof_ctrl.py   PD, LQR, ADRC, scenarios, payload handling
│   ├── flex8dof_cycle.py  working-cycle reference, controller and phase summary (Lab 21)
│   ├── flex8dof_env.py    Gymnasium env of the boom on the 8-DOF model (plain and residual)
│   └── dx300_params.py, boom_geometry.py   boom-only study (6.245 m boom, pins, end stops)
├── rl/                  numbered lab scripts with their CSV / PNG / Markdown results next to them
├── matlab/
│   ├── flex8dof/          MATLAB mirror of the 8-DOF model, Lab 21 cycle, 3D animation, force atlas (run_12_force_atlas.m)
│   ├── lab08a/            Simscape Multibody + Fluids boom model (boom-only study)
│   └── lab09b2/           Simscape energy runs (boom-only study)
├── paper/               boom paper sources and figures
├── configs/             Hydra configs including the soil study
├── studies/             J1 uncertainty study: code, raw cases, recount script
├── runs/                run log (runs.csv); trained models stay local (gitignored)
├── ml/                  early fault detection experiments
├── docs/                design notes, parameter audit, payload estimator
│   └── archive/           older reports, sorted by round
├── slides/              presentation material
├── tests/               pytest tests (model, pins, pump energy, seed statistics)
├── requirements.txt     pinned Python dependencies
├── pyproject.toml       pytest, black and ruff settings
├── CITATION.cff
└── LICENSE
```

Older reports are listed in the [archive index](docs/archive/README.md). See also [project status](PROJECT_STATUS.md), [roadmap](ROADMAP.md) and [changelog](CHANGELOG.md).

## Earlier results: full front attachment (Labs 14–26)

These labs came before the frozen J1 cycle. Some use a different payload, bucket radius or relief pressure, so do not compare them directly with the J1 table.

Main relief is 330 kgf/cm² (323.61945 bar). Earlier runs used 330 bar. The B1 and P1 boom benchmarks use a 1.60 m bucket radius. The current cycle configs use 1.802 m identified from a digging-force target.

### Controller benchmark (P1, original cohort)

![Energy vs accuracy on the full model at 323.6 bar: economical PD, residual SAC, plain SAC and behaviour cloning](rl/20_p1_energy_accuracy_relief3236.png)

*Mean mechanical energy per move vs mean boom-tip error on the 8-DOF model, 100 unseen moves (seed 123), main relief 323.6 bar; learners: 3 seeds, 100k steps each. Historical figure from Lab 20. All values are simulation results; arm and bucket pins are ESTIMATED.*

Boom moves on the 8-DOF model (arm and bucket held), 100 unseen moves, full bucket (2,286 kg), 323.6 bar. Mean ± std over seeds ([rl/20_p1_summary_relief3236.csv](rl/20_p1_summary_relief3236.csv)).

| Controller | Seeds | Misses > 20 cm [%] | Mean tip error [cm] | p95 [cm] | E_mech [kJ] | vs PD [%] |
|---|---|---|---|---|---|---|
| Economical PD | – | 0.0 | 0.47 | 0.73 | 142.2 | 0.0 |
| Residual SAC, w = 0.05 | 3 | 0.0 ± 0.0 | 4.92 ± 1.37 | 11.01 | 156.7 ± 1.9 | +10.1 |
| Residual SAC, w = 0.2 | 3 | 2.0 ± 3.5 | 6.54 ± 3.21 | 14.95 | 148.2 ± 1.5 | +4.2 |
| Plain SAC | 3 | 34.0 ± 26.6 | 17.10 ± 6.82 | 35.34 | 158.1 ± 4.7 | +11.2 |
| Behaviour cloning | – | 98.0 | 30.09 | 43.60 | 139.4 | −2.0 |

PD has the lowest mean error in this P1 table. Behaviour cloning uses less absolute work with substantially larger errors. [Lab 20b](rl/20b_seed_stats.py) computes pump estimates and seed statistics.
The [later cohort](rl/20_p1_summary_final.csv) includes four replacement SAC models,
retrained BC and B1. Its plain SAC miss rate is 30.333% and its BC miss rate is
78%. Do not combine the two cohorts. The original summary script selects BC
by log order, so check the selected run before regenerating the historical figure.

### Lab 21: one dig-and-dump cycle, every force recorded

![Pin and cylinder forces over the Lab 21 working cycle](rl/21_flex8dof_cycle_pins.png)

*Dig → lift → swing to truck → dump → swing back, 23.9 s, payload 2,286 kg (1.27 m³ × 1,800 kg/m³, density ESTIMATED), no soil forces. Written by `python rl/21_flex8dof_cycle.py`; joint angles in [rl/21_flex8dof_cycle_motion.png](rl/21_flex8dof_cycle_motion.png), pressures in [rl/21_flex8dof_cycle_pressures.png](rl/21_flex8dof_cycle_pressures.png).*

The [rounded phase data](rl/21_flex8dof_cycle_phases.csv) sum to 447.8 kJ of drive work and 287.6 kJ of negative work. The [21b relief-corrected phases](rl/21b_flex8dof_cycle_relief3236_phases.csv) sum to 453.7 and 293.5 kJ respectively. Actual energy recovery would depend on a separate circuit and its losses.

### Force atlas: design checks (MATLAB, `matlab/flex8dof/run_12_force_atlas.m`)

The [MATLAB force atlas](matlab/flex8dof/README.md) covers free-body balances, decomposition of actuator forces, static load cases and speed sensitivity. Keep historical atlas inputs separate from the current cycle geometry and relief settings.

### Labs 14–21

| Lab | What | Key result |
|---|---|---|
| 14 | Corrected reward (stall term) for the learners on the boom real plant | No controller beats the `economical` PID; the gap does not close ([rl/14_reward_fix.md](rl/14_reward_fix.md)). |
| 15 | Economical PD on the 8-DOF model (15b friction + pump-flow limit, 15c/15d 100 unseen moves + pin forces, 15e at 323.6 bar) | 0 % misses, 0.47 cm mean boom-tip error, 142.2 kJ. |
| 16 | SAC on the 8-DOF model: plain, residual w = 0.05 and w = 0.2, 3 seeds × 100k steps | 9 final models (an 80k backup of residual seed 0 is not used). |
| 17 | Behaviour cloning of the economical PD (offline) | 98 % misses, 30.1 cm, 139.4 kJ at 323.6 bar. |
| 18 | Sensitivity of the PD, ± 20 % per parameter, β = 1.0 GPa, friction × 1.6 | Mean boom-tip error 0.23–0.65 cm (nominal 0.42); friction has the largest effect, β mostly changes the bucket tip ([rl/18_flex8dof_sensitivity.csv](rl/18_flex8dof_sensitivity.csv)). |
| 19 | Evaluation of the trained SAC models on the 100 unseen moves (19b at 323.6 bar) | See the benchmark table. |
| 20 | P1 summary table and figure (20b: seed statistics and pump energy) | Figure in the P1 section above. |
| 21 | Full working cycle with every pin, cylinder and pressure; MATLAB mirror, 3D animation and force atlas | 21b rounded phases, 23.9 s, 453.7 / 293.5 kJ, A1 peak 519 kN. |

### B1 • Model-based boom controllers

[Command limit only](rl/b1_summary.csv) · [Command and oil torque limits](rl/b1_summary_cap.csv)

The following means use the same 100 full-bucket moves per controller, seed 123,
10 s per move, and a common payload estimator. Error is the terminal **boom-tip**
arc error, not bucket position. Pressure is the highest positive boom reading.

| Controller | Error, uncapped → capped (cm) | Peak, uncapped → capped (bar) | Capped p95 error (cm) | Capped absolute work (kJ) | Capped pump estimate (kJ) |
|---|---:|---:|---:|---:|---:|
| PD | 0.471 → 0.471 | 326.785 → 323.619 | 0.734 | 142.295 | 113.371 |
| LQR | 0.177 → 0.176 | 336.118 → 323.619 | 0.266 | 146.974 | 117.161 |
| ADRC | 0.191 → 0.192 | 326.785 → 323.619 | 0.526 | 161.265 | 126.845 |

LQR reduced mean baseline error versus PD at higher absolute work. On the capped
empty-to-full variant, ADRC had the smallest mean error (0.472 cm versus 0.783 cm
for LQR and 2.007 cm for PD). All 12 capped rows report zero misses over 20 cm.
The cap enforces a bound algebraically. The [two-direction audit](docs/engineering_review.md#oil-model-and-relief)
also checks rod-side peaks. No dynamic relief valve was tested.

### Labs 22–25b • Digging resistance, reach and loads

| Study and data | Result and interpretation |
|---|---|
| [22 • Prescribed path](rl/22_bucket_soil_peaks.csv) | Peak total force including soil weight and inertia was 28.101 kN for sand, 75.022 kN for clay and 47.254 kN for gravel. Corrected clay arm torque demand reached 59.0% of the applicable directional limit. |
| [23 • Working range](rl/23_working_range.csv) | Six modeled dimensions differ from the brochure by −2.63% to +2.32%. Largest absolute relative discrepancy is bucket-pin height (8.622 versus 8.855 m). |
| [24 • Overlapped lift and swing](rl/24_flex8dof_cycle_fast_phases.csv) | Rounded phases total 18.02 s and 440.5 kJ drive work. Peak swing pressure is 256.5 bar. The simulation prescribes payload and omits digging resistance. Shared flow remains unverified. |
| [25 • Closed-loop soil](rl/25_cycle_soil_summary.csv) | For clay, boom PD alone collects 19 kg at 0.014 m maximum depth. With the actuator loop during digging it collects 1,381 kg at 0.262 m, with peak contact force 54.3 kN and dig arm pressure 138.8 bar. |
| [25b • Pin reactions](rl/25b_pin_loads_soil.csv) | For the latter clay case the in-plane dig peaks at A, B3 and C4 are 331.5, 307.5 and 163.3 kN. These are simulated reactions, with no stress or fatigue margin inferred. |

Lab 22 uses a prescribed path and a different force definition from Lab 25. Its
old clay arm relief estimate of 126.5% used the wrong external torque sign and
is superseded. The soil strengths and penetration resistance are ESTIMATED.

### J1 L26 • Comparing like payloads

[Three controllers, two digging modes and four conditions](rl/26_cycle_controllers.csv)

In Lab 26, PD, LQR and ADRC acting throughout the clay cycle collect 19, 119 and
228 kg respectively. Their energy totals correspond to different amounts of work.
In the digging-mode extension the same actuator loop drives the dig for all three. The table compares
the subsequent controllers at equal collected mass within each row.

| Soil | Mass (kg) | Fill (%) | Drive work PD / LQR / ADRC (kJ) | Peak boom error PD / LQR / ADRC (°) |
|---|---:|---:|---:|---:|
| Sand | 1,625 | 80.0 | 441.9 / 438.2 / 445.7 | 2.27 / 1.47 / 2.55 |
| Clay | 1,381 | 60.4 | 507.7 / 504.3 / 511.3 | 2.25 / 1.45 / 2.50 |
| Gravel | 1,615 | 66.9 | 503.5 / 499.8 / 507.3 | 2.27 / 1.47 / 2.55 |

LQR had the lowest cycle drive work and peak boom error in these three matched
simulations. The differences do not establish fuel savings on an excavator.

### Supporting soil study • Cohesion and friction angle (repository Lab 28)

[Study and reproduction commands](docs/soil_sensitivity.md) · [Grid CSV](rl/28_soil_sensitivity.csv)
· [Refinement CSV](rl/28_corner.csv) · [Vector figure](rl/28_soil_sensitivity.pdf)

At 25 ms the 20 synthetic soil combinations produced peak contact forces of
17.03–91.01 kN. Halving the update period from 50 to 25 ms changed drive work by
at most 0.28% but contact peaks by up to 18.49%. Use the finer runs for sensitivity
checks before interpreting structural loads.

![Closed-loop soil sensitivity at two update periods](rl/28_soil_sensitivity.png)

## Usage

Run everything from the repo root with `.venv` active. Trained models are not in the repo (`*.zip` is gitignored); the report and figure commands read result files that are.

### Full front attachment

Reports and figures from the committed result files:

```bash
python rl/20_p1_summary.py --pd 15e_flex8dof_pd_relief3236.csv --eval 19b_flex8dof_eval100_relief3236.csv --suffix _relief3236
python rl/21_flex8dof_cycle.py
python tools/b1_table.py
python tools/b1_table.py --suffix _cap
python tools/soil_figure.py
```

Train and evaluate (long runs, own terminal):

```bash
python rl/15_flex8dof_pd.py scenarios.seed=123 scenarios.n=100 'variants=[baseline]'
python rl/16_flex8dof_sac.py train.steps=100000 seed=0                                   # plain SAC
python rl/16_flex8dof_sac.py train.steps=100000 seed=0 env.residual=true env.w_energy=0.05
python rl/17_flex8dof_bc.py mode=data && python rl/17_flex8dof_bc.py mode=train && python rl/17_flex8dof_bc.py mode=eval
python rl/19_flex8dof_eval100.py 'models=[runs/<run id>]'                                # about 12 min per model
python rl/20b_seed_stats.py
```

Force atlas in MATLAB (about 2–3 min):

```bash
matlab -batch "cd('matlab/flex8dof'); run_12_force_atlas"
```

## Equations and scope

Using the signed external force **on the bucket**, the link balance is
`M(q)q̈ + h + G = s + J_tipᵀ F_ext`. The actuator balance is
`Jₐ θ̈ + Bθ̇ + s = τ_limited − τ_losses`. Before optional clipping,
`s = K(q)(θ − q) + D(θ̇ − q̇)`. Cylinder stiffness is
`β a²(A₁²/V₁ + A₂²/V₂)`, with effective bulk modulus 1.5 GPa and signed
moment arm a in m/rad. The [engineering review](docs/engineering_review.md)
defines the parameters, units, controller and soil equations, reaction forces
and energy accounting. Absolute boom work, positive cycle work and estimated
pump input have different definitions.

The [3D-4 check](docs/moving_arm.md) compares the same unloaded, zero-swing
trajectory in Python and Simscape. The initialized, unshifted arm fails the
provisional screen (14.26 mm travel RMSE and 13.91% normalized force RMSE).
A one-second stationary lead-in and two 5 ms input filter stages reduce
the arm errors to 1.431 mm and 5.91% at a 0.5 ms maximum solver step,
without preview. All three axes pass this unloaded screen. The [sampling
check](rl/3d4_sampling.pdf) shows why the same conclusion cannot be applied
to peaks. The loaded comparison uses imposed motion and shared forces. Physical validation remains open.

## Archive: boom-only study (Labs 03–13)

**Does a learned controller beat a tuned PID on the boom? Not on both error and energy.**

![Mean boom-tip error against mechanical work per move for two PID settings and six learning methods](docs/figures/boom_benchmark.png)

![The simulated boom following four target angles under the balanced PID](docs/figures/boom_pid.gif)

*Both figures are simulation results. Redraw them with `python tools/readme_boom_assets.py`.*

The first stage modelled the boom joint alone (placeholder plant in Labs 03–09, real plant from the Lab 08a Simscape export in Labs 10–13).

<details>
<summary>Results, labs and Table 1 of the boom-only study</summary>

**Latest result (Labs 12–13, real plant, SAC and other learning methods vs PID):** on the plant built from the Lab 08a Simscape export, residual and plain SAC (w = 0.1, 3 seeds each, randomized mass, torque limit and inertia) were evaluated against the three Lab 11 PID points with the adaptive mass-estimate filter, on the Lab 11 protocol (100 unseen scenarios × 72 rows). Every PID point misses 0 % of moves with no degraded row; `economical` uses 159.1 kJ (20.0 % above the energy floor). Residual SAC misses 3.31 % (68 degraded rows, 4 broken) at 186.1 kJ (40.4 %); plain SAC misses 16.2 % (all 72 rows broken) at 186.2 kJ. Residual SAC trained with sensor noise (12n) uses less energy (173.7 kJ) but misses 24.6 %, also on the noise-free baseline row. No SAC model beats any PID point on both energy and accuracy, so on this plant the robustness advantage SAC showed on the placeholder plant does not hold: a PID with a payload estimator gives it at lower energy. The conclusion holds across energy weights w = 0 … 1 (Lab 12d), with the residual on the `economical` point, in pump energy and at 10/20/30 cm (Lab 12e; paired Wilcoxon p < 1e-100), under ± 20 % errors in moment arm, gravity torque, J and friction, where no SAC model is better on both metrics in any of 33 plants (Lab 12g), and with 3× the training steps (Lab 12h). Other learning methods in the setup of the best SAC do not beat the `economical` PID either: TD3 and PPO online, behaviour cloning, CQL and IQL offline (Lab 13); behaviour cloning comes closest, at 0 % misses and 162.6 kJ. Geometry and friction are ESTIMATED. Source: [rl/12_eval.md](rl/12_eval.md), [rl/13_benchmark.md](rl/13_benchmark.md); PID points and energy floor: [rl/11_real_plant_tuning.md](rl/11_real_plant_tuning.md).

**Stage 1 result:** a tuned PID with gravity feed-forward uses the least energy on the nominal model (68.6 kJ, 1.0 % of moves over 20 cm), but misses 20 cm on 100 % of moves with Payload ×1.2. Domain-randomized SAC stays at 3.0–8.0 % under Payload ×1.2, at 100.8–173.6 kJ on the nominal model. SAC w=0.3 (100.8 kJ) is close to the energy of PID + I (97.7 kJ, 37 % misses under Payload ×1.2). Source: [paper/table1.md](paper/table1.md) and [rl/08b_eval_n10.csv](rl/08b_eval_n10.csv).

#### Labs

Labs 03–09f are Stage 1 on the placeholder plant (`boom_env.py`, `boom_env_robust.py`); Labs 10–13 move to the real plant (`boom_env_real.py`, `boom_env_real_robust.py`). Unless noted: 3 seeds (0, 1, 2), 100 unseen scenarios (`new100`), "misses" = share of moves with tip error over 20 cm, energy = mean mechanical work per move. Tip error = 6.245 m × angle error (1° ≈ 10.9 cm).

<details>
<summary>Results per lab (Labs 03–13)</summary>

| Lab | What | Key result |
|---|---|---|
| 03 | Energy-weight sweep, w ∈ {0, 0.05, 0.5, 2.0}, 20 scenarios | Accuracy vs energy trade-off ([rl/03_energy_sweep.png](rl/03_energy_sweep.png); plot only, no CSV). |
| 04 | Knee sweep, 10 weights from 0 to 2.0 | w=0.1 chosen as operating point: mean error 0.58° at 131.6 kJ vs 0.67° at 155.4 kJ for w=0 (−15 % energy). Mean error passes 2° between w=0.5 (1.69°) and w=0.75 (3.06°). |
| 05 | Generalization to `new100` | w=0.1: 0 % misses at 127.3 kJ; w=0: 1.3 % at 147.6 kJ. |
| 05b | Out-of-range targets (`out100`) | Policies fail outside the training range. w=0.1 worst error 4.78° (52 cm), 34 % misses. The 20 cm claim holds only inside the trained envelope. |
| 06 / 06b | Robustness of the 05 models | w=0.1 fails under Mass ×0.42 (91 % misses), Payload ×1.2 (48 %), angle-dependent torque limit Torque(θ) (17 %). It holds under sensor noise up to 1° (0.3 %) and Inertia ×0.38 (0 %). w=0 is more robust to mass (19 %), payload (2.3 %) and Torque(θ) (2.3 %), but not to Inertia ×0.38 (20 %, an integrator artifact, see 08c). |
| 07 | PID baselines with gravity feed-forward | PID matches SAC w=0.1 accuracy (mean 0.68° vs 0.63°, 1 % vs 0 % misses) at 68.5 vs 127.3 kJ. PID fails under Mass ×0.42 (100 %), Payload ×1.2 (100 %), Torque(θ) (44 %). PID + I: 98.3 kJ, fails under Mass ×0.42 (99 %) and Payload ×1.2 (37 %). |
| 08a | Simscape boom model (MATLAB) | Multibody + Fluids boom with front attachment masses, hydraulic cylinder, valve and relief. Validated vs analytic < 0.1 %, stall torque 0.24 %, boom-up 5.62 s, damping ζ sweep. Geometry estimated from a drawing; parameters exported to JSON. Used as the real plant in Labs 10–12 (PID in 10–11, SAC in 12). |
| 08b | Robust retrain: 18 models, plain + residual SAC (on top of the 07 PID), power reward, randomized mass / Torque(θ) / payload, full end-stop range | Plain SAC w=0.1 vs 06: payload misses 48 % → 6.3 %, Torque(θ) 17 % → 3.0 %, `out100` 34 % → 10.0 % (Residual SAC w=0.1: 7.3 %, 5.0 %, 0.0 %). Nominal energy 100.8–127.9 kJ for w=0.1/0.3 (150.8–173.6 kJ for w=0) vs 68.6 kJ for PID. SAC w=0.3 is close to PID + I energy (100.8 vs 97.7 kJ) with fewer payload misses (3.0 % vs 37 %). Mass ×0.42 remains the hardest case (Table 1). |
| 08c | Integrator check | The Inertia ×0.38 chattering is an explicit-Euler artifact: h·b/J = 0.05 × 6e5 / (0.38 × 8e4) ≈ 0.99 at one step per 0.05 s. 10 substeps fix it (Plain SAC w=0.1 misses 20.7 % → 4.0 %). All 08b–09 results use 10 substeps. |
| 08d | Eval at the 08a inertia with front attachment (J ≈ 262k kg m²) and 08a torque limit τ_up(θ) | Plain SAC w=0.1: 8.0 % misses at 209.5 kJ; Residual SAC w=0.1: 15.0 % at 190.6 kJ; PID: 100 %; PID + I: 72 %. Eval only, no retraining. |
| 09 | Paper figures | Fig 1 energy vs robustness, Fig 2 robustness per variant, Fig 3 payload trajectory, Table 1, in [paper/](paper/). 3 seeds, 10 integration substeps. |
| 09b | Hydraulic energy model and energy balance for the 07 PID | Baseline: E_pump 80.3 kJ vs E_mech 68.5 kJ; balance residual 0.3 % of E_pump. dp_valve = 20 bar and η_pump = 0.85 are assumed, not DX300 data ([rl/09b_energy_balance.csv](rl/09b_energy_balance.csv)). |
| 09b2 | Python energy model vs Simscape hydraulics | Boom-up agrees within 1.4 % only by cancellation; like for like Python is 13.8 % low (boom-up) and 54.9 % low (boom-down). No (dp_valve, η_pump) pair fits both moves ([rl/09b2_energy_check.md](rl/09b2_energy_check.md)). |
| 09c | Online payload estimator + payload-aware PID | Payload ×1.2 misses 100 % → 1 %, Mass ×0.42 100 % → 1 %, baseline unchanged (1 %, 68.5 kJ) ([rl/09c_comparison.md](rl/09c_comparison.md), derivation in [docs/09c_payload_estimator.md](docs/09c_payload_estimator.md)). |
| 09c2 | Stress test of the payload-aware PID | Breaks under the angle-dependent torque limit τ_d (44 % / 47 % baseline / payload) because the feed-forward uses the nominal limit; 1° sensor noise breaks it under payload (6 %); wrong J holds ([rl/09c2_stress.md](rl/09c2_stress.md)). |
| 09c3 | Feed-forward for the angle-dependent torque limit | Gain-scheduled variant (`sched`): τ_d alone 44 % → 2 % / 4 %, combined cases 43–51 % → 1–10 %; 15 ok, 14 degraded, 9 break over 38 rows ([rl/09c3_ff_torque_limit.md](rl/09c3_ff_torque_limit.md)). |
| 09d / 09e | Residual SAC on top of `sched` vs `sched` vs 08b SAC | Goal not met: `sched` + residual misses 20.7–34.7 % on combined rows vs 1–10 % for `sched` alone, at 1.02–1.09× its energy ([rl/09e_comparison.md](rl/09e_comparison.md)). |
| 09f | Kp retune of `sched` (no RL) | Kp 0.5 → 0.55 meets the goal: combined rows 1–3 % misses, E_mech 67.3–89.1 kJ (≤ 1.046× Kp=0.5), no single row worse. Tuned on the 20 original scenarios, checked on 100 unseen ([rl/09f_kp_retune.md](rl/09f_kp_retune.md)). |
| 10 | `sched` on the real plant (Lab 08a Simscape export), Simscape check, retune | Python vs Simscape holding torque within ~2 %. Retuned Kp 0.25, Kd 0.5 (Lab 07 criterion): 0–1 % misses on 36 matched rows vs 0–3 % on the placeholder, E_mech ≈ 2× (front attachment). Old gains overshoot (≈ 1/300 of the placeholder damping). Breaks on `dump` under combined noise ([rl/10_real_plant.md](rl/10_real_plant.md), [docs/10_real_plant.md](docs/10_real_plant.md)). |
| 10c | Dynamic check of the real plant against the Lab 09b2 Simscape runs (full-command moves, no training) | Boom-up matches (arrival −1.2 %, RMS angle difference 0.74°); Simscape adds a ≈ 2 Hz speed oscillation the rigid plant does not model. Boom-down: Python is 9.5 % slower (max angle difference 11.8°) because it caps the rod speed at pump flow (0.496 m/s) while Simscape cavitates the rod side and reaches 0.69 m/s. Lowering moves of Labs 10–12 are conservative ([rl/10c_dynamic_check.md](rl/10c_dynamic_check.md)). |
| 11 | Energy floor, time-limited PID tuning and the `dump` failure on the real plant (no RL) | Pareto front of E_mech vs move time; three approved points: `fast` (Kp 5, Kd 2), `balanced` (Kp 1.5, Kd 1), `economical` (Kp 0.8, Kd 0.8). Nominal gap to the energy floor: +10.4 % at 1.2 s, +5.1 % at 1.5 s, +0.3 % at 2.0 s. Adaptive mass-estimate filter (`adapt_Tf1_c1_n2`): no row over 5 % misses on any point (72 rows); clamp and acceleration gate rejected (they break other rows). `fast` still oscillates on one low-inertia noisy row (+173 % above floor) ([rl/11_real_plant_tuning.md](rl/11_real_plant_tuning.md)). |
| 12 | SAC on the real plant against the Lab 11 PID points (100 unseen scenarios × 72 rows) | Robust env `boom_env_real_robust.py` (real plant + 08b randomization; residual on `balanced` + adaptive filter; residual 0 reproduces `balanced` exactly). PID points: 0 % misses, 159.1–180.3 kJ. Residual SAC: 3.31 % misses, 4 broken / 68 degraded rows, 186.1 kJ. Plain SAC: 16.2 %, 72 broken rows, 186.2 kJ. Noise-trained residual (12n): 24.6 %, 72 broken rows, 173.7 kJ. SAC is dominated on both energy and accuracy ([rl/12_eval.md](rl/12_eval.md)). |
| 12d | Energy-weight sweep of residual SAC, w = 0 … 1 (3 seeds each) | No weight beats the `economical` PID (0 % misses, 159.1 kJ). Best accuracy at w = 0.03: 1.01 % misses at 191.5 kJ. w = 1 is the only SAC below the PID in energy (146.7 kJ), and only because it does not finish moves (64.8 % misses) ([rl/12d_wsweep.md](rl/12d_wsweep.md)). |
| 12e | Residual SAC on the `economical` PID + paired statistics, misses at 10/20/30 cm, pump energy | Residual on `economical`: 5.3–6.0 % misses at 181–184 kJ. Every SAC is worse than the `economical` PID on tip error and on E_mech (paired Wilcoxon over 7200 moves, p < 1e-100); the ranking holds at 10, 20 and 30 cm and in pump energy (E_pump 126.5 kJ PID vs 144–151 kJ SAC) ([rl/12e_stats.md](rl/12e_stats.md)). |
| 12f | Boom cylinder loads per controller (thesis study, not in the paper) | Against the `economical` PID, SAC has ≈ 40 % higher mean peak cylinder force (902–920 vs 648 kN), ≈ 3× the peak dF/dt, ≈ 5× the load travel and 15–23× more time at relief. The p95 peak force (≈ 1016 kN) is the same for all: the 330 bar relief caps it ([rl/12f_loads.md](rl/12f_loads.md)). |
| 12g | Sensitivity of the ranking to the estimated plant: moment arm, gravity torque, J and friction at × 0.8–1.2, one at a time and all 16 joint corners (33 plants, controllers keep the nominal model) | No SAC model beats the `economical` PID on both misses and energy in any of the 33 plants; the PID misses 0 % in all of them. The PID is better on both in 31; in the 2 heaviest corners (r, g, J × 1.2) `res_eco_w0.1` uses 1.8 % less energy at 4.4 % misses. The 18 Lab 12 conditions (J × 0.38/1.5, friction × 0.5/2) show the same: PID better on both in 14, and in the 4 noise-free ones `res_eco_w0.1` is up to 1.1 % cheaper at 4.7–4.8 % misses ([rl/12g_sensitivity.md](rl/12g_sensitivity.md)). |
| 12h | Longer training: residual SAC, w = 0.03, 3 seeds, 300k steps (3× Lab 12), evaluated every 50k | No gain from longer training: 100k → 300k gives misses 1.31 → 1.50 %, mean error 5.8 → 6.6 cm, E_mech 191.4 → 191.5 kJ; checkpoints at 150–250k are worse and vary more between seeds. No checkpoint beats the PID (0 %, 159.1 kJ) ([rl/12h_long.md](rl/12h_long.md), [figure](rl/12h_long.png)). |
| 13 | Benchmark of other learning methods in the setup of the best Lab 12 SAC (residual on `balanced`, w = 0.03, 3 seeds, Lab 12e protocol). Online: TD3 and PPO (SB3, 100k steps; PPO also at 1M, not equal budget). Offline: BC, CQL and IQL (d3rlpy, 100k gradient steps) on 1M transitions from the `balanced` and `economical` PID with noise 0.1 on the command | No method beats the `economical` PID (0 % misses, 159.1 kJ). Offline: BC 0.00 % misses at 162.6 kJ (closest), IQL 0.02 % at 164.1 kJ, CQL 10.9 % at 190.8 kJ. Online: SAC 1.01 % at 191.5 kJ, TD3 25.9 % at 184.3 kJ, PPO 24.3 % at 318.6 kJ (7.4 % at 216.2 kJ with 1M steps). BC error falls with the dataset size (mean 3.5 → 2.8 → 2.2 cm at 100k → 300k → 1M transitions); IQL shows no trend (2.4, 2.1, 2.4 cm). The online learners move the valve command 4–32× more than the PID, and 55–70 % of their energy above the floor is oscillation ([rl/13_benchmark.md](rl/13_benchmark.md); plan: [docs/13_benchmark.md](docs/13_benchmark.md)). |

</details>

#### Table 1

Controllers from 08b and the 07 PIDs, 10 substeps ([rl/08b_eval_n10.csv](rl/08b_eval_n10.csv)). The first five columns use the nominal model on `new100`.

| Controller | Mean [cm] | Worst [cm] | Energy [kJ] | > 20 cm [%] | out100 > 20 cm [%] | Worst variant > 20 cm [%] |
|---|---:|---:|---:|---:|---:|---|
| SAC w=0.0 | 7.0 | 39.8 | 173.6 | 7.7 | 9.7 | 18.7 (Mass ×0.42) |
| SAC w=0.1 | 5.5 | 40.0 | 127.9 | 3.7 | 10.0 | 16.3 (Mass ×0.42) |
| SAC w=0.3 | 6.1 | 55.2 | 100.8 | 1.3 | 7.3 | 66.7 (Mass ×0.42) |
| Residual SAC w=0.0 | 4.9 | 29.1 | 150.8 | 4.3 | 18.0 | 5.3 (Torque(θ)) |
| Residual SAC w=0.1 | 5.2 | 23.0 | 124.7 | 2.3 | 0.0 | 26.0 (Mass ×0.42) |
| Residual SAC w=0.3 | 6.4 | 26.1 | 103.1 | 1.7 | 9.7 | 63.3 (Mass ×0.42) |
| PID | 7.1 | 21.4 | 68.6 | 1.0 | 18.0 | 100.0 (Mass ×0.42) |
| PID + I | 8.5 | 21.6 | 97.7 | 1.0 | 14.0 | 99.0 (Mass ×0.42) |

Seeds: mean of means, worst of maxima, mean of shares.

![Fig 1: energy vs robustness](paper/figs/fig1_energy_vs_robustness.png)

*Fig 1: mean energy on the nominal model vs the worst-variant share of moves over 20 cm.*

![Fig 2: robustness per variant](paper/figs/fig2_robustness_bars.png)

*Fig 2: share of moves over 20 cm per variant on `new100`.*

</details>

<details>
<summary>Usage of the boom-only study</summary>

Trained models (`rl/models/`) and TensorBoard logs (`rl/tb/`) are not in the repo. Evaluation scripts need the models from the training scripts; the report and figure commands below read result files that are in the repo.

#### Real plant (Labs 10–13)

Reports and figures from the committed result files:

```bash
python rl/11_report.py
python rl/12_eval.py --report      # report only, from rl/12_eval.csv
python rl/13_figures.py            # paper/figs/lab13/fig1..fig5, including the figure at the top
```

Train (long runs):

```bash
python rl/12_robust_train.py --config residual --w 0.1 --seed 0
python rl/13_online_train.py --algo td3 --seed 0
python rl/13_online_train.py --algo ppo --seed 0
python rl/13_dataset.py                                                        # about 2 min on 16 cores
.venv-d3rlpy/bin/python rl/13_offline_train.py --algo cql --size 1M --seed 0
```

Evaluate (needs the trained models):

```bash
python rl/12_eval.py     # checks, evaluation, report
python rl/13_eval.py     # checks, evaluation (about 1 h on 16 cores), report
```

#### Stage 1, placeholder plant (Labs 03–09)

Train (long runs; each 08b model takes about 12 min on the author's machine, see [rl/08b_train_log.csv](rl/08b_train_log.csv)):

```bash
python rl/04_knee_sweep.py        # 10 weights x 3 seeds, 20k steps
python rl/05_generalization.py    # w = 0, 0.1, 0.3, 0.5 x 3 seeds; saves the models used by 05b, 06, 06b
python rl/08b_robust_train.py     # 18 models: plain and residual SAC x w = 0, 0.1, 0.3 x 3 seeds, 100k steps
```

Evaluate:

```bash
python rl/05b_extrapolation.py
python rl/06_sensitivity.py
python rl/06b_noise.py
python rl/07_pid_baseline.py
python rl/08b_eval.py --substeps 10     # writes rl/08b_eval_n10.csv
python rl/08c_substep_check.py
python rl/08d_eval_simscape_J.py
```

Regenerate the paper figures and Table 1 (reads `rl/08b_eval_n10.csv`; Fig 3 needs the 08b models):

```bash
python rl/09_paper_figures.py
```

#### Simscape model (MATLAB)

```bash
matlab -batch "cd('matlab/lab08a'); stage4_run"
```

</details>

<details>
<summary>Method and limitations of the boom-only study</summary>

- **Environment:** [rl/boom_env.py](rl/boom_env.py), a 1-DOF boom (gravity, viscous damping, end stops at −47.2° and 60.4°). One episode is 200 steps of 0.05 s. The action is a normalised torque command in [−1, 1].
- **Robust env (08b):** [rl/boom_env_robust.py](rl/boom_env_robust.py) covers the full end-stop range and randomizes mass, the Torque(θ) limit and a payload step per episode. The observation adds the error integral; the reward uses mechanical power instead of u². Residual SAC adds its action to the 07 PID command.
- **Reward (01–05):** `-(err² + 0.01·ω² + w·u²)`.
- **Energy:** mechanical work at the boom joint, `Σ |τ·ω|·dt`. Pump, valve and cylinder losses are not modelled.
- **Evaluation:** deterministic policy; `new100` (RNG seed 123) and `out100` (RNG seed 321), plus the 06/06b model variants.

- **Single boom joint.** Arm, bucket and swing are not modelled. Torque is applied directly at the joint; the RL env has no hydraulic model.
- **Simulated plant, estimated geometry.** The placeholder plant [rl/boom_env.py](rl/boom_env.py) (Labs 02–09) uses the boom mass only in its gravity term; in the 08a model the front attachment is 71–88 % of the gravity torque and ≈ 88 % of J ([docs/param_audit.md](docs/param_audit.md)). The real plant [rl/boom_env_real.py](rl/boom_env_real.py) (Labs 10–13) uses the 08a parameters, but its geometry and friction are estimated from a drawing (Lab 12g shows the PID-vs-SAC ranking holds under ± 20 % errors in moment arm, gravity torque, J and friction, one at a time and jointly), and it caps the lowering speed at pump flow, so full-command lowering is slower than in Simscape (Lab 10c).
- **Energy.** SAC uses more energy than the nominal PID on both plants (placeholder: 100.8–173.6 vs 68.6 kJ; real plant: 173.7–186.2 vs 159.1 kJ). On the placeholder plant its advantage was robustness; on the real plant a PID with a payload estimator matches that robustness (Lab 12). TD3, PPO, behaviour cloning, CQL and IQL also use more energy than the `economical` PID (161.7–318.6 vs 159.1 kJ, Lab 13).
- **Hydraulic energy.** Controllers are ranked in mechanical work at the joint, which the Python model reproduces exactly against Simscape, and in a model-based pump-energy proxy (Lab 12e). Like for like, that proxy is 13.8 % below Simscape hydraulic energy on boom-up and 54.9 % below on boom-down, and no single (dp_valve, η_pump) pair fits both moves (Lab 09b2); its 1.4 % agreement on boom-up is a cancellation. Replaying each controller in Simscape is future work.
- **Training budget.** The Lab 12 models use 100k steps. One configuration (residual, w = 0.03) trained to 300k steps did not improve (Lab 12h); other configurations, network sizes and SAC hyperparameters (SB3 defaults) were not varied. The Lab 13 learners run on library defaults at one budget (100k env steps, or 100k gradient steps offline) and were not tuned; CQL was trained at one dataset size (1M transitions). Their ranking can change with tuning.
- **Learning benchmark (Lab 13).** The training reward at w = 0.03 ranks the `balanced` PID above the `economical` PID (return per episode −9.78 against −10.30 without noise), so no learner is pushed toward the `economical` point it is compared with; the reward was kept to match Lab 12. The offline dataset holds only the two PID points with noise, so BC and IQL stay between them in energy. Training times in [rl/13_benchmark.md](rl/13_benchmark.md) are wall-clock with other runs on the same machine, not compute cost.
- **Trained range only.** Results hold inside the trained range. Outside it (05b), errors reach 52 cm.
- **Tolerance.** The 20 cm tip tolerance is a design assumption, not a published standard ([docs/acceptable_error.md](docs/acceptable_error.md)); the ranking is the same at 10 and 30 cm (Lab 12e).

</details>

<details>
<summary>Status notes from 16 and 17 December 2026 (older versions)</summary>

[17 December scientific corrections](docs/j1_corrections.md) · The current 18 s clay command exceeds pooled inlet flow. Treat older benchmark tables as historical. Full L27 is on hold.

[17 December evidence review](docs/j1_evidence.md) · See the machine configuration audit, L23 envelope failures, pump limits, archived Simscape scores and measured loader sampling test.

[17 December recovery report](docs/j1_recovery.md) · See the three L27 pilot comparisons, updated workbook and fixed-load Simscape timing study.

[17 December morning report](docs/j1_morning.md) · See the [paired controller plot](rl/j1_common.pdf), [Simscape duty comparison](rl/j1_duty.pdf) and [loaded cycle preview](rl/j1_energy_frame.png).

The model couples swing, boom, arm and bucket motion to four compliant actuators.
The results below come from simulation. Brochure comparisons constrain geometry,
and field validation of pressures, loads and energy remains open.

[J1 Plan v3 and evidence for every lab](docs/j1_plan_v3_audit.md) · [Engineering review](docs/engineering_review.md) · [3D-4 MATLAB commands and results](docs/moving_arm.md) · [Soil sensitivity](docs/soil_sensitivity.md)

**J1 status, 16 December 2026.** L24 meets its simulated timing target.
[L25 mechanical balance](docs/j1_execution.md) met the 1% numerical screen.
The sand arm force check failed with payload weight alone (13.39%) and passed
with a prescribed inertial wrench (5.32%). See the [loaded comparison](rl/j1_inertia.pdf)
and [simulated clay cycle](rl/j1_cycle.png). The repository's “Lab 27” digging mode
extends L26, and its “Lab 28” soil sweep supports the soil analysis.
[Nine matched L26 runs](rl/j1_l26.csv) compare post-dig control. The separate
[Simscape Fluids demo](rl/j1_pump.pdf) demanded 544 kW at peak, well above
the engine reference. Exclude it from machine consumption estimates.
The original J1 L27 full-cycle SAC and L28 common benchmark remain open.

</details>

## Citation

The J1 venue decision is pending. Until publication, cite the repository via [CITATION.cff](CITATION.cff) (GitHub's "Cite this repository" button).

## Author

Ahmed Ayyad, Automotive Mechatronics M.Sc. (thesis track), Istanbul Okan University.

## License

[MIT](LICENSE)

