# DX300 morning handover · 17 December 2026

**Keep [PR 41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) in draft.**
Branch `feat/b1-lqr-adrc` targets master. Baseline d4c6b9c, last numerical
checkpoint 67004a0. The model now distinguishes link and actuator torque.
There is evidence for a constant-load estimator improvement and an
independent loaded inverse-dynamics check. Changing loads, machine power
and the full-cycle learning benchmark remain open. No experimental data
were collected. No baseline controller or saved SLX was replaced.

Use the [execution log](j1_followup.md) for commands, equations, settings,
failure investigations and commit IDs. The [original 39 entries](j1_plan_v3_audit.md)
retain the workbook order. The [earlier record](j1_execution.md) gives the
recovery history, FIX-2, CHK-1, L25 and MATLAB setup. This report supersedes
earlier status summaries where they overlap.

## Estimation and robustness

The link input is the capped compliant torque. The plant already applies
friction and throttle loss to the actuator. The original scalar observer
subtracts that loss again and omits cross-axis inertia. On LQR move 70,
using the correct signal alone leaves the peak at 2286 kg. The full
link impulse estimate and its Cartesian reconstruction agree on 39.69 kg
at 5 ms and 17.92 kg at 2.5 ms. All four velocities matter.

| Peak payload error, kg | Historical | Coupled | Weighted | Weighted |
|---|---:|---:|---:|---:|
| Observation spacing | 5 ms | 5 ms | 5 ms | 2.5 ms |
| LQR 70 | 2286.00 | 39.69 | 27.47 | 12.81 |
| PD 60 | 226.52 | 507.64 | 19.37 | 6.52 |
| ADRC 60 | 216.12 | 461.34 | 17.99 | 6.13 |

[Original and coupled](../rl/j1_link.csv) · [weighted](../rl/j1_weighted.csv)
· [fixed-motion isolation](../rl/j1_ablation.csv). ADRC weighting also
corrects the observer input during saturation. Retain the historical
implementation. The [42 stress pairs](../rl/j1_paired.pdf) show lower
whole-move mass RMSE in 41, but higher second-half RMSE in 15, greater
overshoot in 16 and increased absolute work in 18. Noise and uncertain
COM introduce substantial bias. Tare error is indistinguishable from load.

R1 now includes [three archived L16 policies](../rl/j1_residual.csv).
Nine of 54 cases did not settle within the descriptive band, all seed 2
move 70. Residual action opposed the final PD correction. The full
evaluation cohort, sensor calibration and consistent observer convention
are outstanding. These two moves do not support a general ranking.

## Position in J1 v3

| Item | Evidence and limit |
|---|---|
| FIX-2, L22, CHK-1 | Preserve 275 and 269.7 bar sensitivity runs. The fast case exceeded both command settings. Do not identify cracking pressure from peak pressure. Equilibrium cross-check exists. Resolve primary weight-factor references and the alternative force check before publishing. |
| L23, TIP-1 | The longer working bucket misses all three 2% reach/depth checks. Verify tooth and linkage dimensions. Establish support edges, centres and lift-chart configuration before tipping claims. |
| L24, L25 | Simulated timing 18.02 s. Mechanical balance passed 1%. Shared clay forcing gave maximum Python/MATLAB differences of 0.000334° and 0.000482 bar. Soil, changing mass and pump performance still need independent evidence. |
| L26, CT-1 | [12 matched cases](../rl/j1_common.pdf). CT adds preview and uses known payload. Clay positive drive work was 507.45/504.04/511.05/497.33 kJ for PD/LQR/ADRC/CT. In sand CT also increased peak B3 load vs PD. |
| L27 | Zero-action checks matched PD on three soils, 360 steps each. No training. Review the reward and convergence definition before the user launches three seeds. |
| L28 | Deterministic mechanical subset only. Freeze common work, feedback access, pressure and energy boundaries. Require L27 results and a defensible pump comparison. |

## Mechanical and hydraulic integration

The direct Simscape test adds 1625.316 kg at the bucket COM with scaled
inertia. [Force NRMSE](../rl/j1_attached.pdf) was 2.49/2.37/1.87% for boom,
arm and bucket across 555 matched samples. This meets the 10% screen for
the prescribed 3.80–9.34 s lift and swing. The mechanism solves reactions
independently. Motion remains imposed. Earlier unloaded travel RMSE was
1.589/1.431/1.525 mm. Neither check validates ground contact, filling,
dumping, structural stress or pressure-driven tracking.

The separate 31 s Fluids model uses a speed source. The displacement
change at 1500 rpm reduced peak shaft demand from 544.07 to 227.11 kW.
At 1900 rpm it reached 288.28 kW against 147.10 kW rated. An ideal static
bound reduced peak demand to 145.07 kW but cut bucket travel by about 41%.
See [power](../rl/j1_hydraulic.pdf) and [task change](../rl/j1_duty.pdf).
Obtain paired pump pressure, flow, shaft speed, torque, EPPR command,
efficiency and auxiliary demand before fitting shared regulation.
Do not infer efficiency from unequal work or use this plant for fuel claims.

[Loaded replay](../rl/j1_energy_frame.png) now synchronizes link power
and work. Local outputs are runs/j1_energy.gif and runs/j1_playback_light.png.
Keep the simulated telemetry label. The 63.79 kJ simultaneous positive
and negative work is a theoretical overlap. No validated regeneration,
battery SOC, hybrid dispatch, diagnostic accuracy or real-machine telemetry
has been added. These remain outside the present J1 evidence.

## Repository and reproduction

- Rechecked all 147 original recovery blobs, including 143 additions and four edits.
  Three historical run rows remain local. Preserve the recovered scripts,
  conflicting-name copies, simulator logs and raw exports. Local files
  and training archives are needed for some reruns.
- [Size audit](j1_size.md) separates the tracked diff from local outputs.
  At 67004a0 Git showed +571075/−93 against the merge base. STEP geometry
  and numerical traces dominate. The original +607704 snapshot cannot be
  reconstructed exactly. No cleanup, history rewrite or blanket ignore.
- Twelve new run records through 67004a0 have clean source commits.
  Use `git diff --name-status d4c6b9c..HEAD` for the full manifest.
  The execution log maps scripts to result tables. New high-rate traces
  stay local under runs/. Labs 01–14 remain unchanged.
- From the root run `source .venv/bin/activate` and `python -m pytest -q`.
  161 passed, 4 warnings in 44.31 s. Ruff passed on changed Python files.
  Python 3.12.3, MATLAB R2026b Update 3. The Gymnasium observation-space
  warnings concern unbounded observations. Software tests do not establish
  physical validity.

## Next session in priority order

1. Freeze the L27 reward, convergence test and observation access with the
   research lead. Retain all policy seeds and failures. Follow the project
   rule that long training and full evaluations are user-launched.
2. Reconcile the actual attachment and obtain pump test records. Keep the
   1.60 and 1.802 m variants separate. Validate flow sharing under matched
   motion before reporting pump energy.
3. Extend the independent matched-load check to pickup and release after
   specifying mass transfer, momentum and contact data. Keep historical
   wrench-driven and fixed-mass checks as separate controls.
4. Complete L28 only after prerequisites. Resolve RT-1 cohort selection,
   soil citations and the journal decision with the research lead.
