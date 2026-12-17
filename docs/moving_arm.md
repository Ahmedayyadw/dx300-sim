# 3D-4 • Moving-arm Simscape comparison

**Update.** The [execution record](j1_execution.md) extends this review
with FIX-2, L25, matched L26 and the loaded sand replays. The Fluids demo
exceeds the machine power reference. The evidence below records the earlier checks.

**Decision** — The [unshifted timing tests](#unshifted-timing-tests) isolate
startup and filter lag on the unloaded mechanism. The original seeded replay
fails. A stationary lead-in and shorter converter filters allow a comparison
without preview. The [J1 3D-4 acceptance check](j1_plan_v3_audit.md) remains
open until the loaded L25 cycle, force agreement and energy are demonstrated.
The following original and preview cases remain available for diagnosis.

## Reproduce from the repository root

Use a clean feature checkout. These commands regenerate the two review exports.
They leave the original CSV and the SLX files intact. Each batch runs in a fresh
MATLAB session. The project startup can open the MathWorks project UI.

* Local run used Linux MATLAB R2026b Update 3 (26.2.0.3476561), Simulink,
  Simscape and Simscape Multibody. Simscape Fluids was installed and its license
  test passed. The motion model prescribes extensions and does not test a Fluids circuit.
* Use the full [adapted MathWorks project](../matlab/excavator3d/dx300_excavator/)
  including CAD, Models/Complete/Excavator_Motion.slx, resources, Scripts_Data,
  its MAT data and pin workbook (DX300 v3). The [base revision](../matlab/excavator3d/BASE_VERSION.md)
  is 26.1.51.9. Do not replace it with an unmodified upstream project.
* Input is [the committed 14.90 s command and pressure file](../rl/3d4_cycle_py_nopayload_noswing_dx300geom.csv).
  No NPZ, training or manual edits are required. To reconstruct from source, run
  `python tools/py_cycle_nopayload.py --noswing` and
  `python tools/export_cycle_to_simscape.py py_nopayload_noswing --dx300` in a
  separate checkout. The exporter now appends soil columns. Compare the shared columns.
* The [review script](../matlab/excavator3d/dx300_excavator/Scripts_Data/dx300_review_motion.m)
  uses dx300_set_pins (calls dx300_set_masses), dx300_lock_base and dx300_export_motion_log.
  Changes apply to the in-memory assembly. The base uses stiff damped supports.
  Cylinders and linkage masses are reduced to approximate the Python massless members.

From a Linux shell with the repository root as the working directory, run

```bash
source .venv/bin/activate
matlab -batch "set(groot,'defaultFigureVisible','off'); prj=openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj')); dx300_review_motion; bdclose('Excavator_Motion'); close(prj)"
matlab -batch "set(groot,'defaultFigureVisible','off'); prj=openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj')); previewReplay=true; dx300_review_motion; bdclose('Excavator_Motion'); close(prj)"
python tools/motion_review.py
```

Equivalently, in a fresh MATLAB session at the root, run the following once with
`previewReplay=false` and once in a **new session** with `previewReplay=true`.

```matlab
ver
for f = {'Simulink','Simscape','SimMechanics','SimHydraulics'}
    fprintf('%s %d\n',f{1},license('test',f{1}));
end
set(groot,'defaultFigureVisible','off')
prj = openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj'));
previewReplay = false;
dx300_review_motion
bdclose('Excavator_Motion')
close(prj)
```

The original configuration can be reproduced separately with the following commands.
The temporary input name protects the archived output. The local replay matched
the [original 13,504-row CSV](../rl/3d4_simscape_py_nopayload_noswing_dx300geom.csv)
byte for byte, SHA-256 `e475598d070a9db8fb02752a439672e9cbbe175549dd7f7c80b2cf1ad2ef2900`.

```bash
cp rl/3d4_cycle_py_nopayload_noswing_dx300geom.csv rl/3d4_cycle_review_motion.csv
matlab -batch "set(groot,'defaultFigureVisible','off'); prj=openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj')); dx300_set_pins; dx300_lock_base; cycleTag='review_motion'; dx300_python_cycle; disp(license('inuse')); bdclose('Excavator_Motion'); close(prj)"
cmp rl/3d4_simscape_review_motion.csv rl/3d4_simscape_py_nopayload_noswing_dx300geom.csv
```

## Acceptance and exports

The proposed engineering screens were chosen for this study before scoring the local
replays. They are provisional, not OEM tolerances. Require increasing time, full
coverage, finite values, the intended assembly (initial roll within 1° of the target)
and **all three** conditions per cylinder.

1. Extension RMSE ≤ 2 mm (a small fraction of the shortest modeled stroke).
2. Signed force RMSE / RMS(Python force) ≤ 0.10, avoiding division by individual
   near-zero forces.
3. Pearson correlation ≥ 0.95 to detect shape, sign and timing discrepancies.

The script exports [seeded](../rl/3d4_simscape_review_seeded.csv) and
[preview](../rl/3d4_simscape_review_preview.csv) tables automatically with time in
seconds, extensions in m, forces in N, swing in rad, torque in N m and frame data.
Preserve these together with the input, git commit, command, version, warnings,
[metrics](../rl/3d4_motion_metrics.csv) and plots in the table below. Solver row
counts (9,827 and 8,763 locally) may vary. Run `python tools/motion_review.py`
to regenerate the comparison from the CSVs alone. It writes all outputs before
returning **exit status 1** when the seeded unshifted screen fails. The reported
failure is intentional. Inspect the printed run labels.

Interpolation uses all 1,491 Python timestamps at 100 Hz. Signed pressure in bar
maps to force using the cap or annulus area. Double the Simscape single boom reading
for the pair. Use the recorded arm and bucket signs, consistent with the
[static bucket sweep](../rl/3d4_bucket_sweep_simscape.csv) and its
[Python counterpart](../rl/3d4_bucket_sweep_python.csv). The older static helper
negates bucket force and should not be used for this comparison.

| Replay and plot | Axis | Travel RMSE (mm) | Force RMSE (kN) | Normalized (%) | r | Screen |
|---|---|---:|---:|---:|---:|---|
| [Original](../rl/3d4_original.png) | Boom | 15.856 | 35.964 | 14.51 | 0.7364 | Fail |
| Original | Arm | 14.260 | 42.037 | 144.09 | 0.1481 | Fail |
| Original | Bucket | 15.211 | 20.911 | 191.86 | −0.6976 | Fail |
| [Seeded](../rl/3d4_seeded.png) | Boom | 15.856 | 37.766 | 15.24 | 0.7282 | Fail |
| Seeded | Arm | 14.261 | 4.059 | 13.91 | 0.9856 | Fail |
| Seeded | Bucket | 15.211 | 1.157 | 10.62 | 0.9942 | Fail |
| [Offline preview](../rl/3d4_preview.png) | Boom | 0.378 | 3.775 | 1.52 | 0.9958 | Pass |
| Offline preview | Arm | 0.500 | 1.274 | 4.37 | 0.9985 | Pass |
| Offline preview | Bucket | 0.466 | 0.446 | 4.09 | 0.9991 | Pass |

The original boom roll starts at −168.45°, inconsistent with the command and pin
drawing. Seeding the drawing-relative angles and right slide gives −28.893° against
a −28.890° target. That resolves the gross assembly mismatch. Each plot shows signed
forces on the left and extension residuals on the right.

The original Simulink-PS motion inputs have second-order filters with 50 ms time
constant. After examining the unshifted mismatch we tested a separate offline
diagnostic. A one-second lead-in allows settling. Commands begin at 0.9 s to
anticipate the approximate 2 × 50 ms low-frequency delay. The score uses 1.0–15.9 s
including both endpoints. No fitted lag, force rescaling or trimming inside that
window. That experiment changed settling and preview together.
The separate cases below remove preview entirely.

## Unshifted timing tests

Executed locally on the same R2026b installation. Run from the repository root
in a clean checkout with the committed seeded CSV. Use the seeded command above
if it needs regeneration. In a fresh MATLAB session run

```matlab
set(groot,'defaultFigureVisible','off')
prj = openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj'));
previewReplay = false;
for testName = ["hold","fast","refined","halfstep"]
    timingCase = char(testName);
    dx300_review_motion
    bdclose('Excavator_Motion')
end
close(prj)
```

For a single run set `timingCase` to one of the four names and omit the loop.
The local runs used one batch for hold and fast, then fresh batches for each
step check. The hold and fast cases used `dd3b11e`, refined used `ee28ff5` and
halfstep used `93dd0ef`. The script checks the baseline order and time constant
on all four converters, changes settings in memory, and automatically exports
`rl/3d4_simscape_review_<case>.csv`. It rejects preview for every timing case.
Save these files before another run. Generate the comparisons with

```bash
source .venv/bin/activate
python tools/motion_timing.py
python -m pytest -q tests/test_motion_timing.py
```

The [reporter](../tools/motion_timing.py) produces [metrics](../rl/3d4_timing_metrics.csv),
four force and travel plots, and the [sampling table](../rl/3d4_sampling.csv)
and figure. It reports all passes and failures. A successful report generation
does not imply every case passed. All three screen conditions above apply to
each axis separately.

### Separating causes

1. **Startup.** The mechanism starts at the commanded extension with a nonzero
   Python gravity load, while the exported Simscape boom reaction starts near
   zero. Hold that same position for 1 s before command onset. End with 0.1 s
   at the last position. Compare each of the 1,491 Python samples at exactly
   its elapsed time from onset, including 0 and 14.90 s. This is a prescribed
   hold outside the test interval. No command advance, fitted delay, force
   scaling adjustment or trimming of the path.
2. **Motion filter.** The independent prediction uses two first-order lags in
   series, H(s) = 1/(1 + τs)², initially at rest, with linearly interpolated
   extensions. At low frequency the lag is about 2τ. With RMS extension speeds
   of 159, 143 and 153 mm/s, τ = 50 ms predicts roughly 16, 14 and 15 mm
   travel error. A 5 ms stage gives a predicted 1.4–1.6 mm, inside the provisional
   2 mm screen. This is a replay parameter choice, not an identified valve
   constant. The independent prediction never replaces the input in scoring.
3. **Resolution.** Compare the 5 ms case at the model's normal settings and
   with maximum solver steps of 1 and 0.5 ms. The command interval stays at
   10 ms. Smaller steps can reveal load changes between command samples.

### Outcomes

Triples are boom pair, arm, bucket. The pass column covers only the unloaded
screen. Follow the case links for raw exports and the plot links for residuals.

| Case | Travel RMSE (mm) | Signed force NRMSE (%) | Minimum r | All pass |
|---|---|---|---:|---|
| [Seeded](../rl/3d4_simscape_review_seeded.csv), no hold, τ 50 ms | 15.856 / 14.261 / 15.211 | 15.24 / 13.91 / 10.62 | 0.7282 | No |
| [Hold](../rl/3d4_simscape_review_hold.csv), τ 50 ms · [plot](../rl/3d4_hold.png) | 15.856 / 14.258 / 15.206 | 4.33 / 9.87 / 9.36 | 0.9607 | No |
| [Fast](../rl/3d4_simscape_review_fast.csv), τ 5 ms · [plot](../rl/3d4_fast.png) | 1.589 / 1.432 / 1.526 | 1.63 / 3.04 / 2.83 | 0.9949 | Yes |
| [Refined](../rl/3d4_simscape_review_refined.csv), ≤1 ms · [plot](../rl/3d4_refined.png) | 1.589 / 1.431 / 1.525 | 3.72 / 5.90 / 5.66 | 0.9783 | Yes |
| [Half step](../rl/3d4_simscape_review_halfstep.csv), ≤0.5 ms · [plot](../rl/3d4_halfstep.png) | 1.589 / 1.431 / 1.525 | 3.73 / 5.91 / 5.67 | 0.9782 | Yes |

Holding the start reduces the initial force mismatch. It leaves arm travel
RMSE near 14.26 mm. The independently filtered command predicts that held
arm trace within 0.0025 mm RMS. Shortening the filter reduces travel error
by approximately a factor of ten. With that shorter filter, changing the
solver limit from 1 ms to 0.5 ms changes force NRMSE by less than 0.014
percentage points on every axis. The default solver result is more optimistic.

### What the 100 Hz comparison misses

![Same-time sampling sensitivity for 5 ms filters](../rl/3d4_sampling.png)

[Vector figure](../rl/3d4_sampling.pdf). Each point compares both interpolated
signals at the **same** time in each of 1,490 intervals. The final endpoint is
excluded from this diagnostic so each phase has equal weight. The screen above
still includes it. Arm force error varies from 1.88% to 5.92% with sampling
phase in the half-step run. The worst occurs at command knots. This pattern
is consistent with acceleration sensitivity at slope changes in a piecewise
linear position command. It does not identify a physical hydraulic delay.

The supplemental time-integrated force error uses the union of both time
grids. For a linear segment of length Δt with endpoint values a and b, the
integral of its square is Δt(a² + ab + b²)/3. Taking the square root of the
ratio for force difference and reference gives 1.95%, 3.30% and 3.16% for
the half-step run. This includes intersample variation in the Simscape log.
Python force values between knots are still interpolated. The logged boom
absolute peak was 358.14 kN versus 321.44 kN on the command grid. A passing
RMS screen cannot establish peak-load accuracy.

### Unloaded work diagnostic

Sum midpoint force (kN) times displacement increment (mm) divided by 1,000
on the common 100 Hz grid. Split positive increments and negative magnitudes
before summing. Each model uses its own displacement and signed force.

| Axis | Python positive / negative (kJ) | Simscape half-step positive / negative (kJ) |
|---|---:|---:|
| Boom pair | 179.964 / 225.098 | 181.843 / 227.494 |
| Arm | 33.320 / 4.329 | 33.630 / 4.605 |
| Bucket | 7.989 / 0.730 | 8.093 / 0.855 |

These values describe cylinder work in an imposed motion. They exclude pump
input, swing, pickup and dump, soil forces and conversion losses. They cannot
close the L25 energy balance or validate energy recovery. Keep the original
filters in the saved model. Before reporting workbook 3D-4, verify the active
hydraulics and equivalent applied wrench in 3D-2/3, then compare the same
loaded L25 cycle with consistent mass, swing, time origin and work boundary.
