# 3D-4 • Moving-arm Simscape comparison

**Decision** — Hold the unshifted comparison open. The offline prescribed-motion
replay passes after explicit assembly initialization, settling and a known input
preview. This checks mechanical agreement on one trajectory. It does not validate
a causal hydraulic system, field tracking, payload dynamics or soil contact.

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
window. Settling and preview changed together, so the individual effects remain
unresolved. A causal test needs a consistent actuator and sensor model plus
independent trajectories. Repeat with payload and soil only after resolving that gap.
