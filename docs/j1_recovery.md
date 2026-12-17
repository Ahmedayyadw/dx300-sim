# DX300 research handover, 17 December 2026

**Current position.** The next learning task is L27 full training by the
researcher. L28 is blocked. The new fixed-load Simscape checks isolate two
causes of earlier failures. They do not close full-cycle validation.

[Progress workbook](../outputs/01a27eeb-8269-7c83-bd7b-89ecad9e4c2b/J1_progress_20261217.xlsx) ·
[39-entry audit](j1_plan_v3_audit.md) · [execution log](j1_overnight.md) ·
[paired plots](../rl/j1_sync.pdf) · [full protocol](../configs/27_j1_protocol.yaml)

## Recovery

At 12135d9 the branch was four commits ahead of draft PR 41 (0a47ad5).
All three short jobs had already finished, with run IDs at 02:07:52,
02:08:54 and 02:09:56 local time. There was no pending pilot or long
training job to restart. The logs establish completion before recovery.
They cannot establish the exact time of the usage interruption. The
38,202-sample fast export existed. Original failed results, recovered local
work and three additional historical log rows remain intact. Both copies
of the workbook have identical cell values. The dated update uses the more
recent copy, SHA-256 f5caea8cd3cb322b1dbd8d9284f9976b6d30a18fd31defebd33e6b98d3d057bc.
The workbook retains the original notes and acceptance criteria. Column L
provides updated evidence for the affected rows. Other rows retain the
original plan's statuses. Refer to the evidence audit for qualifications.

## Completion matrix

| Item | Previous evidence | Current disposition | Required next |
|---|---|---|---|
| L23 | Long bucket missed brochure reach and depth | Viewer mounting corrected. Accuracy against the machine still open | Verify pin drawing, installed attachment and stroke references |
| L24–25 | Timing and mechanical closure passed | Retained. Hydraulic closure unverified | Metered pressure, flow and shaft power |
| L26 and CT-1 | Matched mechanical subset | Retained as deterministic controls | Common feedback access and equivalent work |
| L27 | Zero residual parity | Three single-cycle pilots completed. Zero seeds demonstrated convergence | Full training and five-checkpoint assessment per seed |
| L28 | Four deterministic controllers | Blocked | Converged policies, pump boundary and common seed, pin and relief protocol |
| 3D-1 to 3D-3 | Assembly, hydraulic and prescribed wrench checks | Pump demand still exceeds rating. Contact remains imposed | Verify hardware and independent soil interaction |
| 3D-4 | Fixed-mass lift passed. Dump failed two screens | Paired reconstruction passed on lift and dump. Original results retained | Independent loading, release and full energy comparison |
| 3D-5 | Viewer and GIF | 12 nodes checked over 360 clay poses | Calibrated geometry, final review of publication figures |

## Results suitable for a methods and results draft

A fixed-base Simscape Multibody inverse-dynamics replay used a constant
1625.316 kg sand payload at the simulated bucket centre of mass. The CAD
body mass was 2745.316 kg. Inertia scaled in proportion to mass. In the
matched windows the Python model holds this mass through lift and swing
(3.80–9.34 s) and nominal dumping (9.35–12.49 s). It releases the load at
return. No applied soil wrench or prescribed payload reaction entered the
attached-body simulation. Both formulations share geometry assumptions,
including slender-link inertias and simplified secondary masses.

For all cases the exact approach was to add one second of stationary
initialization, compare at the original 10 ms stamps and retain an
additional 0.1 s of input at the end. No fitted shift, signal preview,
force rescaling or per-axis selection was used. Slide position is referenced
to the assembly pose. The Python force reference uses signed equivalent
pressure times cap area for positive values or annulus area for negative
values. Conversion from bar and m² to kN uses a factor of 100. The equivalent
boom area represents two cylinders, so the Simscape one-cylinder reading
is doubled. The original command round-trip test covers all 1801 stamps,
three extensions, swing and four pressures at the export precision.

The comparison varied the time constant of two identical converter stages
and the interpolation of position commands. Dense commands used a cubic
spline evaluated every 1 ms, retaining every original knot. Simscape still
linearly interpolates successive commands. This is an offline reconstruction
with access to adjacent samples, not a real-time control method.

| Command spacing / stage time (ms) | Arm force correlation | Arm force NRMSE | Bucket travel RMS (mm) | Bucket force NRMSE |
|---|---:|---:|---:|---:|
| 10 / 5 | 0.94122 | 4.35% | 2.48342 | 9.36% |
| 10 / 2.5 | 0.72511 | 10.50% | 1.24174 | 22.91% |
| 1 / 5 | 0.99594 | 1.15% | 2.48343 | 2.20% |
| 1 / 2.5 | 0.99785 | 0.83% | 1.24175 | 1.49% |

[Original dump failures](../rl/j1_dump.csv) · [paired results](../rl/j1_interpolation.csv).
All six axis/phase combinations met travel RMS ≤2 mm, normalized force
RMS error ≤10% and Pearson correlation ≥0.95 in the dense 2.5 ms case.
Force normalization uses RMS reference force. Correlation instead measures
centred co-variation and can fail with small relative error on a large
mean load. An independent linear response calculation with transfer
function 1/(1+τs)² reproduced the bucket travel trace to within
0.00001 mm RMS. Low-frequency delay approximately equals 2τ. Halving τ
nearly halved travel error under either interpolation. At constant τ,
densifying the command reduced discontinuities in segment velocity and
force ripple. Changes in prescribed acceleration affect inverse dynamics.
Between-knot integration of squared force error relative to the linearly
interpolated Python reference also improved for the arm at 5 ms
(2.33% to 1.12%). This supports a timing and interpolation explanation
within the replay. Neither densification nor a filter change establishes
which accelerations occurred on a real excavator.

## Synchronization and display

[Viewer nodes](../rl/j1_nodes.csv) · [length and speed](../rl/j1_closure.csv)
· [aligned frame](../rl/j1_aligned.png). Python and MATLAB read the same
clay poses at 50 ms intervals. Inverse yaw and relative-link rotations
recover mount vectors at every pose. Both four-bar rod lengths and all
three cylinder lengths are checked, including the selected intersection.
Displacing any one node by 1 mm or duplicating a timestamp triggers a
regression failure. Maximum inter-viewer node discrepancy was below
1e−10 mm, consistent with roundoff. Separately integrated MATLAB clay
states yield 0.000002 mm bucket cylinder RMS discrepancy. The sand CAD
test uses its own v3 pivots, loading and timestamps. Its errors must be
reported independently of this common-input display check. The GIF
runs/j1_aligned.gif uses every second sample at 10 Hz. The older export
remains available. Pin forces remain estimates under the historical model.

## L27 evaluation

[Results versus PD](../rl/j1_pilot_pd.csv) · [pilot traces](../rl/j1_pilot.pdf).
Each evaluation completed 360 holds, collected 1380.526 kg and recorded
zero sampled pressure violations. The peak ratio is the maximum of
equivalent pressure magnitude divided by its directional setting.
Positive drive work is mechanical work after the explicit boom loss.
It cannot support a fuel, hydraulic efficiency or emissions comparison.

| Policy | Boom RMS (rad) | Positive work (kJ) | Peak ratio | Final absolute error (rad) | Terminal check |
|---|---:|---:|---:|---:|---|
| PD | 0.013490 | 507.454 | 0.864432 | 0.025794 | Reference |
| SAC 0 | 0.015229 | 507.493 | 0.864755 | 0.029696 | Fail |
| SAC 1 | 0.011703 | 506.148 | 0.863898 | 0.026492 | Fail |
| SAC 2 | 0.013443 | 507.443 | 0.864339 | 0.020106 | Pass |

Checkpoint folders under runs/ are 20261217-020752_j1_protocol_s0,
20261217-020854_j1_protocol_s1 and 20261217-020956_j1_protocol_s2, each
under episode_0001. Local archives passed ZIP checks. Recomputed RMS,
work, pressure and reward matched each evaluation row. The PD reference
was checked against runs/20261217-014132_27_j1_cycle_s0/cycle.csv.
Pilot and full checkpoints are deliberately incompatible. No holdout
or long training was executed. The [precommitted protocol](j1_overnight.md)
requires at least five deterministic assessments per seed. The pilot spans
only one episode, so neither convergence nor superiority follows.

### Researcher commands

From the repository root, run serially. Reserve approximately 7–10 hours
of CPU time and 2 GiB for training outputs. This is a planning estimate
from the 55–58 s training-plus-evaluation pilot times. Actual contention,
solver effort and checkpoint I/O will affect it.

```bash
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for seed in 0 1 2; do
  python -m tools.j1_protocol --full --seed "$seed" || break
done
```

If interrupted, use the last complete block for that seed with
`python -m tools.j1_protocol --full --seed 0 --resume runs/FULL_RUN_ID/episode_0010`.
Replace the seed, run ID and block with the actual saved values. Require
progress.json. Load only trusted local archives. Do not relaunch completed
seeds. The learner saves every 3600 transitions to a fresh run directory.

## Reproduction and external requirements

Use Python 3.12 with the project venv. MATLAB R2026b with Simulink, Simscape
and Multibody ran the motion model locally. For fresh reproduction only,
use the v3 motion inputs and L25 exports from the [earlier runbook](j1_execution.md).
The following MATLAB runs use different output names. Skip existing jobs.
Each project opens in a fresh session. Do not save the in-memory changes.

```bash
source .venv/bin/activate
matlab -batch "addpath('matlab/flex8dof'); j1_viewer_check"
python -m tools.j1_recovery
for task in j1_attached j1_dump_timing 'stageMs=5; j1_dump_dense' 'stageMs=2.5; j1_dump_dense' j1_dump_refined
do
  matlab -singleCompThread -batch "set(groot,'defaultFigureVisible','off'); prj=openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj')); $task; bdclose('all'); close(prj)" || break
done
python -m tools.j1_sync
python -m tools.j1_refinement
```

Raw exports stay local in rl/j1_{attached,dump_fast,dump_dense50,dump_dense25,dump_refined}_motion.csv
and runs/j1_viewer_nodes.csv. The original traces and new dense exports
are intentionally outside Git. Each new 0.5 ms case produced 38,202
timestamps. Run only the two Python analyses to postprocess saved logs
in a separate output checkout. The original sand source and v3 commands
are tracked. The 3D assembly is a modified MathWorks Excavator example.

### Priorities

1. Researcher launches L27 and records all seeds, interruptions and holdout results.
2. Obtain machine variant, bucket tooth point, pin coordinates, closed cylinder lengths and inertias. Recheck L23 and the mounting assumptions before using pin forces in design.
3. Obtain paired pump displacement, pressure, speed, flow, shaft torque, case drain and regulator signals at matched oil temperatures. Measure relief cracking and surge separately.
4. Obtain synchronized cylinder position, chamber pressures and load measurements through digging, filling and unloading. Include sensor timing, tare uncertainty and contact forces. Compare on independent cycles.
5. Extend 3D-4 to variable mass, discharge momentum and validated hydraulic actuation. Reconcile energy on one boundary before running L28.
6. Preserve independent policy cohorts, resolve soil citations and review the journal target before submission. No machine validation or hybrid fuel benefit is established.

## Independent numerical review

[Step sensitivity](../rl/j1_refined.csv) · [whole-trajectory kinematics](../rl/j1_motion_sync.csv)
· [signed cylinder work](../rl/j1_work_sync.csv). For 1 ms knots and 2.5 ms
stages the ode23t maximum step was halved from 0.5 to 0.25 ms.
The first refinement terminated with exit 143 without an export. The
single-thread retry produced 76,402 samples and all six comparisons still
passed. Maximum changes in travel RMS, correlation and force NRMSE were
2.54×10⁻⁷ mm, 0.0000290 and 0.01604 percentage points. These results
suggest solver resolution is secondary to the command representation
for this experiment. No claim of convergence across solvers.

Inverting logged slide displacements on the observed monotone branches
and rotating the reach by the recorded swing gave 11.754 mm tip RMS
and 22.288 mm peak error over 1801 samples, versus 23.508 mm RMS for
the original. This verifies kinematic synchronization across the cycle
only. The payload is wrong outside the matched windows. For lift/swing
and dump the summed signed Simscape minus Python cylinder work was
+0.618 and −0.020 kJ respectively at the 0.5 ms limit. Work uses mean
force times displacement increments between selected endpoints, excluding
the inter-phase interval. It neither measures pump work nor tests actual
fuel consumption. The results are numerical evidence on the inspected
trajectory. A held-out measured cycle is needed before generalization.

## Software and repository verification

`python -m pytest -q -ra` produced **171 passed, 0 failed, 0 skipped,
4 warnings in 46.00 s**. Warnings are existing Gymnasium unbounded
observation checks. Ruff passed on all changed Python files. All 147
recovery blobs were checked again. The working tree retains the three
local historical log rows and pre-existing untracked work. No changes to
Labs 01–14 or saved SLX models. New high-rate motion traces remain local.
Run `git diff --name-status 0a47ad5..HEAD` for the manifest.

Commits d2fd802 and e8cfd84 cover the protocol and pilots. 578b61a
and 12135d9 cover viewer alignment and the original timing experiment.
ad0b48e, 4408c13 and fac50d3 cover interpolation, node verification,
the refinement and the PD comparison. Keep the feature branch
`feat/b1-lqr-adrc` separate from master pending research review.
