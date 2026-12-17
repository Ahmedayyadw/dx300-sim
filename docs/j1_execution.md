# J1 execution record • 16 December 2026

## Executive handover

The reduced loaded model closes its mechanical ledger within the original
1% criterion. MATLAB agrees when supplied the same clay loads. The original
unshifted unloaded screen is reproducible. A prescribed sand reaction
brings the arm comparison within tolerance. The complete hydraulic example
exceeds available power and cannot support fuel or efficiency estimates.
All observations are simulated. There are no new field measurements.

Start with the [39-entry audit](j1_plan_v3_audit.md) and [current roadmap](../ROADMAP.md).
This record updates that audit. Reproduction commands assume a separate
checkout of the feature branch, a project environment and the repository
root. Activate it with `source .venv/bin/activate`. Existing export names
are reused, so retain the recovered checkout for reference.

## P0 — Resumed checkout

At eac7c48 GitHub showed +564,771 / −93 vs master. The earlier +607,704
count could not be reproduced. Git numstat attributes 364,983 additions to
STEP geometry and 185,561 to CSV data. The 3D tree has 427 repeated blob
occurrences beyond first copies, including parallel base and adapted project
resources. Content identity alone does not establish that project references
are redundant. No cleanup or model replacement. All 147 archived blobs
reverified. Historical local-only log rows remain outside the PR.

## FIX-2 — Paired check met, hardware setting unresolved

The Doosan DX300LCA shop manual 950106-00075E (serial 5001+, local
Dx300.pdf) SP000031 p.12 lists swing cracking at 275 kgf/cm².
Using standard gravity, 1 kgf/cm² = 0.980665 bar, hence 269.682875 bar,
rounded to 269.7. SP001751 p.26 gives 270–280 bar under locked conditions.
275 bar is the historical model value and the midpoint of that interval.
SP001751 p.12 describes 285 kgf/cm² (279.49 bar) in the surge discussion.
The manual does not prove distinct hardware stages. The [SLR variant sheet](https://la.develon-ce.com/emerging/download/equipment/special-applications/super-long-reach/en_super-long-reach_DX300LCA-SLR.pdf#page=2)
corroborates the unit only. Retain both cases until serial-specific confirmation.

Run from root with the venv active. Use a separate checkout for regeneration.

```bash
matlab -batch "addpath('matlab/flex8dof'); j1_fix2"
python -m tools.j1_checks
```

[MATLAB](../rl/j1_fix2_matlab.csv) 17aa78c and [Python](../rl/j1_fix2.csv)
83e528a use DC4 speeds, accelerations scaled by speed squared, 50 ms boom
updates and 10 ms output. ode15s and Radau use relative 1e-6 and absolute
1e-8 tolerances. The wrapper substitutes the setting in memory and matches
MATLAB's 1.60 m placeholder to the current 1.802 m config including inertia,
damping and gains. Full-grid work includes intervals crossing phase boundaries.
23.85 s is the rounded integration horizon for the 23.86 s reference.

No clipping at 0.5× or 1×. Both nominal peaks are 212.271 bar. At 1.5×
lowering the setting increases peak swing error from 6.484° to 7.068°,
command clipping from 6.645 to 6.795 s and positive drive work from 554.701
to 554.927 kJ. Reconstructed absolute load peaks fall from 284.633 to
280.780 bar, still over the limits for 1.92 and 2.07 s. Durations use
trapezoidal integration of indicators. Torque saturation precedes compliant
storage and cannot clamp its transmitted load. Maximum cross-code peak
difference is below 0.001 bar. This supports numerical consistency only.
No baseline pressure change.

## CHK-1 — Equation check partial

Run `python -m tools.j1_wedge` (edf97c2). [54 cases](../rl/j1_chk1.csv)
span three project soils, depths 0.05, 0.15, 0.30 m and six rakes.
Resolving the blade and failure-plane resultants in two directions gives
the same P as the scalar FEE within 1.5e−11 N. A first test used the wrong
vertical blade sign (361.55 vs 21.92 kN with surcharge). Using the force
on the wedge, positive upwards for rake + friction below 90°, fixed the
independent check. The baseline code is unchanged. Wedge length is
d(cot a + cot b), weight is half length × depth × width × specific weight.
The 400-angle grid over 5–85° differs by at most 0.109 N from bounded
continuous minimization on that domain. Positive reaction alone cannot
establish physical validity. The adhesion coefficient factor reaches −2.604
at low rake. Investigate before extrapolating to shallow cuts.

[Abdolmohammadi et al., Eqs. 1–5](https://arxiv.org/html/2506.22579v1)
support Nc and Na (3–4). Their weight and surcharge terms (2,5) use
different geometry. They minimize Nγ. [Singh, Eq. 4 and discussion](https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/singh_sanjiv_1995_2/singh_sanjiv_1995_2.pdf#page=3)
also describes that criterion. [McKyes and Ali 1977](https://www.sciencedirect.com/science/article/pii/0022489877900015)
discuss draft minimization for narrow blades. These are distinct contexts.
Holding project geometry fixed, minimizing Nγ instead of total P increases
clay force by up to 280.265 N (10°, 0.30 m). No independent change for
cohesionless presets. This comparison isolates the objective only.
McKyes 1985 book and [Blouin et al. 2001](https://doi.org/10.1061/(ASCE)0893-1321(2001)14:3(102))
full equation numbers remain unverified. Zotero lookup failed and the
publisher abstract cannot close CHK-1. Do not replace the soil law.

## L25 — Loaded mechanical ledger passes the 1% numerical check

Start from the original stiff-dig plant. No baseline files are rewritten.
[Work ledger](../rl/j1_l25.csv) and [paired diagnostics](../rl/j1_review.pdf).
Run from root with the project environment activated.

```bash
python -m tools.j1_energy
matlab -batch "addpath('matlab/flex8dof'); j1_clay"
```

Python 5244d56 uses the L24 reference, L25 held soil wrench and mass updates
every 50 ms. Radau tolerances are 1e−6 relative, 1e−8 absolute. Trapezoid
quadrature uses both endpoints of each interval with its own held command.
5 ms and 2.5 ms are two quadratures of one solution. They do not test contact
update convergence. Continuous stiffness varies with pose, including clipping
of chamber volumes at stroke bounds.

The workbook specifies 1% without a denominator. Use gross positive actuator
input before explicit boom loss, summed by axis. For comparison the clay
residual is also below 1% of net input. Report signed work in kJ with
negative work columns stored as magnitudes. At fixed mass the stored energy
is ½vᵀMv + ½ωᵀJω + Σmgz + ½eᵀK(q)e where e = θ − q. Count signed energy
jumps from changing mass and inertia at unchanged state, using the same
height datum. These are model bookkeeping terms, with no impact model.
Held contact work uses τ_extᵀΔq. Losses include boom friction/throttle,
actuator drag and relative damping. The tested residual is

R = input − negative − loss − damping + contact + mass jumps − Δstorage.

The model omits the configuration reaction for variable K. The separate
diagnostic R + ∫½eᵀ(dK)e isolates that contribution. The pass flag uses
**uncorrected** |R| / input. This does not establish thermodynamic closure
for a hydraulic circuit.

| Case at 2.5 ms | Payload kg | Force kN | Drive / backdrive kJ after boom loss | Error % |
|---|---:|---:|---:|---:|
| Sand | 1625.32 | 17.074 | 441.676 / 271.063 | 0.0206 |
| Clay | 1380.53 | 54.257 | 507.454 / 271.032 | 0.0309 |
| Gravel | 1614.82 | 37.689 | 503.261 / 273.508 | 0.0302 |
| No resistance, prescribed full load | 2286.00 | 0 | 438.468 / 280.008 | 0.0290 |
| Clay, minimize weight factor | 1380.34 | 54.272 | 507.475 / 271.032 | 0.0309 |

Both swing settings give identical baseline results without sampled clipping.
Different payloads preclude attributing the entire difference to resistance.
Only clay has nonzero cohesion/adhesion here. Its alternative objective changes
drive work by 0.022 kJ. This is smaller than the quadrature sensitivity.
The physical soil law remains open. In baseline clay, contact work was
−132.202 kJ, net mass transfer −103.132 kJ, storage change −5.465 kJ and
R = 0.157 kJ. Signed negative power is no guarantee of recoverable energy.

MATLAB 2f2b0c8 [ode15s replay](../rl/j1_clay_matlab.csv) integrates the
same held generalized loads and post-dig boom commands, with live actuator
loops. Positive and negative work are 507.4536 and 271.0332 kJ. At 360
shared interval endpoints [maximum discrepancies](../rl/j1_clay_parity.csv)
are 0.000334°, 2.17e−6 rad/s and 0.000482 bar. This does not independently
predict soil or payload. Work differs from older rounded phase sums due to
sampling, phase boundaries and held-input discontinuities.

## 3D-1 and 3D-4 — Commissioning record

DX300 v3 [Lift test](../rl/j1_lift.csv) adf966c assembled and returned
122.791 kN with 350 bar active and 400 bar reactive limits. Pin columns in
kN. These are default force-test settings. This is neither a normal mode
323.6 bar check nor a tipping chart. GPU readback warnings occurred.
The original unloaded half-step files reproduce 1.589/1.431/1.525 mm
and 3.73/5.91/5.67% in boom, arm and bucket order.

The [sand comparison](../rl/j1_sand_parity.csv) 116eb63 uses 1 s stationary
lead-in, no preview, 5 ms filter stages, ≤0.5 ms solver steps and all 1,801
original 10 ms timestamps. Soil is held every 50 ms with the translated
moment and payload gravity through dump. Positive cylinder work in Python
vs Simscape is 269.15/271.43, 88.38/88.93 and 36.34/36.48 kJ.
Arm force NRMSE **fails**, 13.39% versus 10%, even though extension is
within 2 mm. Boom and bucket reach 4.23% and 9.31%. Preserve this failure.

## 3D-4 — Inertia sensitivity and scope of agreement

The separate [six-component variant](../rl/j1_inertia.pdf) 1cc39f7
adds a prescribed reaction to the loaded attachment. At the nominal
bucket COM, use −m(a + g e_z) for the payload and −mL²(n × n̈)/12
for its rotational reaction, with unit link direction n. Differentiate
the stored 10 ms Python positions twice by finite differences. Use the
instantaneous simulated mass, without modelling impact or mass flux.
Rotate the in-plane held cutting force and transferred moment into world
coordinates as the chassis swings. The CAD radial direction is
(−sin ψ, cos ψ, 0). A lumped payload sharing the bucket's COM and
slender inertia is an assumption inherited from Python. This is an
offline consistency test. It uses future samples for acceleration and
does not advance the commands. It cannot independently predict loads.

| Sand cycle | Travel RMS mm | Speed RMS mm/s | Force NRMSE % | Correlation | Positive cylinder work kJ, Python / replay |
|---|---:|---:|---:|---:|---:|
| Boom pair | 1.169 | 1.058 | 2.31 | 0.9963 | 269.15 / 270.20 |
| Arm | 1.307 | 2.612 | 5.32 | 0.9985 | 88.38 / 87.96 |
| Bucket | 1.391 | 2.391 | 3.76 | 0.9991 | 36.34 / 36.14 |

[Full metrics](../rl/j1_inertia_parity.csv). Same 10% force, 2 mm travel
and 0.95 correlation screens as before. All pass **on this imposed sand
trajectory only**. Arm RMS during lift/swing fell from 5.39 to 0.41 kN
and dump from 9.04 to 1.71 kN ([first](../rl/j1_sand_phases.csv),
[second](../rl/j1_inertia_phases.csv)). Frame handling and wrench sampling
also changed, so the improvement cannot be assigned exclusively to inertia.
Neither case demonstrates a loaded hydraulic tracking loop. Independent
wrench sensing, cross-model dynamic pin reactions and hydraulic energy
closure remain outstanding. Do not use this screen for structural sign-off.

[Inverse stroke check](../rl/j1_geometry.csv) inverts V3 lengths on the
monotonic sampled branch with a 1° guard, then applies the Python forward
kinematics to the reconstructed coordinates. The same imposed motion yields
identical positions with both loads. Joint RMS differences in swing, boom,
arm and bucket are 0.143°, 0.084°, 0.074° and 0.137°. Resulting tip RMS
differences are 23.51 mm and 24.73 mm/s. Velocities use differences of
common-grid samples. These are reconstructions, not independent encoders.
The kinematic branch shares the input geometry. The initial tooth height
defines the flat ground datum. No deforming quarry mesh, surveyed grade
or calibrated material is represented.

### Reproduce the 3D and figure outputs

Run after the L25 commands, using the [original environment](moving_arm.md).
Each MATLAB batch uses a fresh project with no saved SLX changes.

```bash
python -m tools.j1_sand
python -m tools.j1_inertia
for task in j1_lift j1_sand_motion j1_inertia_motion j1_fluids
do
  matlab -batch "set(groot,'defaultFigureVisible','off'); prj=openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj')); $task; bdclose('all'); close(prj)"
done
python -m tools.j1_report
python -m tools.j1_geometry
python -m tools.j1_channels
python -m tools.j1_movie
python -m pytest -q
```

The two new raw Simscape CSVs (38,202 rows each) stay local under
`rl/j1_{sand,inertia}_motion.csv`. The 2.5 ms clay trace, load commands,
MAT backup and animation are local under `runs/`. Keep the original
`25_cycle_sand_stiffdig.npz` and `3d4_cycle_sand_stiffdig_dx300geom.csv`.
Do not regenerate historical artifacts in the recovered checkout.

### Mechanical and CAD inventory

The adapted project contains 13 SLX, 23 STEP and 24 SLDPRT files.
`dx300_set_pins` maps V3 geometry to the assembly frames, rotates slide
axes and places COMs. All four logged slide-axis dot products have
magnitude 1.0000 to displayed precision. The pinned bucket linkage uses
estimated geometry. The Python Design A and V3 pin sets differ, especially
the arm tip and linkage. Do not combine cylinder travel offsets across them.
Boom, stick and bucket use 2,330/1,050/1,120 kg and COM distances
2.90/1.30/0.70 m. Auxiliary links are mass-scaled and chassis and base
retain CAD properties. Base locking uses stiff spring supports. Swing
motion is imposed in the replay. Matching the Python 60,000 kg m²
upper-body estimate, undercarriage contact, full-machine COM and front/side
tipping requires configuration-specific component masses, support geometry
and matching lift charts. TIP-1 remains open. The six-dimension L23
comparison and swept cycle trajectory do not constitute a 12-dimension
workspace validation.

## 3D-5, energy management and monitoring

[Frame](../rl/j1_cycle.png) from `runs/j1_cycle.gif`, 180 frames at 10 Hz.
Orthographic projection of Python clay motion with schematic cylinders,
tip trace, swing, carried mass, load and power readouts. It reuses the four
actual phases. Dig includes filling and the return includes repositioning.
No extra approach segment or new trajectory was fabricated. Pin drawing
uses the Python linkage schematic. The energy indicator is a 50 ms
right-endpoint estimate. Use the fine ledger for publication.

[Channels](../rl/j1_virtual.csv) and [figure](../rl/j1_clay.pdf) use 360
endpoints at 20 Hz. Load and mass refer to the just-finished held interval.
A/B3/C4 are planar reactions with the soil force. For pressure in bar and
loaded-side swept flow in L/min, |p|Q/600 equals joint kW. Q uses the area
selected by load direction and is positive into the loaded chamber.
Swing uses geared motor displacement. This identity was checked at each
endpoint. These channels exclude makeup, leakage and pump sharing.
`j1_channels.quality` checks clock consistency and nonfinite channels.
A unit test injects a dropout on a copy of the synthetic boom signal.
The existing `ml/01_fault_iforest.py` uses generated pressure cycles.
No leak detection rate, remaining life or experimental accuracy follows.
Require synchronized measured chamber pairs, calibrated flow, shaft speed
and torque, temperature, known fault events and unseen operating cycles
before developing a field detector.

[Clay link work](../rl/j1_link_work.csv) at 2.5 ms shows 274.183 kJ
negative including 229.873 boom and 40.077 swing. Only 63.786 kJ coincides
with positive demand in the ideal lossless calculation
∫min(ΣP⁺, ΣP⁻)dt. Individual axis overlaps share demand and cannot be
summed. These are mechanical bounds. There is no verified diesel fuel map,
motor/inverter efficiency map, battery pack or SOC trajectory here.
Options outside J1 are direct hydraulic reuse, storage-assisted boom
recovery or electric swing. Architecture selection needs authorization
and component measurements. No fuel saving or efficiency claim.

## L26 — Matched controller comparison

Run `python -m tools.j1_l26` (55e92cf). The [ledger](../rl/j1_l26.csv)
contains nine simulations evaluated at the two L25 quadratures.
Fix the historical swing setting at 275 bar and use the same payload
updates, reference and soil law. The common continuous actuator loop
executes digging. The sampled boom controller changes after digging.
Record commands as applied without stepping the ADRC observer twice.
The PD subset reproduces every L25 field for these cases.

| Soil | PD drive kJ | LQR drive kJ | ADRC drive kJ | Peak boom error ° (PD / LQR / ADRC) |
|---|---:|---:|---:|---|
| Sand | 441.676 | 437.901 | 445.425 | 2.269 / 1.475 / 2.551 |
| Clay | 507.454 | 504.041 | 511.052 | 2.247 / 1.448 / 2.497 |
| Gravel | 503.261 | 499.502 | 507.003 | 2.268 / 1.474 / 2.548 |

At 2.5 ms the largest cylinder and swing pressures were 165.587 and
238.075 bar. All nine had zero sampled clipping and exceedance.
Clay B3 peaked at 307.555 kN for all three, sampled every 10 ms.
The maximum energy residual across both quadratures was 0.04775%.
The CSV pass flag applies to mechanical closure only. No new accuracy
threshold. These data cannot rank digging controllers or robustness.
The B1 capped estimator and ADRC previous-command paths require separate
saturated tests before interpreting the wider controller matrix.
See [engineering review](engineering_review.md). No long training launched.

## 3D-2 — Hydraulic integration runs, machine power check fails

[Plant results](../rl/j1_fluids.csv) · [pump checks](../rl/j1_pump.csv)
· [pressure and power figure](../rl/j1_pump.pdf).

The existing Excavator_Complete model couples pumps, valves, cylinders
and multibody motion. The reversible script selects its **own** 31 s
loadedBucketDigCycle. Do not subtract its energy from the 18 s L25 ledger.
The first attempt c14b008 lost the export path after model callbacks.
A fresh run b181a29 resolved it from the open project and saved the log.
MATLAB R2026b Update 3 with Simulink, Simscape, Multibody and Fluids
ran locally. The run used the project's unchanged variable-step ode23t
configuration, absolute and relative tolerances 1e−3, maximum step 0.1 s, 10,429 logged times. No tolerance
sweep. Use the project settings for reproduction. After the project loop
above run from the repository root with the virtual environment active.

```bash
matlab -batch "addpath('matlab/flex8dof'); j1_pump_log"
python -m tools.j1_pump_plot
```

The pump, swing and function settings in bar were 323.61945, 269.7 and
400. The pump regulation range is 5 bar in Excavator_Init_Params.
Differential pump pressures peaked at 326.75 and 326.97 bar, within that
range. Trapezoid integration of the sampled exceedance indicators gave
7.94 and 11.39 s respectively. This does not directly measure valve flow.
Swing A/B reached 273.14/272.43 bar. Boom head and stick rod reached
400.07/402.85 bar. Chamber sensors and pump differentials are distinct.
A pump relief setting alone does not limit cylinder loads to that value.

The 30–525 cm³/rev demo limits allowed peaks of 433.33 and 466.67
cm³/rev at 1,500 rpm, with B-port flow magnitudes up to 643.84 and
698.13 L/min. The shop manual SP000068 p.6 identifies a K5V140 tandem
pump. SP002026 p.17 lists 200 PS at 1,900 rpm, equivalent to 147.10 kW.
Use this as a reference, without assuming a torque curve at 1,500 rpm.
The combined shafts peaked at 544.07 kW and delivered 5,545.29 kJ.
Even average demand (178.88 kW) exceeds the rating. Integrating only
positive excess above rated yields 3,188.26 kJ. **Reject this plant
configuration for DX300 energy predictions.** Verify pump displacement,
speed command, shared torque control, pressure-flow maps and valve curves
before a paired experiment. Do not substitute the SLR pump map.

Pump audit 38542ab and f572d13 uses signed flow into each pump.
Sum −(pA QA + pB QB)/600 in kW with bar and L/min. Port work was
5,475.23 kJ while the internal hydraulic power integral equalled
shaft work to displayed precision. The two volumetric flows differ
as density changes by up to 24.18 kg/m³ across a pump. Peak absolute
(ρA QA + ρB QB)/60000 was below 4e−15 kg/s. Logged leakage was zero.
Do not interpret the 70.06 kJ difference as measured loss or efficiency.
Full closure needs fluid storage, line, throttle and relief flows and
actuator work on the same time grid. The local MAT and native trace
remain in runs/. No SLX file was saved.

## B1 — Saturated signal audit, ranking on hold

The [single-thread](../rl/j1_b1.csv) and [default](../rl/j1_b1_default.csv)
runs use the original 1.60 m B1 bucket, seed 123, 2,286 kg baseline,
10 s moves, 50 ms commands and 5 ms output. Radau uses 1e−6 relative
and 1e−8 absolute tolerance. Select each controller's largest absolute
uncapped baseline pressure from the stored 100 cases. Run the union
(moves 60 and 70) through all three historical capped controllers.
These are deliberately selected stress cases, unsuitable for averages.

```bash
OPENBLAS_NUM_THREADS=1 python -m tools.j1_b1
env -u OPENBLAS_NUM_THREADS python -m tools.j1_b1
```

The initial launch hit Hydra time interpolation outside the launcher.
103d3d0 removed only launcher configuration. The strict replay check
then stopped at the PD move 70 peak. fc2a44c preserved all failures as
flags and signed differences with the same check per metric
(|Δ| ≤ 1e−6 + 1e−6 |historical|, a software diagnostic). One thread
failed PD and ADRC on move 70, including a PD difference of +0.000518
bar and ADRC boom-tip error difference of +0.00000324 cm. With the
thread override unset (1fb862d), all six matched exactly for absolute
mechanical work, boom-tip error, pressure extrema and final estimated
mass on this host. NumPy 2.5.4 and SciPy 1.18.1 matched the historical
versions. Preserve both results. No general bitwise guarantee.

At each control update, replay the existing estimator with the raw spring
torque and a second estimator with capped transmission. Average each
signal over the same eleven samples including both endpoints. The raw
path reproduces the original final mass. Keep motion fixed and compare
the estimators and their requested commands. On move 70, peak differences
in estimated mass were 687.74 / 1,499.58 / 618.33 kg for PD / LQR / ADRC.
Peak differences in command were 47.59 / 105.02 / 42.28 kN m. Actual
command clipping lasted 0.05 / 0.20 / 0.05 s on the sampled grid.
On move 60 only LQR showed a difference (709.60 kg). These are differences
between estimators, not measured payload errors or closed-loop outcomes.
ADRC still stores its requested feedback during clipping. Select the
observable torque and observer input before changing any benchmark.
The matched L26 controls use known payload, so this estimator discrepancy
does not apply directly to those nine cases.

## 3D-4 — Controlled payload decomposition

The first comparisons differed in both the wrench and its implementation.
2be6910 (results 2852557) isolates the terms using the identical six world components, 10 ms
grid, common held soil, trajectory, filter and solver. The full wrench
reproduces its original input array exactly. Compare normalized force
RMS errors against the same Python force RMS, with the original 10% screen.

| Payload terms imposed | Boom % | Arm % | Bucket % | Arm verdict |
|---|---:|---:|---:|---|
| [Gravity](../rl/j1_gravity_parity.csv) | 4.23 | 13.39 | 9.31 | Fail |
| [Gravity and translation](../rl/j1_translation_parity.csv) | 2.32 | 5.52 | 4.58 | Pass |
| [All, including rotation](../rl/j1_inertia_parity.csv) | 2.31 | 5.32 | 3.76 | Pass |

The largest change comes from the imposed translational reaction.
During lift/swing the arm RMS decreases from 5.39 to 0.48 to 0.41 kN.
During dump it decreases from 9.04 to 2.03 to 1.71 kN. See
[gravity phases](../rl/j1_gravity_phases.csv) and
[translation phases](../rl/j1_translation_phases.csv).
Prescribed travel stays unchanged. This explains the model discrepancy
on this trajectory without establishing the real payload distribution.
Regenerate in a separate checkout after the preceding sand setup.

```bash
python -m tools.j1_inertia gravity translation
for task in gravity translation
do
  matlab -batch "set(groot,'defaultFigureVisible','off'); prj=openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj')); payloadCase='$task'; j1_inertia_motion; bdclose('all'); close(prj)"
  python -c "from tools.j1_report import sand; sand('$task')"
done
```

## Verification, repository and next session

Python 3.12.3 regression totals progressed from 123 at the preceding
review through 124, 125, 126, 129, 131, 132, 133, 135, 136 and **137 passed,
4 existing Gymnasium warnings**. Ruff and Black checks passed on the new
Python tools and test module. These checks do not run the MATLAB project.
MATLAB comparisons were run separately. No experimental measurements.

On `feat/b1-lqr-adrc` keep [PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41)
in draft against master. The change set from eac7c48 adds checks under
tools/, configs/, tests/, matlab/flex8dof/ and the adapted project's
Scripts_Data/, compact evidence under rl/, six run records, and documentation.
Use `git log --oneline eac7c48..HEAD` and `git diff --stat eac7c48..HEAD`
for the complete commit and file manifest. Frozen labs, original models and
baseline results are unchanged. Retain the recovered untracked files and
three local historical log rows. Four new raw motion CSVs and raster copies
of the PDF figures and two extra comparison PDFs stay local, alongside the ignored logs, MAT and GIF.

1. **L26 and B1.** Agree the sensor and saturated observer convention before
   re-ranking or replacing B1. Freeze common work and convergence criteria
   for L27. L28 needs L26 and three converged full-cycle SAC seeds.
2. **3D-2 through 3D-4.** Obtain the matched pump/engine data. Instrument
   actual valve flows, load inputs and pin reactions. Compare the same
   cycle in the coupled plant with signed port work and storage terms.
3. **CHK-1, EXT-1, L23 and TIP-1.** Secure the primary equation pages,
   matched serial specifications, soil tests, component inertias and load charts.
   Keep both swing settings and the baseline soil law.
4. **Publication.** Decide DEC-1 and the RT-1 cohort with the advisor.
   No journal-level machine validation, hybrid design or field detector
   is ready. Require a separate decision before extending the scope.
