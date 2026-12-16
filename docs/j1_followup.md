# J1 follow-up to d4c6b9c

## Recovery and plan

Fetched feature branch, confirmed draft PR 41 to master, verified 143 archive
additions and four modifications by blob ID. Preserve three extra historical
run rows locally. The merge-base diff at d4c6b9c contains 1,486 files,
568,150 insertions and 93 deletions. STEP accounts for 364,983 insertions
and CSV for 186,866. Use git diff --numstat origin/master...d4c6b9c.
The earlier +607,704 figure remains unreproduced. No deletion.

Test the signal convention and full link estimator on the previous stress
moves, isolate saturation in ADRC, audit pump regulation, then check the
loaded replay with independently calculated loads. Preserve historical
models, data, and criteria. Keep training and 100-move evaluations off.

## B1 first pass · fcb73ca

From the root with the virtual environment active, run
`env -u OPENBLAS_NUM_THREADS python -m tools.j1_link`.
The [22 trials](../rl/j1_link.csv) include six historical controls, the
same estimator given transmitted torque, the coupled estimator and an
ADRC observer using the interval mean of saturated command minus gravity
feedforward in normalized units. B1 geometry and saturation remain fixed.
Radau 1e−6/1e−8, 50 ms command holds, 5 ms observations, 2.5 ms LQR refinement.

Use **transmitted spring torque** after the directional cap as the link
measurement. The actuator torque after command saturation is a different
signal. Subtracting actuator friction from the measured link input again
is inconsistent with the link equation. For fixed mass and no soil form
I(m) = ∫ M₂,: dv + ∫ (h₂ + G₂) dt in N m s using adjacent endpoint
averages. With the same COM and inertia per kg the expression is affine.
Estimate m from ∫s₂ dt − I(0) divided by [I(full) − I(0)] / m_full.
This includes all four joint velocities. No direct differentiation or
true payload input to the estimator. Preserve the original filter and bounds.

LQR 70 peak absolute estimate error was 2,286 kg for both historical and
signal-only variants. It fell to 39.69 kg with the coupled estimator and
17.92 kg with refinement. The previous 1,499.58 kg statistic is the
difference between estimators on fixed motion, a distinct quantity.
PD 60 and ADRC 60 peak errors increased. Small single-window sensitivity
can amplify integration error, warranting a weighted fit. No acceptance
threshold added. Initial regression 140 passed with four existing warnings.

## Overnight checkpoint · 17 December

- [x] P0. GitHub confirmed d4c6b9c, draft, +568150/−93. Recovered
  completed results from the local commits below without rerunning.
- [x] P1. Weighted constant-load stress cases, both sample periods.
- [ ] P1–2. Dynamic loads, conditioning, measurement and parameter perturbations.
- [x] P2. Isolate displacement. Full regulator calibration requires data.
- [x] P3. Fixed-mass lifting check. Full independent soil contact still open.
- [ ] P3–5. Lab evidence, regression and synchronized energy visualization.
- [ ] P6–8. Reconcile local and tracked counts, handover, draft update.

### Weighted observations · d477da6

Run `env -u OPENBLAS_NUM_THREADS python -m tools.j1_link --weighted`.
[All 12 cases](../rl/j1_weighted.csv) use the original smoothing gain α.
With a = ΔI / m_full, b = measured impulse − I(0), update information
H ← (1−α)H + αa² then m ← m + αa(b − am)/H, initialize H to squared
static gravitational sensitivity over one hold. This suppresses division
by nearly zero individual sensitivities. ADRC uses the applied command.
LQR 70 peak estimate error is 27.47 kg at 5 ms and 12.81 kg at 2.5 ms.
PD 60 and ADRC 60 are now 19.37 and 17.99 kg at 5 ms. Known full initial
load favors these cases. No extrapolation to changing payloads.

### Pump and attached load · 6c05d41 and 0416e63

Open the project as in [the execution record](j1_execution.md) in fresh
MATLAB batches and run j1_displacement and j1_attached separately.
Then run `python -m tools.j1_attached`. Both use the previous solver settings.
[Pump CSV](../rl/j1_displacement.csv) isolates the 140 cm³/rev displacement
from [Kawasaki](https://global.kawasaki.com/en/industrial_equipment/hydraulic/pumps/k5v.html)
for K5V140DT (manual SP000068). Simscape source SID 164 imposes 1,500 rpm.
The nominal engine variable does not set actual speed. The ideal limit
is 210 L/min per pump. Logged peak is 209.75 L/min. Shaft demand fell from
544.07 to 227.11 kW but still exceeded 147.10 kW for 8.22 s. SP002030
pp.57–58 describes speed-dependent EPPR regulation. The demo limits
displacement using flow demand and speed without reproducing this loop.
SP001751 p.24 supplies pressure test points, no measured flow entries.
The two cases can move different loads through different paths.
Energy differences are not efficiency gains.

[Direct CAD test](../rl/j1_attached.csv) · [forces](../rl/j1_attached.pdf).
The Simscape bucket body carries 1,625.316 kg extra at its existing COM,
scaling all its inertia components in proportion. No prescribed reaction
or soil wrench. The mechanism solves for cylinder forces independently
under prescribed motion. Only the 555 loaded lift/swing timestamps
3.80–9.34 s match the mass condition. The rest of this raw trace must
not be used for validation. Boom/arm/bucket force NRMSE 2.49/2.37/1.87%
meets the existing screens. This does not verify changing mass, hydraulic
tracking, real pin forces or field loads. Regression 142 passed, 4 warnings.

### Independent equation check and two-move matrix

Use `env -u OPENBLAS_NUM_THREADS python -m tools.j1_moment` (5a792c0).
For each COM use its radial and vertical offsets r,z from the boom pivot.
About that pivot the contribution per kg is r(a_z+g)−z a_r plus
L²/12 times [φ̈ + sin φ cos φ ψ̇²]. The radial acceleration includes
−(r+r₀)ψ̇². SymPy differentiates the swing kinetic term. With the same
interval accelerations and endpoint averages this [Cartesian reconstruction](../rl/j1_moment.csv)
reproduces the 39.69 and 17.92 kg LQR peaks and the move 60 regressions.
Maximum peak difference across eight trials is under 0.00007 kg. This
cross-check shares the integrator, controller and mass assumptions.

Run `env -u OPENBLAS_NUM_THREADS python -m tools.j1_matrix` (d4520f1)
then `python -m tools.j1_paired`. [84 simulations](../rl/j1_matrix.csv)
form [42 pairs](../rl/j1_paired.csv) · [plot](../rl/j1_paired.pdf).
These are two moves, the largest upward and downward reference changes
in the seed 123 data (68 and 70). Per controller and direction compare
historical vs weighted on four B1 histories plus full-load cases with
5% multiplicative Gaussian torque noise (Lab 09d, one draw per hold,
common seed 0) or ±20% physical COM distance (Lab 18), one at a time.
No noise calibration. The controller retains nominal geometry.
Held traces under runs/20261217-013344_j1_matrix_s0/ include all joint
states and raw, applied and transmitted torque. All 24 clean historical
rows reproduce endpoint error exactly and work within 3e−12 kJ.

Mass RMSE uses estimates at command issue, including the initial prior
and the first command at the 5 s payload jump. Weighted RMSE fell in 41
pairs but rose 0.414 kg on PD 68 fill. From 5 s onward 15 cases worsened,
most notably ADRC 68 dump (+261.37 kg). A prior weighted by previous
information cannot infer an unannounced load jump immediately. Full-load
mean RMSE across six weighted runs rose from 3.72 kg to 92.18 with noise
and 160.90/161.58 with COM error. The combined ADRC change includes the
observer correction. Bias and payload cannot generally be separated from
one link torque alone. Observability depends on posture and acceleration.

Final tip error declined in 35 pairs, absolute boom work in 24. Noise
raised weighted mean final error to 0.579 cm vs 0.420 historical.
Overshoot uses signed target crossing at 5 ms. Settling is the first 50 ms
sample remaining within 2% of the requested excursion through 10 s,
a descriptive metric only. All settled by that definition. This is no
stability proof. Command effort is RMS requested torque. Saturation time
integrates an indicator within each hold. Signed equivalent pressure
reached both ±323.61945 bar boundaries by construction. No real valve
compliance or controller superiority is established. Retain historical B1.

### Rated speed and power

Run the same fresh MATLAB project with `j1RatedSpeed=true; j1_displacement`
(00429c0), then `python -m tools.j1_hydraulic`. The source speed and its
measurement filter initial values change together. [Rated run](../rl/j1_rated.csv),
[power reconstruction](../rl/j1_hydraulic.csv), [ideal bounds](../rl/j1_ideal_envelope.csv)
and [plot](../rl/j1_hydraulic.pdf). At 1,900 rpm the two shafts reached
288.28 kW, 1,448.90 N m and 1,006.65 kJ of integrated excess. For each
pump Δp[bar] D[cm³/rev] n[rpm]/600000 matches mechanical kW collectively
within 0.00018 kW. This behaves like ideal conversion. No measured
efficiencies. At equal pressures the ideal per-pump ceiling is the smaller
of nD/1000 and 300 P_rated / Δp in L/min. At 320 kgf/cm² the latter is
140.625 L/min vs 266 geometric. This assumes all rated power for the
pumps, no losses or auxiliaries. It is a feasibility bound. The 1,500 rpm
case has no verified available-power curve. A direct speed source and
no shared shaft power controller explain why displacement calibration
alone fails. Retain both MAT files locally and request measured P–Q,
speed droop and two-pump torque regulation before fitting the plant.

### L27 software integration · a422cb9

The residual Gymnasium candidate uses L24 reference and gains, L25
soil, shared continuous digging and bounded boom action in the other
phases. Its 26 observations include plant states, reference, progress and
simulated payload. Action 0 preserves the PD command within directional
limits. The experimental reward uses squared position and velocity errors
and positive post-loss actuator power normalized by the historical L16
reference. This prototype reward and the convergence check need review.
No model trained. All 360 steps per soil completed with zero residual.
Drive work was 507.453666, 441.675576 and 503.261017 kJ for clay, sand
and gravel. Work and collected mass matched L26 PD within relative 1e−6.
Run `python rl/27_j1_cycle.py -m soil=clay,sand,gravel`. The script
constructs SAC and checks action shape, then tests deterministic baseline
equivalence. Raw cycle.csv files stay in the three run directories.
L27 requires three converged seeds. No L28 comparison can yet be claimed.
