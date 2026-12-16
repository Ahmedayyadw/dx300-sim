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
