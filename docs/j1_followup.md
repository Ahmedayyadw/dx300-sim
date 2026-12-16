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
