# J1 execution record • 16 December 2026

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
