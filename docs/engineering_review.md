# Engineering review • 16 December 2026

**Update.** The [execution record](j1_execution.md) extends this review
with FIX-2, L25, matched L26 and the loaded sand replays. The Fluids demo
exceeds the machine power reference. The evidence below records the earlier checks.

## What the evidence supports

**Software verification** checks numerical identities, unit conversions, saturation,
scenario matching and repeatability. **Model comparison** checks agreement between
implementations with some common assumptions. **Physical validation** requires independent
observations with known uncertainty. The brochure dimensions are limited geometric
evidence. The bucket radius was fitted using a digging-force target, so agreement with
that same target is calibration. No measured cycle pressures, joint angles, pin strains,
pump flow, fuel rate or soil tests accompany these results.

## Geometry, dynamics and load path

[Plant](../dx300sim/flex8dof.py) · [rigid-body terms](../dx300sim/flex8dof_dyn.py)
· [reactions](../dx300sim/flex8dof_pins.py) · [boom data](../dx300sim/dx300_params.py)

In SI units the link coordinates are swing, boom, relative arm and relative bucket
angles in radians. With cumulative planar angles α and link lengths L, the tooth
position is r = r₀ + Σ Lᵢ cos αᵢ, z = z₀ + Σ Lᵢ sin αᵢ. Swing rotates r into the
horizontal plane. Each column of the planar Jacobian J contains the corresponding
downstream derivatives. A force F **on the bucket** therefore does power FᵀJq̇.
For actuator coordinates θ and transmitted torque s (N m), the equations are

```text
M(q) q̈ + h(q,q̇) + G(q) = s + [0, JᵀF]
Jₐ θ̈ = τ_limited − τ_losses − B θ̇ − s
s_raw = K(q)(θ − q) + D(θ̇ − q̇)
```

M is link inertia, h contains Coriolis and centrifugal terms, G is the potential
gradient, Jₐ is reflected actuator inertia, B and D are viscous damping matrices.
The plant uses a fixed base, rigid links, lumped inertias mL²/12 and g = 9.81 m/s².
[Dynamic tests](../tests/test_flex8dof_dyn.py) compare M, G and h against a numerical
implementation and check q̇ᵀh = ½q̇ᵀṀq̇. These checks can share parameter errors.

| Parameter | Model input | Evidence and limits |
|---|---|---|
| Boom and arm lengths | 6.245 and 3.10 m | Manufacturer dimensions as recorded in project. Boom constant BOOM_LENGTH_OFFICIAL_M |
| Bucket radius | 1.60 m in B1/P1, 1.802 m in current cycle configs | Placeholder then identified from bucket digging force, pending drawing |
| Link masses | 2,330 / 1,050 / 1,120 kg | Boom and arm from project specifications. Bucket ESTIMATED |
| CoM offsets | 2.90 / 1.30 / 0.70 m | ESTIMATED. Payload increases bucket mass and inertia at fixed CoM |
| Foot (r₀,z₀) | (0.120, 1.85) m | Sibling-machine proxy. Lab 23 uses approximate joint limits |
| Swing inertia | 60,000 kg m² | ESTIMATED upper body term |
| Bore / rod / stroke | boom pair 140/95/1440, arm 150/105/1755, bucket 140/90/1150 mm | Plant values. Closed lengths and spec variants require dealer confirmation |

The link model uses a 3.10 m arm, while the force linkage uses the shorter Design A
pin layout. The [Simscape bridge](../tools/export_cycle_to_simscape.py) uses DX300 v3
pins for replay. These geometries are not interchangeable. Arm and bucket moment arms
come from tabulated cylinder length derivatives, including the bucket four-bar. The
lookup clamps beyond its table and the circle intersection clips a negative radicand.
These operations do not enforce physically reachable motion. Avoid singular moment
arms. The envelope uses other limits and a 2.000 m closed boom length versus 2.010 m
in the dynamic plant.

The pin routine resolves massless two-force links at E1, then balances forces from C4
through B3 to A using m(a − g) and subtracting the external tooth force once. The
[static balance test](../tests/test_l25_pins_soil.py) checks the reaction change.
A held generalized force is projected back to the current tip using least squares,
so the recovered vector can differ as the pose evolves. Reported pin magnitudes
are in-plane. Cylinder pairs are aggregated. Tangential loads, joint clearances,
bearing stresses, structural compliance, fatigue, tipping and track reactions need
separate analyses. These peaks cannot establish allowable loads or safety factors.

## Oil model and relief

For signed moment arm a = dℓ/dq (m/rad), cap and annulus areas A and B (m²), stroke
S and clamped extension x (m), the scalar cylinder stiffness is

```text
Kᵢ = β a² [ A²/(Ax + Vh) + B²/(B(S − x) + Vh) ]
F_cyl = sᵢ/a                     [N]
p_equiv = F_cyl / (A if pushing else B)   [Pa]
```

β = 1.5 GPa and Vh = 0.003 m³ are effective assumptions. Boom areas combine two
cylinders. Swing uses motor displacement 194.5 cm³/rev and ratio 1280/9.9, with
Δp = s₀/(gear ratio × displacement per radian). Negative pressure in these tables
denotes rod-side loading or opposite swing direction. It is a signed load equivalent,
not a negative absolute chamber pressure. Only the boom has a flow penalty above
494 L/min and a friction approximation (1,900 N Coulomb, 2,500 N s/m viscous).
Volumes clamp at stroke limits without a mechanical stop. No shared-pump allocation,
pressure-state continuity, valve spool, cavitation or thermal model is solved.
Pose-dependent stiffness adds a changing-stiffness term to stored spring energy.
Clipping torque cannot account for relief flow or heat.

The main limit is 330 kgf/cm² × 0.980665 = 323.61945 bar. Swing uses 275 bar
[CHECK units]. The plant maps −pB and +pA through the signed moment arm and orders
the bounds. Standard relief saturates commanded torque. B1 cap additionally clips s
on both sides of the equations. The [signed-pressure checks](../tests/test_engineering_checks.py)
exercise both directions and inspect all 400 records per controller across variants.
At a 0.000001 bar numerical tolerance, the uncapped counts above the limit in either
direction are **42 PD, 157 LQR, 42 ADRC**. All capped counts are zero by construction.
The summary column p_max_bar only checks the positive peak. The most negative uncapped
LQR value is −338.023 bar. Sampled extrema can miss shorter transients.

## Control and fairness

[Move controllers](../dx300sim/flex8dof_ctrl.py) · [cycle controllers](../dx300sim/flex8dof_cycle.py)
· [B1 settings](../configs/15_flex8dof_pd.yaml)

The boom torque is Kref u + gravity feed-forward. Kref is the relief extension torque
at zero boom angle. With error e = reference − angle, PD uses u = 0.8 e + 0.8 ė.
For LQR the design is a gravity-cancelled double integrator, b₀ = Kref/M₂₂ at the full
payload design pose and T = 0.05 s. A = [[1,T],[0,1]], B = b₀ [T²/2,T]ᵀ.
The discrete Riccati solution for Q = diag(3,1), R = 1 gives u = K[e,ė]ᵀ. The test
reconstructs the zero-order hold and gain with python-control and checks both nominal
poles. This does not prove stability of the saturated flexible system.

Linear ADRC uses observer error ε = z₁ − measured angle and bandwidths ωc = 1.7,
ωo = 6.8 rad/s. Its observer and command are

```text
ż = [z₂ − 3ωo ε, z₃ + b₀ u_prev − 3ωo² ε, −ωo³ ε]
u = [ωc²(r − z₁) + 2ωc(ṙ − z₂) − z₃] / b₀
```

The existing observer uses five held-measurement Euler substeps. The stiff plant uses
Radau. The [constant-disturbance test](../tests/test_b1_controllers.py) is an idealized
check. The observer remembers the requested input even under saturation. The B1
estimator reconstructs *raw* spring torque even with the cap enabled and subtracts
an approximate loss based on link speed. The [paired signal check](j1_execution.md) found a peak 1,499.58 kg
difference between estimators on LQR move 70 with motion held fixed. Historical controller data are unchanged.

B1 shares the payload estimator, 100 start/target pairs (seed 123), 10 s horizon and
load steps at 5 s across controllers. Baseline carries 2,286 kg, half-fill goes from
1,143 to 2,286 kg, fill from zero to full and dump from full to zero. The same pairs
recur across variants. The cycle controllers know the simulated payload. The L26 digging-mode extension
shares the continuous actuator loop during digging, so identical dig fill cannot
distinguish the free-motion controllers. Compare whole-cycle work at matched payload.
No significance or real-world fuel ranking is inferred.

## Soil and work

[Cutting law](../dx300sim/soil.py) · [contact](../dx300sim/bucket_soil.py)
· [sampled sweep](soil_sensitivity.md)

With density ρ (kg/m³), cohesion c and adhesion cₐ (Pa), width w (1.334 m [CHECK]),
depth d (m), and zero surcharge, P = w(ρgd²Nγ + cdNc + cₐdNa) in newtons.
For blade rake α, tool friction δ, internal friction φ and failure angle β,

```text
D = cos(α+δ) + sin(α+δ) cot(β+φ)
Nγ = (cot α + cot β)/(2D)
Nc = (1 + cot β cot(β+φ))/D
Na = (1 − cot α cot(β+φ))/D
```

The implementation minimizes over 400 trial angles from 5° to 85° with D positive
and β+φ below 130°. Rake clips to 10–90°. The closed-loop lookup rounds rake to
degrees and interpolates depth on a 1 cm grid. Verify the wedge convention against
the primary text before publication. The model applies −P sin(α+δ) along travel
and −P cos(α+δ) vertically. These directions need not be orthogonal on a curved
path. It adds floor drag tan(δ)mg and tooth resistance σ × 0.0075 m² while submerged.
The swept-volume approximation integrates wd|v| to 1.27 m³. Repeated passes, reversal,
stall fallback to reference velocity, lack of terrain removal and abrupt payload changes
can bias fill and work. The held load is not guaranteed dissipative if motion reverses.

Lab 22 prescribes motion and uses G − JᵀF, including approximate soil inertia −ma_tip
in F and soil gravity in G. It omits full rigid-link inertial demand. The former plus
sign reversed the actuator work against penetration. The [regression test](../tests/test_engineering_checks.py)
isolates the teeth and checks positive work. Lab 25 onward uses +JᵀF on the link
right-hand side and carries mass through the dynamics. Its contact magnitude excludes
weight and payload inertia. Avoid direct comparisons of the two force totals.

* B1 reports ∫|s₂ q̇₂| dt in kJ after division by 1,000. The separate [pump proxy](../dx300sim/flex8dof_pump.py)
  uses (positive link work + 2 MPa × swept supply volume)/0.85 on a coarser 50 ms
  grid. Pressure loss and efficiency are assumed in [Lab 09b](../rl/09b_hyd_params.py).
  Neither subtract the two energies nor divide them to infer measured efficiency.
* Cycle drive and negative work integrate max(±τᵢ θ̇ᵢ, 0) per actuator, after command
  saturation and modeled boom losses. Negative work is an upper-bound opportunity
  before conversion losses. No recovery circuit is present. Cycle phase sums
  omit small sample intervals straddling phase boundaries. The soil sweep integrates directly
  across all recorded samples and interpolates the dig endpoint.

## Remaining physical tests

Collect synchronized cylinder extensions, both chamber pressures, flow and payload
with calibrated uncertainties. Measure pins, closed lengths and CoMs. Characterize
soil independently, then reserve different trajectories and soils for validation.
Compare pressure histories, transient duration, tooth path, fill, integrated pump
work and strain-derived loads, retaining all failed trials. Set field acceptance
limits from instrument uncertainty and intended use before acquiring test data.
The [moving-arm screen](moving_arm.md) concerns only prescribed-motion simulation.
