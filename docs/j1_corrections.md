# DX300 J1 scientific correction and verification record

17 December 2026 · Local branch `codex/j1-corrections` · Provisional DX300LCA 5001+.

**The conventional baseline fails the flow screen. Full L27 remains on hold.**
The [original 52 rows](j1_resolution.md) and [100 subsequent audit findings](verification/AUDIT_CROSSWALK.csv) overlap. Do not sum them. The former gives 25 scoped software checks, 21 partial and 6 open. The latter retains 58 open and 42 partial, including 13 P0 findings across both states. Even verified fixtures require independent review. The local audit sources are preserved outside the commit.

## Reproduction

From the checkout root, with the prepared Python 3.12 environment, use a fresh run directory. The full script captures a revision, changes, package versions, input hashes, mount exchange, saved-row drawing and log. It checks hashes and revision again at exit. Use a clean checkout for independent reproduction. Keep the historical outputs and the researcher's run log intact.

```bash
source .venv/bin/activate
tools/j1_verify_local.sh quick
tmux new-session -s dx300-check 'tools/j1_verify_local.sh full'
python -m pytest -qs tests/test_j1_{energy_audit,p0,relief,engine,leak,ml}.py
python ml/01_fault_iforest.py
git log --reverse --format='%H %s' --name-only 199421d..HEAD
```

Use the local CPU for short diagnostics. No GPU training, paid services, 100-move evaluations or notebook upload are needed. The observed host has a Ryzen 7 5800H, 16 logical processors, about 23 GiB of RAM and a 6 GiB laptop RTX 3060. The script limits numerical libraries to one thread. A missing completion file signals an interrupted or changed run. Repeat in a new directory and retain the failed log.

## Gate 1 · Cause of the strict rejection

`python -m tools.j1_screen` samples the successfully integrated, unconstrained mechanical reference including both sides of each 50 ms hold. Radau returns interpolated output on the requested grid. Internal trial evaluations are excluded. The strict counterpart raises during hold index 17, spanning 0.85–0.90 s. That exception alone cannot locate the physical crossing. The independent screen confirms sustained excessive demand under the modeled routing.

| Clay dig through 3.8 s | Output ms | Relative tolerance | First sampled excess s | Peak L/min | Peak positive kW | Gross kJ |
|---|---:|---:|---:|---:|---:|---:|
| 70163d6 | 2.5 | 1e-6 | 0.975 | 611.451 | 104.440 | 155.8734 |
| 70163d6 | 1.25 | 2.5e-7 | 0.975 | 611.461 | 104.440 | 155.8733 |
| Revised exit, before face shear | 1.25 | 2.5e-7 | 0.975 | 600.081 | 104.041 | 147.0740 |
| Revised contact and geometry | 2.5 | 1e-6 | 0.900 | 600.968 | 102.504 | 145.2802 |
| Revised contact and geometry | 1.25 | 2.5e-7 | 0.900 | 600.981 | 102.504 | 145.2802 |

The final dig angle difference between grids was 1.04e-11 rad or less. At 0.900 s the finer trace requested 494.134 L/min, 85.204 kW and 37.58% of the signed link limit. No clipped command samples occurred. Peak link ratio was 0.438. Even a hypothetical single manifold charging all branches at the maximum demanded pressure peaked at 118.924 kW. Both power screens neglect losses and auxiliaries. Use the [net engine rating](https://www.cowdinsa.com/uploads/File/pdfs/doosan/DX300LCA_low.pdf#page=12) of 147 kW only as an optimistic ceiling. The simultaneous relief and flow corner is about 266 kW and serves only as a dimensional scale.

Cylinder flow uses the signed length derivative times actuator speed and the filling chamber area. Swing uses motor displacement per radian and gear ratio. All inlet flows count against 494 L/min, including overrunning makeup. Positive branch power is summed before subtracting mechanical losses. Actual return routing, tank makeup, two-bank regulation and storage could change the result. This proves a displacement shortfall for this motion and supply assumption. It does not establish a machine fault, engine sufficiency, controller feasibility or independence of the 50 ms hold. Recompute a retimed trajectory with new soil, pressure and tracking histories before discussing production.

## Gates 2–3 · Energy, numerics and mechanics

* The replay duplicated relief clipping and bypassed supply. At the original signed velocity fixture it reported 546.94032 kW. The plant and new replay deliver (100 − 10) × 0.85 = 76.50 kW. Replay now uses the plant torque and loss functions, initial payload and dig-only records. Hold quadrature retains left and right limits. Tests include a 900 kg empty bucket with two payload changes.
* A proportional torque multiplier switched abruptly at zero power. The soft diagnostic now allocates positive power by a common ceiling chosen so the sum of capped branch powers equals the available budget. Small demands retain torque and negative work receives no credit. The reversal jump fell from 187.4125 kN·m to below 0.01 N·m in the fixture. The proportional flow screen and this torque surrogate do not model a valve. Strict rejection remains the default whenever shared supply is configured.
* Elastic storage is ½ Σ Kᵢ(qᵢ)(θᵢ−qᵢ)². Differentiating at fixed actuator angle subtracts ½ Kᵢ′(θᵢ−qᵢ)² from link torque. Before and after peak drifts in joules on the final spline were 37.840804 → 0.000000762 (SW), 33.903428 → 0.000005916 (HYD) and 57.868858 → 0.000015858 (MECH). Each release test requires under 0.001 J. Historical dynamics remain available. Current J1 ledger and environment enable the gradient and strict geometry. A common cubic length spline and its derivative replace separate linear tables in the interpolated region. One-sided derivatives operate inside valid stroke edges. Stop impacts, direct-geometry transitions and moving pin-moment validation remain unresolved.
* Legacy static spring clipping changes transmitted torque while retaining quadratic storage. At 1.3 times relief deflection, Radau gave 8284.232 J peak drift. Conservative replay rejects that combination. The isolated chamber uses C dp/dt = inflow − sweep + makeup − discharge. Multiplying by gauge pressure gives storage rate and valve heat pQ. Radau and DOP853 agree with analytic exponential decay for synthetic data. This is a component test. The coupled excavator still lacks dynamic relief, chamber and thermal closure.
* The wetted face length d/sin α gives tangential shear components (cₐwd cot α, −cₐwd) in the drag and downward basis in addition to the wedge resultant. At 45° and 0.2 m in the estimated clay fixture the omitted terms were +4002 and −4002 N. Sand is unchanged. An upward submerged exit previously collected 0.01334 m³ in one test step and now collects zero. The no-fill exit rule is estimated. Soil properties, rake proxy, evolving terrain and held tip wrench remain unvalidated.
* Invalid payload, bulk modulus, friction regularization and off-grid events now raise. Four Gymnasium warnings were the two infinite Box ends in each of two historical boom environments. Their declared bounds now span finite float32, with no observation clipping or warning filter. This is a representation constraint only.

### Independent numerical cross-check

Run `tools/j1_verify_local.sh bdf` for the same two grids with only the integrator replaced. BDF first exceeded the limit at 0.900 s on both. Peak flow was 600.9670 and 600.9804 L/min, with end-angle change 7.44e-9 rad. The fine-grid BDF and Radau peaks differ by 0.00038 L/min. This checks solver sensitivity on one dig, using shared model code.

Integrating max(Q − 494, 0)/60 with linear crossing interpolation and zero duration between the two sides of a hold gives 0.803081 L excess on the fine Radau grid. For a fixed actuator path, stretch each overloaded interval by Q/494. That adds 0.097540 s if all other intervals keep their duration. A uniform stretch would require at least 1.21656 times the original duration. These are kinematic screens only. No fluid store, speed change, command retiming or productivity gain is assumed in the reported 18 s replay.

For a planar link, virtual work τᵢ d(φᵢ−φparent) assigns equal and opposite pitch couples to adjacent links. `pitch_couples` separates the elastic correction from τext − J(q)ᵀFtip. In the 75% relief fixture, omitting the couples left 2198.33, 62.15 and −378.51 N·m about the three centers of mass. With the couples, independent force-arm sums match Iα within 0.01 N·m both initially and after a 0.01 rad bucket shift. The second component reports discretization error. A physically consistent tip-force hold still requires reevaluating the Jacobian and replacing frozen generalized work with tip displacement work throughout the ledger. Do not add these diagnostic couples again to dynamics.

## Conventional baseline and controller check

`python -m tools.j1_verify` independently steps the PD ledger and zero-residual environment on the same clay reference. This is an unconstrained supply **diagnostic** with strict geometric checks. The strict supply counterpart fails. No result below qualifies for fuel or efficiency comparison.

| 18 s diagnostic | Before contact revisions | Current |
|---|---:|---:|
| Gross positive actuator work, kJ | 485.997727 | 432.655340 |
| Post-loss positive work, kJ | 484.340646 | 430.920050 |
| Negative work magnitude, kJ | 252.035753 | 252.023242 |
| Payload, kg | 1467.763 | 629.469 |
| Peak boom error, deg | 8.684 | 3.729 |
| RMS error, rad | 0.07910 | 0.034841 |
| Closure residual, J | −0.857 | −22.369 |

Equal and opposite internal work cancels in the actuator plus rigid-body balance. The current residual is gross positive minus negative magnitude, boom losses (3.532098 kJ) and damping (6.062287 kJ), plus signed soil work (−132.734343 kJ) and mass discontinuities (−43.715479 kJ), minus stored change (−5.389739 kJ). The 0.005170% residual meets the numerical 1% criterion but increased in magnitude. Refine hold and quadrature separately. The work decrease coincides with a large payload decrease. No regeneration credit or saving follows. New Python L21/25/26 output uses negative work labels. Preserve original CSV headings as historical only.

76 common holds advance before policy decisions. The remaining 284 expose no true payload or oil states. Applied torque, observer resets, backward differences, signed pressure, nonstandard bucket mass and grid alignment have regression tests. The clay scale uses matched PD gross work and RMS error. The normalized 360-hold zero-action score of −720 follows by construction. The terminal threshold was retained. Mass now checks the amount actually collected before the policy acts. The separate pilot configuration reproduces historical eligibility. No new pilot or full training. A two-block CPU SAC fixture checked weight, replay and RNG continuation. Discount, sensor availability, saturation, perturbations, tracking stability and matched effort across controllers still need review.

## Evidence, fault diagnosis and validation

The [manifest](research/MASTER_RESEARCH_MANIFEST.md) and [matrix](research/RESEARCH_IMPLEMENTATION_TRACEABILITY.csv) cover R01–22, including alternate reports and supplements, plus a literature note. All 34 texts received a first pass. Duplicates of R05 and R13 add no independent support. Embedded equations and complete claim verification remain pending. [Parameter decisions](parameters/PARAMETER_RECONCILIATION_REPORT.md) link 94 parameter IDs, 11 conflicts, uncertainty and identifiability. References in that register take precedence over inconsistent historical labels.

* R04/R05 support separate rated fuel conversion and swing test semantics. [The engine panel](https://www.cowdinsa.com/uploads/File/pdfs/doosan/DX300LCA_low.pdf#page=5) gives 165 g/(PS h), about 224.34 g/kWh at that point only. The isolated diesel map uses Jω̇ = engine torque − pump torque − auxiliary torque. It rejects extrapolation and requires supplied limits, BSFC, idle rates and inertia. No cycle fuel is predicted. No cracking pressure follows from a full-flow swing test.
* R06 motivates subsystem checks. `python -m tools.j1_external /path/to/Short_Y_cycle_data.mat` verifies the [6-ton loader record](https://doi.org/10.5281/zenodo.10639199) by hash. 220099 samples spanning 440.196 s reproduced 3867.286161 kJ from pressure and estimated flow with zero difference to the supplied derived pump channel. Derived channels share information. This verifies units and processing only.
* R10 gearing and pump displacement leads remain separate hypotheses. R11 supports testing contact sensitivity. R12 informs the [measurement plan](verification/EXPERIMENTAL_VALIDATION_PLAN.md). L23 still fails. Design A, the assembly transforms, a fitted envelope and measured OEM geometry are distinct evidence. A corrected drawing from the saved inverse rows does not alter the extrema.
* The isolated piston leakage module transfers flow GΔp, dissipates GΔp² and predicts blocked pressure equalization or loaded drift. The detector still consumes synthetic waveforms. Healthy training, calibration and mixed evaluation use different seeded cycles. Historical Isolation Forest flagged 316/324 healthy cycles. Revised held-out scoring flagged 5/324 and detected 54.55% of drops and all pulses. Each of six supplementary proxy variations gave 0/200 alarms. The weak drop recall, shared waveform template and absence of real condition labels preclude a deployment claim. A one-epoch LSTM smoke test detected no drops. The historical 47% LSTM false-positive claim remains unverified.
* MATLAB R2026b gradient discrepancy fell from 1924.02337 to 0.00231438 N·m at the checked pose. The reference cylinder exchange agreed within 8.89e-16 m. The corrected viewer annotation has a frame regression. The Fluids license probe returned zero. No coupled SLX or dynamic 3D validation. Run the following after generating mounts with the verification script and setting `d` to its output directory.

```bash
matlab -batch "addpath('matlab/flex8dof','matlab/excavator3d/dx300_excavator/Scripts_Data'); j1_gradient_check; [S,L]=j1_mounts('$d/mounts.csv'); disp(L)"
```

## Implementation order and review

1. Recovery and root-cause reproduction are complete for this checkout. The shared supply remains infeasible. Gates 2–3 remain open. Next compare a held Cartesian tip force against frozen generalized torque on identical 50, 25 and 12.5 ms intervals. Recompute J(q)ᵀF inside the RHS and F·Δr in the diagnostic variant. Separate contact update rate from controller rate. Repeat flow, pressure, mass, pin moments and closure before changing defaults.
2. Reconcile installed bank routing, regulator and relief data, mechanical stops, attachment identity and mass properties. Couple pressure-state and engine components only after establishing the boundary data. Gate 4 is partial. Gates 5–6 require a feasible baseline, sensitivity, independent evidence and review. See the [blocker register](parameters/EXTERNAL_EVIDENCE_BLOCKER_REGISTER.csv).
3. The [39-row impact matrix](verification/LABORATORY_VALIDITY_MATRIX.csv) governs subsequent reruns. Only targeted L22 contact fixtures, L23 saved-row reconstruction, L24–27 diagnostic replays, controller and laboratory tests were performed. No complete historical campaign, changes to frozen L01–14, result replacement or reranking. Use the [independent package](verification/ANTIGRAVITY_VERIFICATION_PACKAGE.md) and request a separate mathematical check before freezing a candidate.
4. Gates 9–12 remain conditional on earlier gates. See [hybrid constraints](verification/HYBRID_ENGINEERING_ROADMAP.md) and [publication evidence](verification/PUBLICATION_EVIDENCE_MATRIX.md). No SOC, HIL, experimental, safety, emissions or commercialization claims.

See [session handover](archive/handover/CODEX_HANDOVER_SUMMARY.md) for exact revisions and test outcomes.

## Late-shift addendum · 17 December 2026 (`3ea5c54..cdb7253`)

* **W01-05 contact-hold refinement**: Evaluated `runs/handover.BPTzLtpR/fixed-{1,2,4,8}.jsonl`. Frozen-to-Cartesian tip-force difference and pin-moment mismatch shrink cleanly as O(h) (`1055.36 → 515.88 → 257.97 → 128.18 N·m` vs `0.00 N·m`). The `0.900 s → ~1.26 s` first-crossing shift is a grazing effect (`497.00 L/min` at 50 ms vs `491.56` at 25 ms in `[0.8, 1.0] s`). Peak dig flow rises to `615.83 L/min` at 6.25 ms. Added opt-in `cartesian_tip_force` support (`3ea5c54`, default `False`).
* **Full-cycle residual (`−22.369 J`)**: Per-segment breakdown gives `dig: +0.061 J`, `lift_swing: +25.736 J`, `dump: −23.397 J`, `swing_back: −24.769 J` (total `−22.369 J`). On step `k=76` (boom ZOH transition), refining post-hoc trapezoidal quadrature from `2.5 ms` to `0.25 ms` drops residual from `16.609 J` to `0.191 J` independent of `rtol` (`1e-6` vs `1e-9`). This confirms pure O(dt²) quadrature error, not a physics defect.
* **Retiming & provisional diesel baseline**: See [CONVENTIONAL_BASELINE_REPORT.md](archive/baseline/CONVENTIONAL_BASELINE_REPORT.md) and [SCIENTIFIC_VERIFICATION_GATE.md](archive/baseline/SCIENTIFIC_VERIFICATION_GATE.md). Fixed-path `1.21656` fails closed-loop recomputation (`506.21 L/min`). Dig-only `f = 1.35` (`19.25 s`) passes strict pooled supply (`476.72 L/min` at `eta=0.85, aux=10 kW`; `484.87` at 25 ms; exact BDF match), while provisional 2-bank `B2` peaks at `336.35 L/min > 247` (`EXT-2`).
