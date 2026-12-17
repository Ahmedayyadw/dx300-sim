# J1 correction register • 17 December 2026

Base `199421d`. Inherited prototype `38d7373`. Engineering scope through `414306a`.
The proposed workbook's 52 defect rows matched the standalone CSV field for field.
The ZIP contains identical copies of all three attachments. Register SHA-256
`3924786f8b5f80b2fa50f8e1ec00c911655eb17576fd813a5eb031a7e2da8ac9`.
Some mechanical and hydraulic fields contain shifted text. Resolve by ID against
the specialist reports, implementation and tests. Duplicate IDs by cause remain
separate so the full input can be traced.

**Verified** applies to the stated software behavior and fixture only.
**Partial** records a narrower result with remaining work. **Open** includes
external evidence needs. No row confers physical validation. Numbers in the
second column refer to F-01 through F-11 from the prior review. See the
[run record](j1_corrections.md) for results, assumptions and commands.

| ID | F | State | Evidence and remaining scope |
|---|---|---|---|
| MECH-01 | 02 | Open | Design A pin triangle and assumed arm closure remain incompatible with the sheet. J1 L is 2.576256 m in rl/j1_inverse.csv. Obtain measured B2/B3/C1 and strokes. |
| MECH-02 | 02,07 | Open | Bucket toggle limits travel. The earlier table fallback and strict checks do not identify the real branch. Need linkage and end stops. |
| MECH-03 | 02 | Open | rl/j1_rank.csv gives data rank 4 of 6. Reach and depth still fail. Restoring the drawing cannot identify the fit. |
| MECH-04 | 08 | Verified | test_j1_energy_audit.py, 0.5 s constant holding torque, subtract its work. J1 gradient enabled, historical core default retained. |
| MECH-05 | 02 | Partial | Default aligned_pins and reaction test in test_j1_mechanics.py. Planar link moments close with separate couples at two poses. 3ea5c54 adds opt-in cartesian_tip_force (0.00 N·m mismatch vs 1055.36 N·m frozen); default retained as False pending review. |
| MECH-06 | 02 | Verified | Default j1_movie.render and animate_cycle_2d.pose use the same mounts. Sampled saved sand poses agree. Frame annotation exercised with an in-memory writer. |
| MECH-07 | 02 | Partial | j1_mounts.m verifies the 12-node exchange and three assembly lengths. CAD replay, inertia tensors, gearing and loaded parity remain open. |
| MECH-08 | 02 | Partial | Orthogonal travel basis tested. Direct face shear restored in both paths. Retain CHK-1 until original derivation and force data. |
| MECH-09 | 02 | Partial | LCA boom stroke separated in dx300_params. Foot, bucket and inertia estimates still span generations. |
| MECH-10 | 02 | Verified | F.forces now subtracts planar tip load in support resultants. test_table_pin_edit_and_resultant and test_l25_pins_soil cover balance. General external couples outside scope. |
| MECH-11 | 07 | Partial | Strict stroke checks active for release tests. No dynamic stop law. Clamping outside stroke remains in permissive mode. |
| MECH-12 | 02 | Open | LC-5 academic case already separate in tools/j1_inverse.py. Verify angular datum and transcription before any transfer. |
| HYD-001 | 08 | Verified | 0.2 s release with 80% relief deflection. MATLAB gradient independently checked at one pose. No conservative claim for hard spring clipping. |
| HYD-002 | 03 | Partial | j1_hydraulics.supply_state pools signed inlet demand, limits positive shaft power and defaults to rejecting shortfall. cdbb42c/cdb7253 add dual-bank pump_demand and j1_retime (dig_1.35 passes strict pooled supply at 476.72 L/min; provisional B2 still 336.35 > 247 L/min). No dynamic displacement controller. |
| HYD-003 | 03 | Partial | Stick A-to-T grid fixed in working copy. j1_displacement.m conditionally overrides pump displacement, speed and relief. Cannot assign every default to every run. Rerun Fluids after configuration review. |
| HYD-004 | 03,06 | Partial | Supply mode removes the stiff single-axis throttle. Friction stays separate from hydraulic torque. Historical overload path remains reproducible. Overrun pressure dynamics open. |
| HYD-005 | 06 | Partial | Signed static relief tests and rod peaks. Spring clipping and conservative mode conflict explicitly. Need pressure states, discharge work and make-up flow. |
| HYD-006 | 02,05 | Partial | LCA stroke 1.440 m, main relief 330 kgf/cm². Historical boom-only 1.450 m retained. Dynamic stops and other variants unresolved. |
| HYD-007 | 01,10 | Partial | flex8dof_pump.py remains a historical boom proxy. New four-axis gross work and external pressure-flow identity are separate. No calibrated shaft-energy estimate. |
| HYD-008 | 01 | Verified | test_j1_supply.py and tools.j1_verify on clay. Gross, negative and loss channels split before sign clipping. No recovery credit. |
| HYD-009 | 03 | Partial | Optional auxiliary_kw deducted from available shaft budget. No calibrated pilot, standby or leakage profile. |
| HYD-010 | 10 | Partial | Radau checks, supply mode without c_flow, three release fixtures. Legacy valve model, stop overshoot and full pressure-step refinement remain open. |
| HYD-011 | 01 | Open | ml/01 and ml/02 remain synthetic. Isolated leakage surrogate is separate. Need measured fault labels and component loss laws. |
| HYD-012 | 05 | Open | Vh convention and swing test conditions unresolved. Retain paired pressure settings. |
| SW-001 | 08 | Verified | test_release at 0.25 s, original diagnostic initial conditions, peak drift below 0.001 J. |
| SW-002 | 02 | Verified | test_pose_by_name shuffles rows and columns, rejects duplicate L and reconstructs all four ground poses. Archived PDF remains quarantined. |
| SW-003 | 01 | Verified | F.drive_power and CycleEnv use pre-loss torque. Positive high-speed input remains charged even with negative post-loss power. |
| SW-004 | 10 | Verified | FlexBoomEnv integrates delivered link work and torque over actual samples with trapezoids. Same convention in C.run_move. |
| SW-005 | 10 | Verified | Phase integration splits sign-separated trapezoids, uses both hold endpoints and clips to actual time. Subsample phases report missing peaks. |
| SW-006 | 10 | Verified | C.check_solution rejects failed, incomplete and nonfinite responses in three runners. Link torque uses capped spring and weighted mean. |
| SW-007 | 05 | Verified | POWER_REFERENCE_W uses converted main setting as normalization only. Protocol score uses frozen numerical scales separately. |
| SW-008 | 02 | Verified | Deep cuts use direct FEE. Invalid inputs and missing wedges raise ValueError. Zero width remains a valid teeth-only diagnostic. |
| SW-009 | 02 | Verified | No reverse, dwell or upward exit fill in closed loop. Explicit custom penetration, orthogonal drag and normal tested. Soil physics still provisional. |
| SW-010 | 02,07 | Verified | Aligned default, clipped cosine, degenerate direction and ill-conditioned solve guards. Geometry accuracy remains under MECH-01/02. |
| SW-011 | 02 | Verified | Flex uses DP.BOOM_LENGTH_OFFICIAL_M and DP.LCA_STROKE_M. Historical STROKE_M unchanged with corrected provenance. |
| SW-012 | 11 | Partial | Pinned BC run, both pressure directions, L26 exact limits, read-only tables and changed-pin bypass. Legacy L22–26 scripts still lack uniform provenance. |
| SW-013 | 02,06 | Verified | History delegates saturation to plant and uses stored payload. with_payload retains empty mass through subsequent changes. |
| CTL-001 | 09 | Verified | Actual mean drive after relief feeds ESO correction in run_move and run_cycle. Saturated hold test compares independent quadrature. |
| CTL-002 | 09 | Verified | Discrete predictor and innovation with repeated pole exp(−wo dt). High-bandwidth and disturbance regressions. No closed-loop stability claim. |
| CTL-003 | 09 | Verified | CycleADRC.reset and dt checks, forwarded by Recorded. Reuse clears observer and command history. |
| CTL-004 | 09 | Partial | No double subtraction, capped spring feedback and vertical leverage guard. B1 estimator still approximates coupling. Reranking withheld. |
| CTL-005 | 09 | Verified | CycleLQR passes dt to gain design, rejects mismatched runner. Non-default gains compared against LQRBoom. |
| CTL-006 | 09 | Partial | Causal backward difference and reset. Preview requires legacy_preview. This remains PD plus inverse-dynamics feedforward, no full computed-torque claim. |
| RL-001 | 04 | Partial | Seeded optional initial boom span tested. Nominal reset stays deterministic until distribution approval. No held-out soil contamination. |
| RL-002 | 04 | Verified | Protocol.reset advances 76 shared holds. 284 decisions per nominal clay cycle, all controlled. Raw CycleEnv retained for physical step checks. |
| RL-003 | 01,04 | Verified | Zero residual and revised PD independently integrate the same gross energy. No credit for negative work or dissipation. |
| RL-004 | 04 | Partial | Candidate authority explicitly spans signed headroom. Review kink, slew policy and feasibility under saturation before freeze. |
| RL-005 | 04,09 | Partial | 16 bounded channels remove oil state, clock and payload. Shared nominal empty-bucket feedforward. Verify sensor availability and improve tracking. |
| RL-006 | 04 | Partial | Runtime SAC settings asserted. CPU two-block fixture checks replay, RNG and identical policy weights. Full-plant resume unproven. Gamma 1 retained pending method decision. |
| RL-007 | 04 | Verified | FlexBoomEnv interprets events in seconds on the control grid. Regression switches at 0.1 s. |
| RL-008 | 06 | Verified | Signed min, max and absolute boom pressure fields. Negative motion regression covers rod peaks. |
| RL-009 | 04,11 | Partial | Lab 16 saves and requires matching replay, Lab 19 retains move metrics and weights. Historical mid-episode RNG and missing observations cannot be recovered. |
