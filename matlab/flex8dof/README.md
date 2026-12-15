# DX300 flexible-joint model (4 joints, 8 DOF)

Put this folder on the MATLAB path (or `cd` into it) and run the scripts in order.

| Script | Option | What you should see (checked in Python) |
|---|---|---|
| run_01_boom2dof.m | 1. Boom only, 2 DOF | boom 30 → 35 deg, about 7.1 Hz ripple |
| run_02_flex8dof.m | 2. Full 8 DOF | swing 10 deg, boom 35 deg, spring twist up to about 0.9 deg |
| run_03_rigid_vs_flex.m | 3. Rigid vs flexible | tip differs by up to about 10 cm during the move |
| run_04_modes.m | 4. Natural frequencies | about 1.5 / 3.0 / 5.9 / 25 Hz |

Shared files: dx300_params.m, kin.m, Mmat.m, Gvec.m, hvec.m, dyn_flex.m, dyn_rigid.m.

## Things to discuss with Can
- Boom alone is ~7 Hz, but in the full model it is ~3 Hz, because the boom spring carries the arm and bucket too.
- The modes are almost flat vs pose because k is fixed at mid-stroke. Upgrade: k(q) from V_A(q), V_B(q) using the pin geometry.
- Values marked (PH) in dx300_params.m are placeholders.

## Parameter update (Dec 2026, official DX300LCA data)
| Value | Old (PH) | New | Source |
|---|---|---|---|
| Boom length | 6.25 m | 6.245 m | DX300LCA brochure (LCA-BR) |
| Arm mass | 1200 kg | 1050 kg | DX300LC shop manual SP000015 p.14 (same front) |
| Bucket mass | 1100 kg | 1120 kg | repo source S5 p.21; DX300LC lift chart says 1091 kg -> VERIFY |
| Boom cylinders | 2 x 140x95x1450 | 2 x 140x95x1440 | LCA-BR "Hydraulic Cylinders" (1450 is the -5/-7 value) |
| Arm cylinder | 150x105x1600 (PH) | 150x105x1755 | LCA-BR |
| Bucket cylinder | 135x95x1100 (PH) | 140x90x1150 | LCA-BR |
| Swing motor | 150 cc/rev (PH) | 194.5 cc/rev | DX300LCA shop manual SP000031 |
| Swing total ratio | 150 (PH) | 129.3 (DERIVED: 1280 rpm / 9.9 rpm) | SP002028 gearbox 21.968 x ring/pinion ~5.9 |

Still (PH): bucket length, all centres of mass, boom-foot pin (r0, z0), cylinder moment arms,
upper-structure inertia I1, dead volumes, actuator inertia/friction. No official source exists:
measure or estimate and label ESTIMATED.

Natural frequencies (check_modes_python.py, arm -80 deg, bucket -60 deg):
- Old set: 1.5-1.8 / 3.0 / 5.9 / 25.3 Hz (matches run_04)
- New set: 1.7-2.0 / 3.1 / 5.8 / 27.1 Hz

## Option 5 - Simscape Multibody (on the laptop)
1. Open your dx300_excavator copy and save it as dx300_excavator_flex.
2. Between each cylinder and its link, add a Translational Spring + Translational Damper (Simscape Foundation) in series with the cylinder rod; set k_lin from dx300_params (before multiplying by arm^2).
3. Swing: add a Rotational Spring + Damper between the swing motor shaft and the upper structure.
4. Run the Lift test and compare the boom angle with run_02_flex8dof.m.

## Option 6 - thesis link (later)
Use the spring twist / oscillation as signals for fault detection (Stage 4) and as an extra cost for the SAC vs PID comparison.

## Phase 2 (Dec 2026): pose-dependent boom stiffness
- New `kvec.m`: k_boom(q2) from the boom pins (B, C, drawing-based, ESTIMATED) and the 1.440 m stroke.
  `dyn_flex.m`, `run_04_modes.m` and the equilibrium `p.th0` now use it. Swing, arm and bucket springs stay fixed (mid-stroke) until their pins are known.
- Boom range from the stroke: -47.1 to 59.3 deg (repo end-stops with 1.450 m: -47.13 to 60.44 deg).
- k_boom: 1.29e8 N m/rad at -40 deg -> 4.56e7 at 50 deg; moment arm 0.68-0.89 m.
- Modes (arm -80, bucket -60): 2.3/4.3/6.4/27.2 Hz at boom -40 deg -> 1.9/2.9/5.7/27.1 Hz at 50 deg.
- Open: closed length 2.010 m is unconfirmed (PH); arm/bucket/swing pins not known.

## Step 3 (Dec 2026): forces and reactions (`forces.m`, `run_06_forces.m`)
- Outputs: joint torques, cylinder forces, chamber pressures (+ head / - rod side, other side at 0),
  swing motor pressure, and joint resultant forces at boom foot, boom-arm and arm-bucket
  (everything outboard of the joint; pin vs cylinder split needs the arm/bucket pins).
- Static check (t = 0): boom-foot vertical resultant 44.15 kN = front weight 44.15 kN (exact).
  Boom cylinders 259.9 kN / 84.4 bar, arm 39.8 kN / 22.5 bar, bucket -5.3 kN.
- Dynamic peaks with the run_02 step inputs: boom 422 bar, swing motor 1875 bar, boom-foot
  resultant 176 kN. These are ABOVE the reliefs (330 / 275 bar): the step references are far
  faster than the real machine and the model has no pressure limit yet.
- Next: realistic references (ramps at the official speeds, e.g. boom up 3.9 s, swing 9.9 rpm)
  and torque/pressure saturation at the relief.

## Step 4 (Dec 2026): realistic commands + relief limits (`run_07_realistic.m`)
- Commands are ramps at the DX300 top speeds: boom 106.4 deg / 3.9 s = 27.3 deg/s (DERIVED from the
  shop-manual boom-up time), swing 9.9 rpm = 59.4 deg/s (DX300LCA brochure).
- Drive torques are clipped at the reliefs (`relief_limits.m`): 330 bar cylinders, 275 bar swing.
  Swing limit 110.1 kN m; x 0.913 efficiency = 100.5 kN m vs the official max swing torque
  10,363 kgf m = 101.6 kN m (1 % apart) -> independent check of motor size and derived ratio.
- Python check (check_realistic_python.py): boom 250 bar max (was 422), arm 77 bar, bucket 3 bar,
  swing motor 293 bar (was 1875), boom-foot resultant 106 kN max (was 176). Final boom 35.01 deg, swing 10.00 deg.
- Open: swing pressure 293 bar is 6 % above the 275 bar relief, because the limit acts on the drive
  torque, not on the oil-spring torque. A pressure-based relief model belongs to the hydraulic layer (P2).

## Step 6 (Dec 2026): feasible commands, no overshoot (`trapref.m`, `run_08_feasible.m`)
- Each command is a trapezoidal profile: speed limit as in step 4 AND an acceleration limit
  a_max = 0.7 x (relief torque - gravity torque) / (M_jj + J_jj) at the start pose
  -> swing 21.4 deg/s^2, boom 177.7 deg/s^2 (swing depends on I1, still (PH)).
- Python check (check_feasible_python.py): swing overshoot 0.01 deg (was 2.5 deg), swing motor
  -220 .. 204 bar (inside 275), boom -133 .. 225 bar (inside 330), boom-foot resultant 96 kN max.
  The reliefs are never reached, so the motion is set by the command, not by saturation.

## Step 7a (Dec 2026): fast model
- `gen_fastdyn.py` (needs sympy) derives M(q), G(q) and the Coriolis/centrifugal vector h(q, qd) in
  closed form and writes `dx300sim/flex8dof_dyn.py` and a closed-form `hvec.m` (the old finite-difference
  version is kept as `hvec_numeric.m`).
- `dx300sim/flex8dof.py`: the whole model in Python (params, kvec, relief limits, trapref, dyn).
- Tests: `tests/test_flex8dof_dyn.py` (M, G, h equal the verified numerical model at 50 random states;
  Coriolis power identity) and `tests/test_flex8dof_fast.py` (step-6 run reproduces MATLAB:
  swing max 10.01, boom max 35.31, final 10.00 / 35.01 deg).
- Speed: h 352 -> 7.6 us per call; the 6 s step-6 run takes 0.6 s (was about 3.5 min).

## Step 5 (Dec 2026): arm and bucket cylinder geometry (Python model, flag `p['arm_bucket_pins']`)
- Pins from the Simscape model dx300_excavator, Design A: boom pins are the DX300 values, the arm and
  bucket pins are the MathWorks defaults -> ESTIMATED (arm 2.970 m there vs 3.10 m official).
- Arm cylinder: length and moment arm from the B2-B3-C1 triangle; bucket cylinder: through the four-bar
  linkage C3-E1-D1-C4 (circle intersection). Closed lengths unknown: Design-A pose = mid-stroke (PH).
- Moment arms at q0: arm -1.03 m (placeholder was 0.70), bucket -0.50 m (placeholder 0.50); the minus
  sign means that extending the cylinder lowers the joint angle, and the relief limits now pick head/rod
  side by that sign.
- Effect (q0): k_arm 1.79e7 -> 3.76e7 N m/rad, arm-related mode 5.75 -> 7.99 Hz; on 6 unseen PD moves
  (full bucket) arm oscillation 0.97 -> 0.81 deg, worst bucket-tip error 7.7 -> 6.5 cm.
- Off by default so Labs 15-17 stay reproducible; MATLAB mirror not done yet.

## Step 5 in MATLAB + defaults (Dec 10)
- `arm_cyl.m`, `bucket_cyl.m` (four-bar), `cyl_arms.m`; `kvec.m`, `relief_limits.m` (signed arms) and
  `forces.m` use them; `dx300_params.m` turns the full geometry ON (`p.arm_bucket_pins = true`).
- Check: `run_09_fullgeom.m` prints moment arms, stiffness, natural frequencies and relief limits at q0,
  with the Python values in its header.
- Python: full geometry is the default model too (lookup tables, same numbers as the exact linkage).
  Pin reaction forces (main pins vs cylinder pins vs linkage): `dx300sim/flex8dof_pins.py`.

## Lab 21 in MATLAB: full working cycle with all forces (Dec 14)
- `run_10_cycle.m`: dig -> lift -> swing to truck -> dump -> swing back (23.9 s, full bucket from the
  lift to the dump, no soil forces). Prints peak pressures and pin forces per phase next to the Python
  results (header) and plots angles + tip height, pressures, pin and cylinder forces.
- New helpers: `cycle_ref.m`, `cycle_eval.m` (waypoint paths), `cycle_tau.m` (controller),
  `pin_geom.m`, `pin_positions.m`, `pin_forces.m` (pin forces, Lesson 11), `boom_losses.m`,
  `with_payload.m`, `phase_lines.m`.
- `dyn_flex.m`: optional `p.tau_fn` (custom controller) and `p.boom_losses`; `forces.m` also returns
  `f.acc`. Both optional, the earlier scripts give the same numbers.
- Checked in GNU Octave 2026-12-14: start-pose pin forces = Python (A1 218.8, boom cylinders 259.9,
  B3 36.7, C4 15.0 kN); cycle pressures and energy identical to Python, pin-force peaks within
  0.1-3 kN (Python samples the pins every 2nd step); `run_09_fullgeom.m` = Python.
- `run_11_cycle_3d.m`: 3D animation of the Lab 21 cycle (uses the run_10_cycle workspace): machine
  from the pin geometry, swing rotation, cylinders coloured by pressure, live phase / pressure / pin A1
  force in the title; `make_video = true` writes lab21_cycle_3d.avi. Body boxes and truck are for
  orientation only. Frames checked in Octave (qt toolkit) 2026-12-14. Helper: `draw_box.m`.

## Force atlas: design checks of the front attachment (Dec 14)
`run_12_force_atlas.m` runs everything; each part also runs alone. All checked in GNU Octave against
Python (identical numbers) before release.
- DC1 `run_12a_fbd.m`: free-body diagrams of boom, arm, bucket at rest and at the worst cycle instant
  (sum of forces on every link 0.000 kN). Helpers `link_loads.m`, `fbd_plot.m`, `sgtitle_compat.m`.
- DC2 `run_12b_decomposition.m`: every cylinder force over the cycle = gravity + inertia +
  centrifugal/Coriolis (exact to 1.8e-14).
- DC3 `run_12c_load_cases.m` (static, ~10 s): LC1 bucket digging force 159 kN vs DX300LCA ISO 188 kN
  (0.85: estimated bucket linkage, dead point at q4 = 29 deg); LC2 arm digging force 122 kN vs DX300LC-5
  ISO 129.5 kN (0.94); LC3 digging pin loads (B3 ~690 kN, C4 ~390 kN, link ~380 kN = 4-8x the working
  cycle: digging sets the design load of B3, C4 and the linkage); LC4 hydraulic lift capacity grid;
  LC5 static workspace map; LC6 payload limit 2.5x full at the dump pose; LC7 swing side loads;
  LC8 boom cylinder at relief: A1 up to 979 kN = 1.9x the cycle peak; LC9 sensitivity (Lab 18).
  Helpers `static_pins_ext.m` (outside force on the bucket), `point_jac.m`, `state_with_tau.m`.
- DC4 `run_12d_speed.m`: cycle at 0.5x / 1x / 1.5x; at 1.5x the swing reaches relief and the machine
  falls 17 deg behind (about 24 s per cycle is near this machine's limit without soil).
  `run_10_cycle.m` takes an optional `speed_factor` (default 1, unchanged results).
- Relief: the brochure gives 330 / 350 kgf/cm2 = 323.6 / 343.2 bar; DC3 uses these. The dynamic
  model still uses 330 bar (2 % high) - limitation to fix in the parameters.
- Limits: no soil model in the cycle (DC3 uses static soil forces at the tip), tipping and the upper
  structure are not modelled, arm/bucket pins estimated (MathWorks defaults), bucket mass 1120 kg.
