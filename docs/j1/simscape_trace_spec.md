# Simscape cross-check: trace format

One CSV per simulated cycle, read by `tools/j1_sims.py`. It is the only input from the Python plant.

## Columns

One row per output sample. SI units. Header names are exact.

| Column | Unit | Meaning |
|---|---|---|
| `t_s` | s | Time. Starts at 0, strictly increasing (drop duplicate samples at hold boundaries). |
| `q_swing_rad`, `q_boom_rad`, `q_arm_rad`, `q_bucket_rad` | rad | Link angles, `x[0:4]`. Boom from horizontal, arm relative to boom, bucket relative to arm. |
| `qd_swing_rad_s`, `qd_boom_rad_s`, `qd_arm_rad_s`, `qd_bucket_rad_s` | rad/s | Link velocities, `x[4:8]`. |
| `tau_swing_Nm`, `tau_boom_Nm`, `tau_arm_Nm`, `tau_bucket_Nm` | N m | Torque on the links, `flex8dof.spring_torque(q, qd, th, thd, p)`. Not the actuator command. |
| `soil_Fr_N`, `soil_Fz_N` | N | Soil force on the bucket, radial (outward) and up, without soil weight. 0 when there is none. |
| `tip_r_m`, `tip_z_m` | m | Point where that force acts, at the instant the force was evaluated. |
| `piv_r_m`, `piv_z_m` | m | Bucket pivot at the same instant. |
| `payload_kg` | kg | Mass carried in the bucket: collected soil while digging, payload afterwards, 0 when empty. |
| `segment` | text | Reference segment name (`dig`, `curl_exit`, `lift_swing`, `dump`, `swing_back`, ...). |

Optional: `F_boom_N` (boom pair), `F_arm_N`, `F_bucket_N`, the Python cylinder forces, positive when pushing.
With them `compare` also writes the cylinder-force table.

## Rules

1. Force and lever belong together. If the plant holds the soil force over a control step, repeat the held
   force, `tip` and `piv` on every row of the step. If it evaluates the force inside the ODE
   (`post_stop_mode="rhs"`), write the values at the row's own state.
2. The sampling must resolve the accelerations. The exporter differentiates the positions twice
   (as `tools/j1_inertia.py`), so use 10 ms or finer. `qd_*` is recorded but not used for this.
3. `payload_kg` is not the plant's empty-bucket mass (1120 kg), which Simscape already carries.

## What the exporter assumes

- Link lengths, masses and centres of mass are the current ones (arm 3.10 m, bucket 1.802 m).
- The carried mass is at the bucket centre of mass with inertia m L^2/12.
- Simscape has the v3 pins. Joint torque = Simscape cylinder force x v3 moment arm, boom force doubled.
- The assembly seed assumes the first sample is the Lab 24 dig start (boom -5, arm -60, bucket 0 deg).
  For another start pose set `startDeg = [boom arm bucket]` before `j1_sims_replay`.
  This option has not been run.

## Run

The plant writes this format: `python -m tools.j1_retime ... --record-trace DIR` saves `DIR/{soil}_f{factor}.csv`
for every factor (`simulate_cycle(record_trace=True)` returns the same columns under `trace["simscape"]`;
`tools.j1_retime.write_trace_csv` writes them). The first row is t = 0; the repeated sample at each
hold boundary is dropped. With `--post-stop-mode rhs` the soil force, tip and pivot are evaluated at each
row's own state. A held force (dig, zoh) repeats the force, tip and pivot of the step start on every
row of that step. `payload_kg` is the collected soil. `tau_*_Nm` is `spring_torque`, not the command.

```bash
python -m tools.j1_sims legacy --out runs/sims          # old sand cycle; later the plant writes trace.csv
python -m tools.j1_sims export --trace runs/sims/trace.csv --out runs/sims
matlab -batch "set(groot,'defaultFigureVisible','off'); prj=openProject(fullfile(pwd,'matlab','excavator3d','dx300_excavator','Excavator_Simscape.prj')); j1_sims_replay; bdclose('all'); close(prj)"
python -m tools.j1_sims compare --trace runs/sims/trace.csv --log runs/sims/sim_log.csv --out runs/sims
```

Other file names: set `cmdCsv`, `wrenchCsv`, `logName` in MATLAB before `j1_sims_replay`.

## Check on the old sand cycle (20 Dec 2026)

`legacy` trace, MATLAB R2026b, committed `Excavator_Motion.slx`. NRMSE in percent.

| Run | Boom | Arm | Bucket |
|---|---:|---:|---:|
| Recorded, `rl/j1_inertia_parity.csv` (force) | 2.31 | 5.32 | 3.76 |
| New replay, old command file (force) | 2.31 | 5.32 | 3.76 |
| New replay, exported commands (force) | 2.30 | 5.31 | 3.75 |
| New replay, exported commands (joint torque) | 2.19 | 5.35 | 4.15 |

The 0.01 point shift comes from the command file: the old one is rounded to 0.001 mm, the exported one is not.
All three axes pass the existing screens (NRMSE <= 10 %, travel RMSE <= 2 mm, r >= 0.95) on joint torque.

Swing torque is reported but not comparable: 69 % NRMSE with r = 0.998. The plant's upper-structure inertia
(`I1 = 6.0e4 kg m^2`) is not set in the Simscape chassis. `passed = False` on that row is expected.
