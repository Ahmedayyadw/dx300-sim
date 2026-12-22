# J1 evidence ledger — freeze2

**The baseline passes the sampled pooled-flow screen in every soil. Sand stops below the payload target.** All cycle results are simulated estimates [CHECK]. The Simscape replay checks consistency under prescribed inputs. Machine validation remains pending.

## Frozen configuration

`runs/j1-freeze2-20261220/run.sh` specifies **factor 1.12 on both dig and lift_swing**. Factors 1.0 and 1.35 are sensitivities only. The frozen share invocation uses these options, plus soil and output paths.

```text
--mode dig --factors 1.12 --retime-segments dig lift_swing
--parts 4 --cartesian --strict --eff 0.85 --aux-kw 10
--supply-mode share --diagnose-strict --target-payload-kg 620
--fill-stop predictive --soil-after-stop --post-stop-mode rhs
--exit-phase curl --exit-s auto --handover bumpless
--record-trace runs/j1-freeze2-20261220/traces
```

File names below are relative to the indicated main-checkout directories. **Share** means `runs/j1-freeze2-20261220/` and **flow_prop** means `runs/j1-flowprop-20261220/`. The latter's `run.sh` changes the supply mode and omits traces. Both manifests are complete. The share table uses `summary.csv` from `summarize.py` and the named JSONL rows. Values are rounded after calculation.

## Frozen baseline work and payload

| Share source | Payload kg | Target met | Cycle s | Gross kJ | Net kJ | Gross kJ/t | Post-stop soil kJ | Residual J |
|---|---:|:---:|---:|---:|---:|---:|---:|---:|
| `clay_f1.12.jsonl` | 623.24 | Yes | 19.00 | 409.90 | 134.89 | 657.69 | −22.89 | −21.08 |
| `gravel_f1.12.jsonl` | 620.78 | Yes | 18.95 | 385.42 | 112.93 | 620.87 | −23.66 | −23.15 |
| `sand_f1.12.jsonl` | 618.17 | No | 18.90 | 346.67 | 78.20 | 560.80 | −14.67 | −15.74 |

**Payload.** The predictive rule tests current mass plus half the latest increment and retains current mass. Sand stopped **1.83 kg short** of 620 kg (`predicted_reached=true`, `target_reached=false`). The slower sand sensitivity stopped 5.29 kg short. All frozen rows report zero post-stop change in collected mass. Gross kJ/t uses actual simulated tonnes. Sources are share `summary.csv`, `sand_f1.12.jsonl`, `sand_f1.35.jsonl` and the frozen rows above. See `tools/j1_retime.py` (`stop_dig`, predictive test) and `dx300sim/bucket_soil.py` (`step`).

**Work boundary.** Gross sums positive applied actuator torque × motor speed integrated separately by axis. Net subtracts the positive magnitude of reverse work. Auxiliary load and pump efficiency affect available power and are excluded from gross. Negative work carries no assumed recovery credit. Signed post-stop soil work is already in the balance. Sources are share `energy_report.csv`, the actuator fields in the named rows, `tools/j1_freeze_summary.py` (`row`), `tools/j1_retime.py` (`rates`), `dx300sim/flex8dof.py` (`drive_power`) and `dx300sim/j1_hydraulics.py` (`supply_state`).

## Pooled flow and timing

The OEM flow rating is **2 × 247 L/min** (`docs/parameters/PARAMETER_EVIDENCE_REGISTER.csv`, confirmed `flow` row, DX300LCA brochure p. 12). Pooling gives the model ceiling of **494 L/min**. The same filename in each row identifies a pair of files, one in each directory above. Δ is flow_prop `cycle_s` minus share `cycle_s`. The share time estimate is `share.total_time_lost_s`.

| Paired JSONL file | Share peak L/min | Share excess % | Share estimate s | flow_prop peak L/min | flow_prop cycle s | Δ s |
|---|---:|---:|---:|---:|---:|---:|
| **`clay_f1.12.jsonl`** | 481.35 | 0.00 | 0.000 | 481.35 | 19.00 | 0.00 |
| **`gravel_f1.12.jsonl`** | 489.25 | 0.00 | 0.000 | 489.25 | 18.95 | 0.00 |
| **`sand_f1.12.jsonl`** | 493.17 | 0.00 | 0.000 | 493.01 | 18.90 | 0.00 |
| `clay_f1.0.jsonl` | 518.87 | 5.03 | 0.065 | 493.11 | 17.90 | 0.00 |
| `gravel_f1.0.jsonl` | 523.96 | 6.06 | 0.094 | 493.14 | 17.85 | 0.00 |
| `sand_f1.0.jsonl` | 526.54 | 6.59 | 0.109 | 493.17 | 17.85 | 0.00 |
| `clay_f1.35.jsonl` | 393.36 | 0.00 | 0.000 | 393.36 | 21.05 | 0.00 |
| `gravel_f1.35.jsonl` | 400.21 | 0.00 | 0.000 | 400.21 | 21.00 | 0.00 |
| `sand_f1.35.jsonl` | 403.40 | 0.00 | 0.000 | 403.40 | 20.95 | 0.00 |

- Share at 1.0 completed but failed the pooled screen in every soil. The largest excess was in `lift_swing` (share `summary.csv`). Both slower settings passed. Frozen sand has only **0.83 L/min** headroom (cap less peak in share `sand_f1.12.jsonl`). The provisional bank split can still exceed the individual rating, e.g. sand `peak_bank2_lpm` = 320.28 in that file.
- All flow_prop peaks stayed under the cap and both feasibility flags passed. Use actual peaks and `first_over_494_s` because dispatch bypasses the flow ceiling in this mode. The artificial throttle rules out energy comparisons. Reported cycle durations match throughout, but `cycle_s` counts scheduled control periods. Additional time to reach a tracking tolerance is **pending**. No joint lag is inferred from equal durations.
- Proportional sharing is a LUDV-like idealisation. It cannot establish DX300LCA negative flow control (NFC), valve priority or per-pump feasibility. Share leaves speed unscaled directly, yet a flow overload can reduce positive drive torque inside the dynamics. Only the time penalty is post-processed. See `dx300sim/j1_hydraulics.py` (`dispatch`, `supply_state`, `PROVISIONAL_CONFLUENCE`, `throttle_torque`), `dx300sim/flex8dof.py` (`actuator_torque`, `dyn`) and `tools/j1_retime.py` (`share_time_lost`, `simulate_cycle`).

## Predictive stop, arm reference and exit

**Historical P1 item 4 diagnostic.** With the built-in law, the arm reference reset to the reached pose and its reference speed changed from −0.2232 to 0 rad/s in both soils. The old boom-only blend left an arm torque jump. The samples below are 20 ms either side of the stop, as defined in `runs/j1-stopprobe-20261221/probe.py`. File names are relative to that directory. Flow triples follow boom / arm / bucket order.

| Probe file | Arm reference rad, before → after | Arm command kN·m, before → after | Flow L/min, before → after |
|---|---|---|---|
| `clay_step.json` | −1.3048 → −1.2692 | −257.90 → 78.24 | 0.95 / 233.09 / 201.90 → 16.19 / 50.43 / 88.61 |
| `clay_bumpless.json` | −1.3048 → −1.2692 | −257.90 → 59.87 | 0.95 / 233.09 / 201.90 → 1.60 / 24.40 / 68.82 |
| `gravel_step.json` | −1.2658 → −1.2426 | −160.62 → 95.80 | 4.08 / 242.17 / 198.08 → 0.27 / 86.84 / 56.63 |
| `gravel_bumpless.json` | −1.2658 → −1.2426 | −160.62 → 83.71 | 4.08 / 242.17 / 198.08 → 10.47 / 69.73 / 47.69 |

**Frozen handover.** At a mid-step predictive stop the code saves every dig command before editing the reference. Swing, boom, arm and bucket blend from those commands over 0.20 s, including when an external controller is selected. The logged switch summary shows boom only. The reference still resets. At identical time and state the old arm command jumps of 477.42, 364.86 and 245.00 kN·m for clay, gravel and sand respectively became **zero on every axis** before relief and supply limits. Measured arm travel increased in every soil over the first 0.3 s after stopping. Sources are `runs/j1-armblend-20261221/comparison.md` (paired raw-command tests), the frozen share files above (`handover_s`) and `tools/j1_retime.py` (`blend_idx`, `command`, predictive stop).

**Automatic curl.** In the frozen rows, `curl_exit_end_pose_deg` matches the stop pose for swing, boom and arm. The bucket alone changes its reference endpoint. The code allows boom lift if curl alone misses clearance. Automatic timing bounds planned demand. Actual demand is screened separately. Compare the frozen share JSONL files at `fill_stop_s` with share `traces/clay_f1.12.csv`, `traces/gravel_f1.12.csv` and `traces/sand_f1.12.csv`. See `tools/j1_retime.py` (`curl_exit_pose`, `stop_dig`).

## Soil and numerical balance

- Dig holds Cartesian resistance per contact interval. `fee` interpolates in depth on the nearest 1° rake row. Only post-stop `rhs` uses `resist_smooth` with `fee_linear`, bilinear in depth and rake α inside the table. It smooths direction with `v_eps` = 0.05 m/s and integrates force dotted with tip velocity as a work state. See `dx300sim/bucket_soil.py` and `tools/j1_retime.py` (`solve_post_stop`), plus `post_stop_veps` in the frozen share rows.
- **Earlier Lane S check [CHECK].** At the clay 1.12 stop the lookup difference was **0.35 kN (0.65%)**. Its earlier post-stop path maximum was **0.63 kN (1.38%)**. Source is `docs/j1/limitations.md` at `fe8dd34`, item 2, corroborated by the Lane S acceptance entry in `MASTER_CONTINUATION.md`. This predates the all-joint blend. A fresh paired lookup along the frozen path is **pending**.
- Each frozen share file records one surface crossing. The surface cutoff jumps were 12.65 kN in `clay_f1.12.jsonl`, 25.56 kN in `gravel_f1.12.jsonl` and 9.81 kN in `sand_f1.12.jsonl` (`surface_jump_max_kN`). These describe loss of soil contact, separate from the rake lookup change. The exit timestamp has contact-interval resolution. Re-entry can go unmodelled.
- **Residual depends on the output step.** At factor 1.12 the sampling step was refined from 2.5 to 0.5 and 0.25 ms (`runs/j1-freeze2-20261220/*_f1.12.jsonl`, `runs/j1-residual-frozen-20261222/`). The default-step reproduction there matches freeze2 gravel exactly in gross work and residual (`proof.txt`). The observed order between successive steps lies between 1.67 and 2.16, so the earlier first-order statement (`docs/j1/residual_quadrature_note.md`, factor 1.0, older code) does not describe the frozen cycle. No order is claimed beyond these three points. Gross work moves by about 0.01 % across the steps. See `figures/j1/residual.pdf`.

| Residual J by output step | 2.5 ms | 0.5 ms | 0.25 ms |
|---|---:|---:|---:|
| clay | −21.08 | −1.42 | −0.32 |
| gravel | −23.15 | −1.35 | −0.36 |
| sand | −15.74 | −1.07 | −0.27 |

- **`v_eps` sweep, gravel only.** At factor 1.12 and parts 4, post-stop soil work is −23.646, −23.649, −23.656 and −23.639 kJ at `v_eps` = 0.01, 0.02, 0.05 and 0.1 m/s (`runs/j1-veps-frozen-20261222/`, with 0.05 from freeze2). The spread is 0.017 kJ (0.07 %) and the payload is unchanged. Clay and sand have no sweep on the frozen cycle. See `figures/j1/veps.pdf`.
- **Gravel early dig.** At about 0.19–0.28 s the dig force flips direction: the constant 22.5 kN penetration force follows the tip velocity at near-zero depth (`runs/j1-freeze2-20261220/traces/gravel_f1.12.csv`, |F| 22.50–22.52 kN). Early-dig peaks are therefore not quoted.
- In consistent units the energy balance is signed drive work minus losses and damping plus signed soil work and fixed-state payload storage jumps minus total storage change. These jumps cancel by construction, so the residual tests continuous intervals only and cannot validate capture or dumping physics. See `tools/j1_retime.py` (`mass_j`, `net_j`, `soil_j`, `residual_J`) and `tools/j1_energy.py` (`storage`).

## Simscape replay

Files are under `runs/j1-sims-fixed-20261222/`; `REPORT.md` holds the before and after tables. **The wrench is filtered:** the soil and carried-mass wrench passes through the same 1/(1 + 0.005 s)² filter as the motion, and dig soil rows are read one row later (`tools/j1_sims.py`, commit `4df943b`). The plant torque it is compared with is not filtered. **Swing is excluded** because upper-structure inertia is unset.

| Whole-cycle joint-torque NRMSE | Boom % | Arm % | Bucket % |
|---|---:|---:|---:|
| `clay/parity_torque.csv` | 1.35 | 4.07 | 4.24 |
| `gravel/parity_torque.csv` | 1.21 | 4.87 | 7.27 |
| `sand/parity_torque.csv` | 0.94 | 3.92 | 4.41 |
| `legacy/parity_torque.csv` (old sand, control) | 2.06 | 4.09 | 2.87 |

All boom, arm and bucket torque NRMSE are 10 % or less in every segment; the largest is 9.55 % (gravel bucket, dig) in `segments.csv`. **Bucket travel RMSE still exceeds 2 mm in `curl_exit` and `dump`** in all three soils (2.12–2.48 mm). Compared with the unfiltered replay, bucket torque error rose over the whole cycle in all soils and clay arm error rose too; the cause has not been diagnosed. Design A plant pins and v3 replay pins differ; the estimated arm pin spacing is 2.97 m against a 3.10 m link.

## Controllers and external context

The frozen baseline uses the built-in controller. PD and per-joint LQR share position and velocity feedback with different gain choices on a double-integrator design. Their structural similarity is expected by construction. The comparison applies to swing, boom and arm after a shared dig, with a common bucket loop. Baseline feasibility cannot be transferred to other laws. **PD, LQR and ADRC exceed the pooled flow in all three soils** (share `max_overshoot_pct` 5.7 to 123.4 %, `../dx300-sim-wt-ctrl2/runs/j1-ctrl-primary-20261220/`), so they are not ranked. Whether the comparison stays in J1 is **PENDING** Dr. Gokce's answer. The `j1/ctrl-primary` branch is not merged. See `dx300sim/j1_controllers.py` (`DRIVEN`, `design`, `step`), `tools/j1_retime.py` and `runs/swarm-20261220/K.md`.

The external figures below use different energy boundaries. They provide context only. The verified source entries in `MASTER_CONTINUATION.md` identify the following results.

- Inderelst et al. (2018), p. 195, attribute 54% of attachment and swing energy to the bucket load.
- An et al. (2020), *Methodology of Excavator System Energy Flow-Down*, report 59.8% engine, 17% hydraulic system and 23.2% actuation. Cylinder net work is 7.7% of fuel energy.

Earlier dig-only retiming, held post-stop force, fixed-duration exits, boom-only blends and historical verification cycles are superseded for baseline reporting. Keep the earlier probes solely for their stated diagnostic purposes.
