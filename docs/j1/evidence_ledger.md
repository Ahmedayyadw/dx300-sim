# J1 evidence ledger

State of 20 Dec 2026. No J1 reference cycle is frozen yet.

## How to read this

Status:

- **verified**: checked against a stated source or test, and not a result that depends on the choice of cycle.
- **preliminary**: cycle not frozen. Every cycle result (energy, mass, flow, residual, timing) must be re-run on the frozen cycle.
- **superseded**: replaced by a later result or found invalid. Do not cite.

Sources:

- "MC 19 Dec" / "MC 20 Dec": checkpoints in `MASTER_CONTINUATION.md` (local, not tracked).
- `runs/...`: local run folders in the main checkout (`runs/` is ignored by git).
- Commits marked (branch) are not yet merged into `codex/j1-corrections`.

## Baseline and verification

| Claim | Value | Source | Status |
|---|---|---|---|
| `tools.j1_verify` clay zero-residual cycle: drive work, payload | 432.655340 kJ, 629.468599 kg | `runs/j1-freeze-20261219/suite.log`; MC 17-20 Dec | preliminary |
| Same cycle: RMS error, residual | 0.034841 rad, -22.369 J | `CLAUDE_HANDOVER.md` section 2 | preliminary |
| `j1_verify` does not exercise `simulate_cycle`; a golden test covers it | golden values taken at 60b07ca | df033bb (j1/controllers); MC 20 Dec | verified |
| Full test suite at 60b07ca | 348 passed | `runs/suite-60b07ca.log` | verified |

## Supply flow

| Claim | Value | Source | Status |
|---|---|---|---|
| Pooled pump flow cap, 2 x 247 L/min | 494 L/min | `docs/parameters/PARAMETER_EVIDENCE_REGISTER.csv`, per MC 20 Dec (brochure p. 12) | verified |
| All diagnosed strict failures bind on flow, not shaft power | 0.01-0.5 % over cap at first failing sample; shaft 1-73 % of 137 kW | c7ffb7f; `runs/j1-diag-20261219`; MC 19 Dec | preliminary |
| Contact-entry overshoot is "0.5 %" | first failing sample only; true peak 24 % (next rows) | MC 19 Dec | superseded |
| Clay, dig factor 1.0, share mode: peak demand, overshoot, open-loop time penalty | 612.6 L/min, 24.0 %, 0.097 s | 3ca9719; `runs/j1-share-20261219/clay10.jsonl` | preliminary |
| Gravel, factor 1.6, share mode: overshoot | 1.44 %, 501.1 L/min | `runs/j1-share-20261219/gravel16.jsonl` | preliminary |
| Clay dig_1.35 retiming passes strict pooled supply | 476.72 L/min, 19.25 s (481.46 L/min at 12.5 ms) | cdbb42c; `runs/j1-retime-20261217`, `-20261219`; MC | preliminary |
| Bucket-only pump P2 peaks stay below 247 L/min | 212.3 (clay), 193.2 (sand), 188.4 (clay, fill stop) | MC 19 Dec | preliminary |
| P2 total with the 50/50 boom/arm split | 292-336 L/min; split is provisional | MC 19 Dec | preliminary |

## Fill stop

| Claim | Value | Source | Status |
|---|---|---|---|
| Overshoot of the boundary fill stop is control-step granularity | one 50 ms step adds 56-71 kg; stop ramp and post-stop segments add none | 3d6e4e9 (j1/fill-stop) | preliminary |
| Predictive fill stop, 620 kg target, parts 4: payload | sand 626.3, gravel 623.5, clay 622.4 kg | 3d6e4e9; MC 20 Dec (no run file found) | preliminary |
| Clay cannot reach 640 kg | max 636.6 kg; refs 635.2-636.8 kg | MC 20 Dec; `runs/j1-ref-20261220/clay*.jsonl` | preliminary |
| `target_reached` now means measured payload only; `predicted_reached` added | code fix | e4fbd25 (j1/fill-stop) | verified |

## Post-stop soil force

| Claim | Value | Source | Status |
|---|---|---|---|
| Held (`zoh`) soil force chatters after the fill stop; tip velocity about ±1-2 m/s | relay limit cycle | MC 19 Dec; b8a5748 | verified |
| `zoh` post-stop soil work injects energy (gravel, parts 1) | +13.7 kJ | MC 20 Dec | preliminary |
| `zoh` sand freeze run is invalid: residual, post-stop work | -79 to -123 J, -12.7 to -13.4 kJ | `runs/j1-freeze-20261219/sand.jsonl` | superseded |
| `rhs` post-stop soil work is dissipative, short test case | -10.1 kJ | 60b07ca; MC 20 Dec | preliminary |
| `rhs` post-stop soil work, gravel sweep | -20.92 to -21.48 kJ | `runs/j1-veps-20261220` | preliminary |
| `v_eps` convergence | at most 0.55 % per step; 0.05 m/s is 0.34-0.43 % from the finest; 0.1 m/s about 1 % | `runs/j1-veps-20261220`; MC 20 Dec | preliminary |
| Halving `rtol` (gravel, parts 4, `v_eps` 0.02) | -21.095 kJ both | same folder | preliminary |
| Soil work closes: residual minus reference residual | -3.3 to +3.9 J (gravel) | same folder, `summarize.py` | preliminary |
| `v_eps` 0.005 fails on gravel parts 1 (solver step size) | 1 of 14 jobs | `gravel_p1_v0.005_rtol1e-6.jsonl` | preliminary |
| Sand has no convergence sweep; one run only | -13.94 kJ at `v_eps` 0.02 | `sand_p4_v0.02_rtol1e-6.jsonl` | preliminary |
| Soil force jumps at the soil surface | gravel about 25.7 kN, sand 10.05 kN, 1 crossing per run | `runs/j1-veps-20261220` | preliminary |

## Energy residual

| Claim | Value | Source | Status |
|---|---|---|---|
| Residual is first-order sampling quadrature of net hydraulic work (order measured on gravel only) | gravel -73.70 J at 2.5 ms to -3.54 J at 0.125 ms | 453997b / 2b6cd7e, `docs/j1/residual_quadrature_note.md` | preliminary |
| Sand and clay reference residual at 2.5 and 0.5 ms | sand -126.79 to -18.02 J; clay -22.33 to -1.44 J | same note | preliminary |
| Residual relative to gross work | below 1e-3 (max 3.7e-4) | same note | preliminary |
| 17 Dec explanation of -22.369 J as O(dt^2) quadrature | 16.61 to 0.19 J from 2.5 to 0.25 ms (dig case) | MC 17 Dec | superseded |

## curl_exit flow spike

| Claim | Value | Source | Status |
|---|---|---|---|
| Spike is the boom controller handover at the fill stop, not exit timing | boom torque 19.5 to 216 kN m; gravel boom 480 + arm 110 + bucket 114 L/min at +2 ms | MC 20 Dec | preliminary |
| Reference runs (no post-stop soil), gravel curl_exit peak | 696 / 723 / 729 L/min at factors 1.0 / 1.35 / 1.6; overshoot 41-48 % | `runs/j1-ref-20261220/gravel*.jsonl` | preliminary |
| Curl exit is bucket-only in every saved run, with numeric `exit_s` and with `auto`; the boom is raised only if the curl leaves the tip below 0.3 m clearance | end clearance 0.63-0.68 m | 3353bfe, 493b94c; `runs/j1-*` result files | preliminary |
| Flow-bounded `--exit-s auto` bounds planned motion only | planned 290 L/min, about 2.5 s | 493b94c; MC 20 Dec | preliminary |
| Bumpless handover, gravel: overshoot | 42.4 % to 6.0 % (703.5 to 523.6 L/min, still above cap) | `runs/j1-handover-20261220`; code **uncommitted** in the main checkout | preliminary |
| Bumpless handover, sand: overshoot with bumpless | 6.4 % (525.5 L/min); no step-mode result to compare | same folder (`sand_step.log` is empty) | preliminary |

## Flow-limited check (`flow_prop`)

Source for this table: 4f3c503 (j1/flow-limited) and `../dx300-sim-wt-flow/runs/j1-flowlim-20261220/summary.md`.

| Claim | Value | Status |
|---|---|---|
| Clay 1.0, peak demand share to `flow_prop` | 612.6 to 493.5 L/min | preliminary |
| Clay 1.0, closed-loop time cost of saturation | arm lag 0.002 s, bucket 0.000 s, payload 630.9 kg in both | preliminary |
| Clay 1.0, gross work and throttle | 432.14 vs 542.31 kJ; throttle 113.51 kJ is a non-physical artefact | preliminary |
| Gravel 1.6 | 501.1 to 493.0 L/min, lag 0, throttle 0.01 kJ, 412.75 kJ in both | preliminary |

## Simscape cross-check and arm pins

| Claim | Value | Source | Status |
|---|---|---|---|
| Joint-torque NRMSE, boom / arm / bucket, **old sand cycle**, swing excluded | 2.19 / 5.35 / 4.15 % (pass, screen 10 %) | 8009642 (j1/simscape), `docs/j1/simscape_trace_spec.md` | preliminary |
| Swing torque not comparable (Simscape upper-structure inertia not set) | NRMSE 69 %, r = 0.998 | same | preliminary |
| Plant arm/bucket linkage pins (Design A, estimated) disagree with link length | 2.970 m vs 3.10 m | 8009642, `docs/j1/arm_pin_distance_note.md` | verified |
| v3 pins change the bucket moment arm only slightly | v3/A = 0.992-1.002; arm cylinder unchanged; pin-force effect not run | same note | verified |
