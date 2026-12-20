# J1 model limitations

State of 20 Dec 2026. No J1 reference cycle is frozen yet, so every cycle number below is **preliminary**.
Sources and status of each number: `docs/j1/evidence_ledger.md`.

1. **Payload is frozen after the fill stop.** The bucket neither gains nor spills soil afterwards. Evidence: b8a5748 (frozen fill); `post_stop_payload_change_kg = 0` in `runs/j1-freeze-20261219/sand.jsonl`.
2. **Post-stop soil force is smoothed and simplified.** The `rhs` mode smooths the force direction with `v_eps` = 0.05 m/s. The surface is fixed at the dig-start tip height. The force does not scale with depth, so it jumps at the surface (about 25.7 kN gravel, 10.05 kN sand, preliminary). `zoh` remains the code default and is non-physical after the stop. Evidence: 60b07ca; `runs/j1-veps-20261220`.
3. **The `v_eps` convergence check is partial.** The sweep covers gravel; sand has one run. `v_eps` = 0.005 failed on gravel parts 1. Evidence: `runs/j1-veps-20261220`.
4. **The curl exit is bucket-only in every saved run.** Numeric `--exit-s` and `--exit-s auto` differ only in duration and share one exit pose: the bucket curls, then the boom is raised only if the tip is still below the 0.3 m clearance. Saved runs end 0.63-0.68 m above the surface (preliminary), so the boom was not raised. Arm and swing hold. Tip clearance is tested on the reference pose. Evidence: 3353bfe, 493b94c (`curl_exit_pose` in `tools/j1_retime.py`); `runs/j1-ref-20261220`, `runs/j1-handover-20261220`.
5. **The boom control law switches at the fill stop.** The step switch releases the oil spring and causes a flow spike (gravel overshoot 42.4 %, preliminary). The bumpless blend reduces it to 6.0 % but is uncommitted, and the peak is still above the cap. Evidence: `runs/j1-handover-20261220`; MC 20 Dec.
6. **Supply sharing is proportional (LUDV-like), not the machine's negative flow control.** No arm or bucket priority is modelled, and none is documented for this machine. A flow-feasible frozen cycle would make the sharing law irrelevant; that cycle does not exist yet. Evidence: 3ca9719, 4f3c503; MC 20 Dec.
7. **Share mode does not slow the motion.** Flows are scaled and the time penalty is computed after the run. Energy and payload belong to the unscaled motion. Evidence: 3ca9719; MC 19 Dec.
8. **`flow_prop` throttle energy is non-physical.** Clay 1.0 books 113.51 kJ of throttle loss (542.31 vs 432.14 kJ gross, preliminary). Use `flow_prop` for timing and feasibility only. Evidence: `runs/j1-flowlim-20261220/summary.md` in the flow worktree.
9. **No per-pump split, arm regeneration or valve orifices.** The cap is pooled. Per-pump figures are a separate diagnostic that assumes a provisional 50/50 boom/arm split. Evidence: 4f3c503; MC 19 Dec.
10. **The energy residual is first-order sampling quadrature.** At the 2.5 ms output step it reaches -126.79 J (below 1e-3 of gross work, preliminary). The order was measured on gravel only. Evidence: `docs/j1/residual_quadrature_note.md`.
11. **Arm and bucket linkage pins are estimated (Design A).** They give 2.970 m against a 3.10 m link. v3 pins exist in the Simscape replay; in Python they are to be opt-in. Pin forces and reach that depend on these pins are not measured values. Evidence: `docs/j1/arm_pin_distance_note.md`; ca5ca32.
12. **Swing is outside the Simscape cross-check.** The Simscape upper-structure inertia is not set (swing NRMSE 69 %, preliminary). Evidence: `docs/j1/simscape_trace_spec.md`.
13. **The Simscape cross-check is not independent in its loads, and uses the old sand cycle.** Motion, soil force and payload come from the Python trace. It compares joint torques, not cylinder forces (2.19 / 5.35 / 4.15 %, preliminary). Evidence: `docs/j1/simscape_trace_spec.md`.
14. **Single machine, no measured data.** One DX300LCA model; no machine measurements validate it. Dealer data on cylinder lengths, pins and routing is pending. Evidence: `CLAUDE_HANDOVER.md` section 1; MC 19 Dec.
15. **Energy is hydraulic work, not fuel.** Fuel, engine map and valve or regulator losses are deferred to J2. The provisional diesel coupler uses a synthetic surrogate map, not OEM data. Evidence: MC 19 Dec (J1/J2 scope); 3384457.
16. **The soil cases do not yet share one payload.** Clay does not reach 640 kg (max 636.6 kg, preliminary). A 620 kg predictive stop is on an unmerged branch. Evidence: 3d6e4e9; `runs/j1-ref-20261220`.

"MC" means the local checkpoint log `MASTER_CONTINUATION.md`. `runs/` folders are local and ignored by git.
