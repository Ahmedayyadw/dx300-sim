# Independent verification package

**Pending independent review.** The comparison anchor is `70163d6b0795e60c3447e6c9f85862e2fd86018e`. Record the new revision alongside it and the original `199421d` audit target. Use separate clean checkouts with environment-specific dependencies and fresh outputs. Leave other agents' worktrees intact. No training or 100-move campaign.

From each applicable checkout root with a prepared Python environment, retain stdout, exit status and input digests. The verification script requires a root .venv and allocates a new directory under runs. Analyses at older revisions may require different commands. Mark missing assets explicitly.

```bash
git rev-parse HEAD
git status --short
git diff --stat 199421d HEAD
source .venv/bin/activate
python -c 'import dx300sim.flex8dof as f; print(f.__file__)'
python -m pytest -qs tests/test_j1_energy_audit.py
tools/j1_verify_local.sh full
tools/j1_verify_local.sh bdf
python -m pytest -qs tests/test_j1_{moments,p0,relief}.py
python -m pytest -qs tests/test_j1_{contact_hold,retime,diesel_baseline}.py
python -m tools.j1_retime --mode dig --factors 1.0 1.35 --cartesian --strict --eff 0.85 --aux-kw 10.0
python -m tools.j1_diesel_baseline --mode dig --factor 1.35 --cartesian --power-channel bank_kw --strict
```

1. Independently sum rigid and actuator kinetic energy, gravity and elastic potential. Subtract work from constant holding torque. Verify peak drift below 0.001 J in each documented undamped case. Repeat with hard clipping as a distinct nonconservative characterization. Quantify any unexplained residual.
2. Reconstruct signed port displacement, chamber-side demand and positive shaft work on accepted outputs. Preserve both input limits at hold boundaries. At the anchor, clay demand first exceeded the 494 L/min assumption at 0.975 s on both grids. Peak demand was about 611.46 L/min and positive drive peaked near 104.44 kW in digging. Identify supply routing assumptions and distinguish solver trial exceptions. For the revised contact model check the [reported](../j1_corrections.md) 0.900 s crossing, 600.981 L/min peak and 0.803081 L unmet volume. Independently vary the hold rate.
3. Recompute gross work, before and after losses, avoiding cancellation between branches. Include external soil work, damping, payload jumps and storage. For any clipped or regulated case compare telemetry against torque actually used by dynamics. Challenge the later audit claims separately with exact initial states and code versions.
4. Check named-column reach reconstruction and stroke limits. Compare actual signed levers and assembly zero in MATLAB against Python over representative poses. The single assembly-pose test cannot replace coupled Fluids or contact tests.
5. Verify no future reference access, consistent command intervals, applied observer input and signed pressure records. Confirm shared digging holds remain outside policy replay. Reproduce an independent checkpoint continuation test and document RNG, floating-point and hardware limits.
6. Independently inspect diagnostic split membership before preprocessing. Reject any claim based only on in-sample scores or disconnected waveforms. Assess unseen healthy conditions before accepting fault identification.

Return per-test code revision, equations, fixtures, settings, deviation, outcome and unresolved assumption. Distinguish reproduced discrepancies, verified corrections, inconclusive cases and unavailable evidence. Have the mathematical reviewer independently check stiffness derivatives, signs, clipping work and identifiability. Independent review and advisor scope decisions remain separate gates.
