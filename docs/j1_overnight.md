# J1 overnight execution · 17 December 2026

## Checkpoint 0

- [x] P0. Base 0a47ad5 synchronized with draft 41. Verified 147 recovered files,
  three extra historical rows and original v3 workbook SHA-256 in the audit.
  No active simulation identified. CPU 16 logical, 7.4 GiB available RAM,
  swap nearly full, 40 GiB disk free, NVIDIA driver unavailable. Run serially.
- [x] P1–2. Preserve L27 prototype, test normalized reward, three short SAC
  updates and restoration. AGENTS.md and CLAUDE.md reserve long runs for user.
- [ ] P3–5. Check attachment geometry and stroke feasibility, pump work and
  independent MATLAB cycle quantities.
- [ ] P6–8. L28 requires three converged seeds plus matched pump, pin and
  relief metrics. Audit playback, sensor and energy evidence.
- [ ] P9–11. Regression, claims, review, draft PR and handover.

## L27 protocol fixed before training

Use L24, matched L26 digging, simulated true mass and the original 360 holds
of 0.05 s. Optimize only boom residuals outside digging. Keep the original
reward available via 27_j1_cycle.yaml. On clay normalize squared boom
angle error by squared PD RMS (0.013489639126 rad) and positive drive
work per step by PD mean (507.453666/360 kJ). Reward is minus the sum.
This gives equal total contributions on PD. It is a design preference.
The denominator stays fixed across soils. Report tracking-only and
work-only rescoring on the same traces. The final position, collected mass
and pressure remain separate eligibility checks. No early exit bonus.
Runtime errors abort. End at the fixed task horizon. Measured fuel, pump
work, SOC and safe operating limits are unavailable. No reward for those.
Bound action by PD proportional gain times PD peak error in radians as
a fraction of signed available headroom. This is a conservative design
choice for exploration, not a hardware specification.

SAC seeds 0, 1, 2. Clay training, deterministic clay checks every 10 cycles.
Hold sand and gravel until the fixed final checkpoint. 270 cycles per seed
(97,200 steps near L16's 100k budget). No best-seed selection. Predeclare
a candidate plateau when the last five deterministic clay costs span at
most 2% of their mean, all five finish with matched payload (relative
1e−6), no sampled pressure exceedance and terminal absolute boom error no
larger than PD. The 2% is a protocol assumption, not a workbook criterion.
Report performance separately from plateau. All three must converge before
L28. Smoke runs are excluded regardless of their results.

## P1–2 · d2fd802

The [three pilots](../rl/j1_pilot.csv) completed 360 training transitions
and 360 deterministic clay evaluation steps each. [Time traces](../rl/j1_pilot.pdf).
No holdout inspected. Peak pressure ratio uses transmitted spring torque
divided by its signed relief torque at every 2.5 ms output. It is a
one-sided equivalent pressure check, with no valve dynamics. Zero sampled
violations. All payloads matched. Seeds 0 and 1 missed the terminal PD
screen. None demonstrate convergence. PD reward −720 by construction.
Mean ± sample SD across three evaluations was −722.14 ± 94.51,
0.013459 ± 0.001763 rad and 507.028 ± 0.762 kJ. Tracking-only costs
vary far more than work-only costs. Equal total weighting does not imply
equal gradient scales. The legacy reward includes angular velocity,
which the new objective omits to target position and work directly.
Ablation is offline rescoring, not retraining. No learning curve or moving
average is meaningful with one episode per seed.

Reproduce from the root with the venv active. The first loop is the
pilot. The second is the separate user-launched full experiment.

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
for seed in 0 1 2; do python -m tools.j1_protocol --seed "$seed" || break; done
python -m tools.j1_pilot runs/20261217-02*_j1_protocol_s?
for seed in 0 1 2; do python -m tools.j1_protocol --full --seed "$seed" || break; done
```

Use explicit new run folders for new summaries. For resumption append
`--resume runs/<full-run-id>/episode_0010` to the matching single-seed
full command, substituting the latest block with progress.json. Load
only trusted local checkpoints. Pilot checkpoints cannot enter the full
cohort. Policy, optimizer, entropy, replay buffer and RNG state saved.
Verified first-action equality and buffer length after pilot reload.
Full resumed training equivalence has not been demonstrated.
The pilot took 55–58 s per seed including evaluation. Allow approximately
7–10 CPU hours serial for 810 training plus 87 evaluation episodes,
subject to CPU load and solver variability. Budget about 2 GiB for
checkpoints. SAC uses MLP, Adam learning rate 0.0003, undiscounted finite
horizon, automatic entropy, 100 random initial steps and one gradient
step per step thereafter, batch 256. See [config](../configs/27_j1_protocol.yaml).
162 tests passed after this integration, four Gymnasium warnings.

## P3, P5, P7 · linkage and loaded dump

Run after the earlier [L25 and attached-load exports](j1_followup.md).

```bash
matlab -batch "addpath('matlab/flex8dof'); j1_closure; j1_playback(true)"
python -m tools.j1_closure
python -m tools.j1_energy_movie --aligned
```

[Errors](../rl/j1_closure.csv) · [geometry](../rl/j1_closure.pdf) ·
[frame](../rl/j1_aligned.png). MATLAB reconstructs global pins, solving
the two constant-length constraints for node velocity by projecting it
onto the two connecting rods. The old viewer repositioned C4 without
carrying the linkage mounts. At 360 aligned clay outputs bucket length
RMSE fell from 106.26 mm to 0.000002 mm. Maximum velocity discrepancy
across axes was below 0.002 mm/s. This tests common geometry, not CAD
accuracy. Pin force history remains the original Design A approximation.
Interactive MATLAB now defaults to aligned geometry, with Pause, speed,
view reset and scrubbing. Use j1_playback(false,false) for old geometry.
Batch export, end playback, top and reset callbacks executed successfully.
The GIF in runs/j1_aligned.gif contains 180 samples. No new SLX.

[Dump window](../rl/j1_dump.csv) reuses the attached payload trace for
9.35–12.49 s. L25 holds mass through that phase and removes it at return.
No claim of physical discharge. At unchanged 10%, 2 mm and 0.95 screens,
boom passed, arm failed correlation (0.9412), bucket failed travel
(2.483 mm). The existing lift result is unaffected.

## Recovery after 12135d9

All three seed folders already held model, replay, progress and evaluation.
No full runs launched. Recovered the completed 38,202-row fixed-mass
2.5 ms run. The linear input response predicted the bucket mismatch within
0.000008 mm RMS at 5 ms. Halving the stage constant reduced travel error
to 1.242 mm but worsened arm correlation to 0.725 and bucket force NRMSE
to 22.91%. Test interpolation separately at both settings, keeping all
10 ms knots, solver maximum step and one-second lead. Do not pick a
different filter by axis or compare a shifted series.

### Recovery geometry and control checks

All 1,801 sand commands match the pressure, timing, swing and v3
assembly-relative cylinder export within CSV rounding. Independent body
frame checks cover every clay sample. Both viewers preserve the 12 pin
and tip locations to floating-point precision on shared q. The older
MATLAB state integration and the independent sand mechanism are separate
checks. The mechanism uses v3 pivots rather than the viewer's L25 mount
vectors. Compare dense 2.5 ms again with MaxStep reduced independently
from 0.5 to 0.25 ms. Keep all original screens.

## Resume from 4408c13

- P3, P5, P7. Completed viewer geometry regression and unshifted
  four-case interpolation and filter study. Refined the dense 2.5 ms
  configuration. Initial refinement exited 143 without a CSV. Retried
  with one computational thread. All six paired checks still pass.
- P4, P6, P8. No calibrated pump data, three converged L27 seeds,
  independent pickup forces or measured energy and fault data. Hold L28
  and machine-level claims. No changes to journal scope.
- P9–11. [Handover and commands](j1_recovery.md) include the workbook,
  controller comparison, current completion matrix and external needs.
  Keep draft 41 open. Original 10 ms failures remain committed.
