# J1 overnight execution · 17 December 2026

## Checkpoint 0

- [x] P0. Base 0a47ad5 synchronized with draft 41. Verified 147 recovered files,
  three extra historical rows and original v3 workbook SHA-256 in the audit.
  No active simulation identified. CPU 16 logical, 7.4 GiB available RAM,
  swap nearly full, 40 GiB disk free, NVIDIA driver unavailable. Run serially.
- [ ] P1–2. Preserve L27 prototype, test normalized reward, three short SAC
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
