# Handover • 16 December 2026

[PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) from
`feat/b1-lqr-adrc` to `master` is a **draft**. Keep it a draft pending engineering
review. Merging requires explicit approval.

## Local state

The initial Linux checkout was at 3a21eb8 with tracked edits and untracked files,
including MATLAB diagnostics, a J1 draft, run log, Lab 25 results and a different
motion CSV. The fetched branch was at 2e016e5. Work proceeded in an isolated clone
of the feature branch. Do not overwrite the original edits with a pull or overwrite
the new results with the older run log. Reconcile by run ID and review duplicate
motion filenames individually. Use a clean checkout for reproductions.

## Evidence

- Python 3.12.3, 117 tests passed with four Gymnasium observation-bound warnings.
  No training, new B1 evaluations or changes to Labs 01–14.
- [Engineering review](docs/engineering_review.md) covers signed relief, controllers,
  geometry, reactions and energy. Lab 22 now subtracts external torque for actuator
  demand. The clay arm ratio is 0.590. Discard earlier overload claims in drafts.
- [Lab 28](docs/soil_sensitivity.md) has 42 grid/reference runs and four refinements.
  Both runlog entries are clean. Recreate the PDF via `python tools/soil_figure.py`.
- [3D-4](docs/moving_arm.md) ran locally in MATLAB R2026b Update 3. The original
  replay matched the archived CSV. Assembly targets correct the initial pose.
  Only offline preview with settling passes all screens. The checker returns 1
  on the unresolved unshifted result even after writing the plots and metrics.

## Next engineering work

1. Separate startup, filter delay and mechanical residuals on an independent
   trajectory. Keep the failed unshifted baseline. Check the actual motion before
   extending to payload, swing and soil.
2. Confirm geometry and pressure units with dealer drawings. Collect synchronized
   force, motion, flow and soil observations as specified in the review.
3. Review the B1 estimator’s uncapped torque reconstruction and ADRC saturation
   handling before changing any benchmark. Preserve historical CSVs.
4. Use [ROADMAP.md](ROADMAP.md) for remaining paper and model work.
