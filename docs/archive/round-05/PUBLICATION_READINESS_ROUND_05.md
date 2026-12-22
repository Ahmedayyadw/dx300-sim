# Publication Readiness Assessment — Round 5

Date: 18 December 2026 · Target SHA: `72bae72` · Verification branch: `verify/round-05`

## Verdict: **NOT AUTHORIZED FOR SUBMISSION (HOLD)**

Round 4 resolved `D2`, `D3` (crash), `D4` (in `j1_retime`), `D9`, and `D10`, elevating **numerical/software readiness** substantially. However, **submission remains blocked** for two distinct reasons:
1. **Real-machine / Track B (validated digital twin)**: **BLOCKED** — zero DX300LCA experimental telemetry (`EXT-1..EXT-8`), `L23` reach/depth fails, `1,080 kg` cylinders omitted, synthetic diesel map, and `239–1419 kg` soil-fill model-form spread.
2. **Simulation-only / Track A (numerical benchmark & modeling-pitfalls paper)**: **NEAR-READY, BUT STILL ON HOLD** pending:
   - Fixing `R5-NEW-01` (`integrate_chamber` `rtol=1e-9` discontinuity crash & `max_step=inf` pulse skipping).
   - Merging verified DOIs/page numbers from `audits/scientific_evidence_consolidation/VERIFIED_SCIENTIFIC_REFERENCES.bib` into `paper/refs.bib`.
   - Replacing the obsolete Nov 2026 1-DOF `paper/` draft.
   - Executing L26/L27 on the flow-feasible retimed cycle (`f_dig = 1.50`) with matched payload and resolved ADRC anti-windup.
   - Obtaining a fresh zero-overlap independent reviewer sign-off and advisor `DEC-1..7` approval (`EXT-8`).
