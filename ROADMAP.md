# Roadmap

## 16 Dec 2026 engineering review

[PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) is a draft. Hold merge for engineering review and explicit approval. Lab 28 adds a paired-period soil grid. Moving-arm force agreement remains open.

Target: J1 journal paper (IJASTECH, Q3 first; Q1 later), push by end of Dec 2026, advisor Dr. Can Gökçe.
Then papers for the Okan conferences (CAVC 2027, 2–4 Jun; ICVES 2027, deadline 18 Mar 2027).
Thesis digital twin: full arm (this repo) → electromechanical system and powertrain → electrical system and batteries.

## Next (priority order)

1. **Review and merge `feat/b1-lqr-adrc` into `master`** (needs Ahmed's approval; open a PR first).
2. **README update for B1 and Labs 22–27** (key numbers from the committed CSVs, figures that exist).
3. **3D-4: arm-in-motion cross-check in Simscape** (MATLAB, Ahmed's laptop; Claude Code or MATLAB MCP).
4. **Soil sensitivity sweep** over c and φ (J1 limits #1–2), short runs; Hydra config + runlog.
5. **Hydra configs for Labs 22–26** so they follow the reproducibility rules (no change to results).
6. **Close [CHECK] items** once the DX300 dealer data arrives (cylinder closed lengths, bucket width/mass,
   arm/bucket pins); rerun L21–L26 with one closed-length value everywhere.
7. **J1 writing support:** Ahmed writes sections 2.1–2.5 from the plan; review each subsection.

## Later

- Full-arm benchmark (arm/bucket moves, not boom only) and robustness to model error for all controllers.
- Shared-pump flow model (arm/bucket/swing), relief valve in the oil model (3D-2).
- P2: hydraulic circuit and energy recovery (≈ 280–290 kJ recoverable per cycle).
- MPC baseline (CasADi), fault models and detector (Stage 4).
- CI workflow running `pytest -q` on pushes.
