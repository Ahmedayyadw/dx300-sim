# Roadmap

Target: J1 journal paper (IJASTECH, Q3 first; Q1 later), push by end of Dec 2026, advisor Dr. Can Gökçe.
Then papers for the Okan conferences (CAVC 2027, 2–4 Jun; ICVES 2027, deadline 18 Mar 2027).
Thesis digital twin: full arm (this repo) → electromechanical system and powertrain → electrical system and batteries.

## Next

1. Keep [PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) in draft until
   engineering validation is reviewed. Obtain explicit approval before merging.
2. Resolve unshifted [moving-arm timing](docs/moving_arm.md) and repeat on
   independent trajectories with and without startup hold. Then test payload and soil.
3. Verify the geometry, pressure units and full actuator/observer signal paths.
   Plan instrumented tests for a common clock, force and energy balance.
4. Extend [Lab 28](docs/soil_sensitivity.md) to measured soil and tooth penetration.
   Check contact convergence beyond the high-strength corner before structural use.
5. **Hydra configs for Labs 22–26** so they follow the reproducibility rules (no change to results).
6. **Close [CHECK] items** once the DX300 dealer data arrives (cylinder closed lengths, bucket width/mass,
   arm/bucket pins); rerun L21–L26 with one closed-length value everywhere.
7. **J1 writing support:** Ahmed writes sections 2.1–2.5 from the plan; review each subsection.

## Later

- Full-arm benchmark (arm/bucket moves, not boom only) and robustness to model error for all controllers.
- Shared-pump flow model (arm/bucket/swing), relief valve in the oil model (3D-2).
- P2: hydraulic circuit and energy recovery (measure losses before assigning any recovered energy).
- MPC baseline (CasADi), fault models and detector (Stage 4).
- CI workflow running `pytest -q` on pushes.
