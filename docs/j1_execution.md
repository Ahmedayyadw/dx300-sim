# J1 execution record • 16 December 2026

## P0 — Resumed checkout

At eac7c48 GitHub showed +564,771 / −93 vs master. The earlier +607,704
count could not be reproduced. Git numstat attributes 364,983 additions to
STEP geometry and 185,561 to CSV data. The 3D tree has 427 repeated blob
occurrences beyond first copies, including parallel base and adapted project
resources. Content identity alone does not establish that project references
are redundant. No cleanup or model replacement. All 147 archived blobs
reverified. Historical local-only log rows remain outside the PR.

## FIX-2 — Paired check met, hardware setting unresolved

The Doosan DX300LCA shop manual 950106-00075E (serial 5001+, local
Dx300.pdf) SP000031 p.12 lists swing cracking at 275 kgf/cm².
Using standard gravity, 1 kgf/cm² = 0.980665 bar, hence 269.682875 bar,
rounded to 269.7. SP001751 p.26 gives 270–280 bar under locked conditions.
275 bar is the historical model value and the midpoint of that interval.
SP001751 p.12 describes 285 kgf/cm² (279.49 bar) in the surge discussion.
The manual does not prove distinct hardware stages. The [SLR variant sheet](https://la.develon-ce.com/emerging/download/equipment/special-applications/super-long-reach/en_super-long-reach_DX300LCA-SLR.pdf#page=2)
corroborates the unit only. Retain both cases until serial-specific confirmation.

Run from root with the venv active. Use a separate checkout for regeneration.

```bash
matlab -batch "addpath('matlab/flex8dof'); j1_fix2"
python -m tools.j1_checks
```

[MATLAB](../rl/j1_fix2_matlab.csv) 17aa78c and [Python](../rl/j1_fix2.csv)
83e528a use DC4 speeds, accelerations scaled by speed squared, 50 ms boom
updates and 10 ms output. ode15s and Radau use relative 1e-6 and absolute
1e-8 tolerances. The wrapper substitutes the setting in memory and matches
MATLAB's 1.60 m placeholder to the current 1.802 m config including inertia,
damping and gains. Full-grid work includes intervals crossing phase boundaries.
23.85 s is the rounded integration horizon for the 23.86 s reference.

No clipping at 0.5× or 1×. Both nominal peaks are 212.271 bar. At 1.5×
lowering the setting increases peak swing error from 6.484° to 7.068°,
command clipping from 6.645 to 6.795 s and positive drive work from 554.701
to 554.927 kJ. Reconstructed absolute load peaks fall from 284.633 to
280.780 bar, still over the limits for 1.92 and 2.07 s. Durations use
trapezoidal integration of indicators. Torque saturation precedes compliant
storage and cannot clamp its transmitted load. Maximum cross-code peak
difference is below 0.001 bar. This supports numerical consistency only.
No baseline pressure change.

## CHK-1 — Equation check partial

Run `python -m tools.j1_wedge` (edf97c2). [54 cases](../rl/j1_chk1.csv)
span three project soils, depths 0.05, 0.15, 0.30 m and six rakes.
Resolving the blade and failure-plane resultants in two directions gives
the same P as the scalar FEE within 1.5e−11 N. A first test used the wrong
vertical blade sign (361.55 vs 21.92 kN with surcharge). Using the force
on the wedge, positive upwards for rake + friction below 90°, fixed the
independent check. The baseline code is unchanged. Wedge length is
d(cot a + cot b), weight is half length × depth × width × specific weight.
The 400-angle grid over 5–85° differs by at most 0.109 N from bounded
continuous minimization on that domain. Positive reaction alone cannot
establish physical validity. The adhesion coefficient factor reaches −2.604
at low rake. Investigate before extrapolating to shallow cuts.

[Abdolmohammadi et al., Eqs. 1–5](https://arxiv.org/html/2506.22579v1)
support Nc and Na (3–4). Their weight and surcharge terms (2,5) use
different geometry. They minimize Nγ. [Singh, Eq. 4 and discussion](https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/singh_sanjiv_1995_2/singh_sanjiv_1995_2.pdf#page=3)
also describes that criterion. [McKyes and Ali 1977](https://www.sciencedirect.com/science/article/pii/0022489877900015)
discuss draft minimization for narrow blades. These are distinct contexts.
Holding project geometry fixed, minimizing Nγ instead of total P increases
clay force by up to 280.265 N (10°, 0.30 m). No independent change for
cohesionless presets. This comparison isolates the objective only.
McKyes 1985 book and [Blouin et al. 2001](https://doi.org/10.1061/(ASCE)0893-1321(2001)14:3(102))
full equation numbers remain unverified. Zotero lookup failed and the
publisher abstract cannot close CHK-1. Do not replace the soil law.
