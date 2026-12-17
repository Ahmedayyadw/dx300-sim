# Remaining External Evidence Blockers — Round 5 (WP07)

Date: 18 December 2026 · Integrated with `audits/scientific_evidence_consolidation/` (15 deliverables)

| Blocker | Priority | Prevented Acceptances / Claims | Exact Missing Evidence |
|---|---|---|---|
| **EXT-1** | P0 | Mechanical acceptance, L23 reach/depth, `mouth_sweep` opening normal, publication | DX300LCA 5001+ serial plate, surveyed pin coordinates, closed lengths, end stops, bucket width (`1.334–1.442 m`) & CAD opening profile |
| **EXT-2** | P0 | Dual-bank hydraulic acceptance, pump efficiency, controller energy | Kawasaki `K5V140DT` suffix (`-9N01` vs `-9N07-V`), P-Q/EPPR & efficiency maps, MCV schematic (`SP001752`) & partial boom confluence |
| **EXT-3** | P1 | Coupled pressure-state/cavitation/relief acceptance, `Vh_boom` (`0.003–0.012 m³`) | Relief cracking/reseat/full-flow P-Q curves (`269.7–279.5 bar`), anti-cavitation check valves, measured hose volume & aerated $\beta$ |
| **EXT-4** | P0 | Diesel fuel-consumption claims, hybrid comparison/EMS, battery sizing | `DE08TIS` 2D BSFC map, full-load net torque curve (`146–151 kW`, `86–90 kgf·m`), idle rate, governor droop, `J_eng`, auxiliary duty |
| **EXT-5** | P1 | Mass/inertia parity, swing torque/ratio (`129.29` vs `133.38`), `TIP-1` | Weighed link masses, `1,080 kg` cylinder barrel/rod splits, principal CAD inertia tensors, swing pinion/ring tooth counts |
| **EXT-6** | P1 | Soil model selection (`239–1419 kg`), fault detection, experimental validation | Primary McKyes/Blouin concordance, site shear-box/triaxial tests, synchronized quarry telemetry (`6–8P + 4 IMUs`), weighbridge payload, labeled faults |
| **EXT-7** | P1 | Coupled 3D Simscape Fluids parity, replacing `Excavator_Init_Params.m` defaults | Active Simscape Fluids license (`license probe = 0`) + DX300LCA parameter overlay (`525 cc`, `ig=270`, `1450/1500/1000 mm`) |
| **EXT-8** | P0 | Full L27 training, L28 benchmarking, manuscript submission | Signed Ahmed Ayyad & Dr. Can Gökçe decisions `DEC-1..7` (venue, Track A vs B, cycle policy, L27 protocol, P1 cohort) |

### Note on Parallel Evidence Consolidation Deliverables (`audits/scientific_evidence_consolidation/`)
All 15 deliverables were located and reviewed. **One factual inversion was caught in `ENGINEERING_EVIDENCE_HANDOVER.md:13`**: it states `mouth_sweep fill mode: 659.48 kg vs 239.09 kg vertical_gate`, whereas the actual code outputs are **`mouth_sweep = 239.09 kg`** and **`vertical_gate = 659.48 kg`**. Also note `VERIFIED_SCIENTIFIC_REFERENCES.bib` provides corrected page numbers (`Reece1964`, `Blouin2001`, `Spong1987`, `Gao2003`) that should be merged into `paper/refs.bib` during J1 drafting.
