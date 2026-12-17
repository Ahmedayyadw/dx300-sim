# Engineering Evidence Handover & Thesis Hub Integration (`ENGINEERING_EVIDENCE_HANDOVER.md`)

**From:** Chief Scientific Evidence & Research Integrity Auditor (WP01–WP10)  
**To:** Engineering Implementation Takeover Agent (`feat/round-04-closure` @ `72bae72` / `codex/j1-corrections` @ `92a2186`) & Ahmed Ayyad  
**Date:** 18 December 2026  
**Isolation Guarantee:** Zero edits made to `codex/j1-corrections`, `feat/round-04-closure`, `verify/round-03`, or any production simulation code.

---

## 1. Coordination With Round 4 Implementation (`feat/round-04-closure` @ `72bae72`)

We audited the Round 4 implementation agent's 8 commits (`a70e179..72bae72`; `297 passed`, `GATE_A–GATE_G` software `PASS`, physical `BLOCKED`/`HOLD_SUBMISSION`) against our Round 3 / WP01–WP08 findings:
- **Verified Closures on `feat/round-04-closure` (`a70e179..72bae72`):** `D1` (`a70e179` `strict=False` trial-state handling + `integrate_chamber()` in `j1_relief.py`), `D2`/`D6`/`D8` (`522e6a2` dynamic swing `k[0]` recomputation + `Vh_swing=0.002 m³` + opt-in `Vh_boom`), `D3` (`d0b320f` adhesion-inclusive admissibility in `soil.py` + `mouth_sweep` fill mode: `239.09 kg` vs `659.48 kg` `vertical_gate` at `f=1.45`), `D4`/`D5`/`D7` (`6aab233` exact sign-crossing quadrature + `swing_priority` routing + pooled-feasible `f_dig=1.50` across all 3 soils with `gravel=488.61 L/min`), `D9` (`538412f` clean diesel speed-boundary termination: residual `< 1.0 J` vs `-912.6 kJ`), and `D10` (`7283d4e` purging 12 unrelated V2X/morphine BibTeX entries, Zotero paths, and `zenodo.13134110`).
- **Remaining Action Items for Implementation After Round 4 Merge Review:**
  1. **Per-Bank Hydraulic Routing (`D7` / `EXT-2`):** While `f_dig = 1.50` (`19.80 s`) closes strict pooled supply across all 3 soils (`488.61 L/min <= 494`), per-bank `B2 <= 247 L/min` during `lift_swing` still depends on OEM MCV confluence/priority logic (`EXT-2`); do not assert per-bank OEM parity until verified against `SP001752`.
  2. **Simscape Non-DX300 Defaults (`C05`, `C12`, `C13`):** Replace `Excavator_Init_Params.m` MathWorks defaults (`maxPumpDisp=525` on **line 152**, `swingGearRatio=270` on **line 117**, `swingDisp=180` on **line 118**, strokes `1450/1500/1000` on **lines 51, 74, 97**, `fcnPRV=400` on **line 145**) with verified DX300LCA values; keep gated on `EXT-7` Fluids license for rerun.
  3. **Verify `paper/refs.bib` Against [VERIFIED_SCIENTIFIC_REFERENCES.bib](VERIFIED_SCIENTIFIC_REFERENCES.bib):** Merge our verified DOIs/pages (especially corrected `Reece1964` pp. `16–22`, `Blouin2001` pp. `102–111`, `Spong1987` pp. `310–318`, `Gao2003` pp. `4989–4996`, verified `ISO 19014-1/-5:2026`, and `EN 50742:2026`) when drafting J1.
  4. **L26/L27 Protocol & Global UQ (`G7–G9`):** Keep full L27 training on **HARD HOLD** until `DEC-1..7` are signed, ADRC `c_flow` anti-windup & empty-dig margins (`W06-02/03`) are resolved, and `mouth_sweep` + `f_dig=1.50` flow-feasible retiming are frozen into `configs/27_j1_protocol_v2.yaml`.

---

## 2. Parameter Actionability Classification for the Implementation Agent

### A. Parameters SAFE TO IMPLEMENT Directly (`OEM Verified E1`)
- `L1 = 6.245 m`, `L2 = 3.100 m`, `bucket_cap = 1.27 m³` (`MECH-01,02,05`)
- `m_boom = 2,330 kg` (preferred over Scribd `2,250 kg`), `m_arm = 1,050 kg` (`MECH-07,08`)
- Cylinders: boom `2×(140/95×1440 mm)`, arm `150/105×1755 mm`, bucket `140/90×1150 mm` (`MECH-16` — **fix Simscape!**)
- Main/boost/pilot relief: `323.61945 / 343.23275 / 39.2266 bar` (`330/350/40 kgf/cm²`, `HYD-05,04`)
- Pooled pump ceiling `494.0 L/min` (`2 × 247 L/min`), pilot pump `15 cm³/rev` (`28.5 L/min`, `1.86 kW` hyd, `HYD-03,04`)
- Swing motor `194.5 cm³/rev`, rated swing speed `9.9 rpm`, brochure max torque `101.63 kN·m` (`SWG-01,04,05`)
- Engine `DE08TIS` (`8.071 L`), rated net ceiling `147.0 kW @ 1,900 rpm`, `843.37 N·m @ 1,300 rpm`, rated anchor `224.34 g/kWh` (`ENG-01..04`)

### B. Parameters Requiring SENSITIVITY ANALYSIS (`Provisional / Contradicted`)
- Main pump displacement `[131.0, 140.0] cm³/rev` & pump efficiency $\eta_p \in [0.78, 0.90]$ (`C03`, `HYD-02,07`)
- Swing relief `[269.683, 279.490] bar` (`C04`, `HYD-06`) & swing ratio `[129.293, 133.377]` (`C05`, `SWG-03`)
- Oil bulk modulus $\beta \in [0.7, 1.5]\text{ GPa}$ (`HYD-09`) & dual-boom dead volume `Vh_boom ∈ [0.003, 0.012] m³` (`C14`, `HYD-10`)
- Bucket radius `L3 ∈ [1.60, 1.91] m` (`C09`), cutting width `w ∈ [1.334, 1.442] m` (`C15`), empty bucket mass `[1,090, 1,120] kg` (`C07`), boom mass `[2,250, 2,335] kg` (`C06`)
- Link CoMs `±15%`, link inertias `±25%`, upper-structure `I1 ∈ [45,000, 80,000] kg·m²` (`C11`, `MECH-13..15`)
- Engine peak torque `[843.4, 882.6] N·m` (`C02`), idle fuel `[0.45, 0.90] g/s`, auxiliary load `[0, 15] kW`, surrogate BSFC brackets (`optimistic / nominal / conservative`, `ENG-03..06`)

### C. Parameters Requiring ALTERNATIVE MODEL CONFIGURATIONS (Opt-In Flags)
- **Front cylinder mass ledger (`C17`, `MECH-10`):** Opt-in `+1,080 kg` (`2×260 + 340 + 220 kg`) split barrel/rod configuration alongside legacy `0 kg` front-cylinder configuration.
- **Dual-bank MCV routing (`HYD-08`):** Compare `ind_kw`, `PROVISIONAL_CONFLUENCE` (`bucket -> P2`), `50/50` bucket confluence, and `swing_priority` side-by-side.
- **Bucket fill mode (`C18`, `SOIL-02`):** Compare `mouth_sweep` (Round 4 `d0b320f`) vs `v_z <= 0` (`17bdd87`) until weighbridge calibration (`EXT-6`).

### D. Parameters BLOCKED by Missing External Evidence (`Do NOT Fabricate!`)
- **DX300LCA Pin Coordinates, Closed Lengths & Boom Foot (`C08`, `EXT-1`):** Retain Design A strictly as an uncalibrated surrogate until Phase A parked metrology.
- **Exact Kawasaki Regulator Suffix (`-9N01` vs `-9N07-V`) & Continuous P-Q / EPPR Map (`C19`, `EXT-2`):** Requires physical pump plate + `SP001752` / bench P-Q.
- **Verified 2D `DE08TIS` BSFC Surface (`EXT-4`):** Never claim synthetic brackets as OEM fuel burn.
- **Hybrid Selection (`C21`) & Quarry FDD Deployment (`C22`, `EXT-6`):** Strictly deferred until conventional baseline closes and Tier-1/2 field instrumentation (`6–8P + 4 IMUs`) is executed.

---

## 3. Existing Google Drive Thesis Hub Integration Map (Section 15)

All 15 deliverables are stored locally under `audits/scientific_evidence_consolidation/` (zero duplicate folders created) and mapped cleanly to the **existing** Google Drive Thesis Hub folder IDs (`1lmubIzCuzmjBDH97V8BK3aF2onJnaNHT`) while preserving all original `Gemini Research/` source documents untouched:

| Deliverable File (`audits/scientific_evidence_consolidation/`) | Existing Thesis Hub Target Folder | Verified Drive Folder ID |
|---|---|---|
| `ENGINEERING_EVIDENCE_HANDOVER.md` | `00 — Project Management` | `1o661Ocw1CoveEDPgZC-nkO5nDxI1xmLj` |
| `OEM_SPECIFICATION_VERIFICATION_MATRIX.csv` | `02 — Manufacturer Documentation` | `1lvqY6wUmHvEdTF1T8fNL6nTm-rpMH_WX` |
| `HYDRAULIC_PUMP_EVIDENCE_REPORT.md` | `02 — Manufacturer Documentation` | `1lvqY6wUmHvEdTF1T8fNL6nTm-rpMH_WX` |
| `SWING_DRIVETRAIN_EVIDENCE_REPORT.md` | `02 — Manufacturer Documentation` | `1lvqY6wUmHvEdTF1T8fNL6nTm-rpMH_WX` |
| `MECHANICAL_GEOMETRY_EVIDENCE_REPORT.md` | `02 — Manufacturer Documentation` | `1lvqY6wUmHvEdTF1T8fNL6nTm-rpMH_WX` |
| `DIESEL_ENGINE_EVIDENCE_REPORT.md` | `02 — Manufacturer Documentation` | `1lvqY6wUmHvEdTF1T8fNL6nTm-rpMH_WX` |
| `VERIFIED_SCIENTIFIC_REFERENCES.bib` | `03 — Scientific Literature` | `10TisUxA87U7VdcPpzww83azCFX-RU-gx` |
| `SCIENTIFIC_CITATION_AUDIT.csv` | `03 — Scientific Literature` | `10TisUxA87U7VdcPpzww83azCFX-RU-gx` |
| `TARGETED_EXTERNAL_RESEARCH_REQUESTS.md` | `03 — Scientific Literature` | `10TisUxA87U7VdcPpzww83azCFX-RU-gx` |
| `MASTER_PARAMETER_EVIDENCE_DATABASE.csv` | `05 — Independent Audits` | `1hyuz-5Bs894JiKt9W9b-4xwyNYVkU69-` |
| `PARAMETER_CONFLICT_RESOLUTION_REPORT.md` | `05 — Independent Audits` | `1hyuz-5Bs894JiKt9W9b-4xwyNYVkU69-` |
| `HYBRID_ARCHITECTURE_COMPARISON.md` | `05 — Independent Audits` | `1hyuz-5Bs894JiKt9W9b-4xwyNYVkU69-` |
| `FAULT_OBSERVABILITY_MATRIX.csv` | `06 — Experimental Validation` | `1AuXXGzC4Oz5w3aqXgIPLiDYdWMI5Frcw` |
| `INSTRUMENTATION_REQUIREMENTS.md` | `06 — Experimental Validation` | `1AuXXGzC4Oz5w3aqXgIPLiDYdWMI5Frcw` |
| `EXPERIMENTAL_VALIDATION_MASTER_PLAN.md` | `06 — Experimental Validation` | `1AuXXGzC4Oz5w3aqXgIPLiDYdWMI5Frcw` |
