# DX300 Digital Twin — Baseline Version History

| Version / Milestone | Branch | Exact SHA | Date | Key Changes | Test Suite | Physical Status |
|---|---|---|---|---|---|---|
| **Base J1 anchor** | `feat/b1-lqr-adrc` | `199421d` | 16 Dec 2026 | LC-5 geometry isolated, LCA envelope & travel guards | 180 passed | Unvalidated |
| **Codex J1 corrections** | `codex/j1-corrections` | `52872ea` | 17 Dec 2026 | Conservative elastic gradient, cubic splines, face adhesion, `j1_screen`, `j1_engine`, `j1_relief`, `j1_leak`, `j1_contact_hold` | 278 passed (0 warn) | Unvalidated |
| **Takeover checkpoint** | `codex/j1-corrections` | `92a2186` | 17 Dec 2026 | Opt-in `cartesian_tip_force`, `pump_demand`, `j1_retime` (`dig_1.35` clay pass), `j1_diesel_baseline` surrogate, `−22.37 J` residual diagnosed | 288 passed (0 warn) | Unvalidated |
| **Round 3 Audit** | `verify/round-03` | `88c6291` | 17 Dec 2026 | Adversarial `D1–D10` audit (caught `gravel` abort & `−912.6 kJ` diesel clamp); `C01–C22` scorecard; **HOLD** | 7 passed, 5 xfailed (R3) | Unvalidated |
| **Round 4 Closure (`v0.5-rc1`)** | `feat/round-04-closure` | `72bae72` | 18 Dec 2026 | `integrate_chamber`, dynamic swing `k[0]`, opt-in `Vh_boom`, diesel boundary stop (`−0.002 J`), `sticky_soft_clay` fix, `fill_mode`, `f_dig=1.50` 3-soil pooled pass, exact sign quadrature, citation cleanup | 297 passed (0 warn) | Unvalidated |
| **Round 5 Acceptance** | `verify/round-05` | `424d173` | 18 Dec 2026 | Reproduced 297 tests & R4 headlines; caught `R5-NEW-01a/b/c`; proved `PARTIAL_CONF [0.35,0.65]` dual-bank compliance; **CONDITIONALLY ACCEPTED** | 297 passed + 6p/3xf (R5) | Blocked (`EXT-1..8`) |
| **Round 6 Frozen (`v0.6-rc1`)** | `feat/round-06-controller-bench` | `421c90c` | 18 Dec 2026 | `R5-NEW-01b/c` fixed (`7e29ac5`, `974f99d`), `PARTIAL_CONFLUENCE_ROUTING`, `CyclePID`, 40-case PD/PID/LQR/ADRC benchmark (`36/36` noiseless pass; noise fails) | 303p/1f → **19/19** after `974f99d` | Blocked (`EXT-1..8`) |
| **Evidence Archive** | `evidence/audits-and-consolidation` | `325ea4e` | 18 Dec 2026 | 43 audit/evidence files (`1.2 MB`) preserved separately from code | N/A | N/A |
