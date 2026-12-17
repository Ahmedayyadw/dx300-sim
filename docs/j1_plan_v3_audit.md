# J1 Labs Plan v3 • Evidence audit, 16 December 2026

## 17 December evidence update after 04aaec6

[Methods, workbook and results](j1_evidence.md) · [Missing data in priority order](j1_missing.csv). This update supersedes the rows below for these tasks. Dependencies in the original plan are preserved.

| Task | State | Evidence and remaining dependency |
|---|---|---|
| FIX-2 | Partial | LCA cracking and locked test distinguished. Verify installed valve conditions. |
| L23 / EXT-1 | Failed range screen / open | L21 and DC-1 inform the comparison. A/B/C miss 2%. Need machine ID, pivots, bucket, closed lengths and independent force test. |
| L25 / L26 | Partial | Existing mechanical checks stand. Hydraulic demo cannot stand in for loaded digging energy. Verify paired pump and soil inputs. |
| L27 | Pilot only | Depends on L25. Confirm the plant before researcher training. No new runs. |
| L28 | Blocked | L26 plus three converged L27 seeds and common pressure, work and pin metrics. |
| 3D-1 / 3D-2 | Partial | Pin sheet audited. Full power and mode limits screened. Obtain drawings and measured P-Q maps. |
| 3D-3 / 3D-4 | Partial | L25 and independent soil loads required. Refined fixed-load screens pass. Original failures retained. |
| 3D viewer | Partial | 5403 common poses agree in both viewers. Physical mount validation open. |

## Earlier audit

[17 December recovery report](j1_recovery.md) · The updated matrix covers L23–28 and the 3D track. Original rows below are preserved as dated evidence.

Source **J1 Labs Plan v3 (merged, target to decide) - 15 Dec 2026.xlsx**,
sheet `Untitled`, rows 2–40 in order. SHA-256
`4a79457c826f997ec2f812022094116b6c0ee27615f6c0f5f67f4a7d40cc886a`.
Excel stores A2 as 1 December 2026. W-2 and SUB refer to this decision as
**DEC-1**. The workbook is unchanged. This audit compares the synchronized
feature branch at `d7c34ed` plus the [motion investigation](moving_arm.md).
Recovered local artifacts are identified separately.

## Subsequent results

The table below preserves the initial audit at eac7c48. For current status
use the [execution record](j1_execution.md) and [roadmap](../ROADMAP.md).
FIX-2 ran in both codes. CHK-1 has an independent force check and an open
citation requirement. L25 met the mechanical energy criterion. Lift ran.
The additional constant-mass CAD lift passed on the matching window. Independent digging remains open. The [matched L26 subset](../rl/j1_l26.csv) had no sampled pressure violations.
Use transmitted torque for the link observer. See the [17 December update](j1_morning.md) for B1, R1, L23 geometry failures, CT-1, L27 parity and L28 blockers. The separate [3D-2 run](../rl/j1_fluids.csv)
tested pressure overrides but failed the power comparison. The initial
status rows below remain historical.

## Position at initial audit

**L24 meets the simulated timing target. L25 is the first open acceptance check
on the L24 → L25 → L26/L27 → L28 path.** There is no independent demonstration
of the required 1% energy balance. Some L26 results already exist. Repository
“27” is a digging-mode variation in L26. Repository “28” is a
[soil sensitivity study](soil_sensitivity.md). Neither supplies full-cycle SAC
or the five-controller benchmark. The 3D track has an active 3D-4 diagnostic
with earlier commissioning checks still open.

**Next lab — FIX-2**, the 16 December paired swing-unit test. L21 exists and
DC4 approaches saturation, where the choice matters. CHK-1 is also due.
Resolve L25 energy closure before accepting downstream cycle claims. DEC-1 is
a separate author/advisor decision. There is no confirmed submission venue.

“Met” applies only to the specified check. “Partial” means evidence exists
but at least one requirement remains. “Open” means no sufficient outcome was
located here. “Usable” permits a bounded simulation or process statement.
“Hold” withholds the corresponding journal claim. None of the numerical
checks establishes physical validation on a DX300. Paths beginning with a
lab number below are under [rl](../rl/). See also the
[model and verification review](engineering_review.md).

## Decision and single moves

| ID | Status and implementation | Results and verification | Dependencies, remaining check and publication use |
|---|---|---|---|
| DEC-1 | Open. No agreed target in evidence. | Workbook records a prior objection to IJASTECH. Repository target labels conflict. | No dependency. Confirm target with Dr. Can before setting submission requirements. Hold. |
| L15 | Met for simulation. [PD](../rl/15_flex8dof_pd.py) on the flexible plant. | [15e](../rl/15e_flex8dof_pd_relief3236.csv), 100 moves at the corrected setting, 0.471 cm mean, zero misses, 142.249 kJ absolute work. [15c](../rl/15c_flex8dof_pd_new100_relief3236.csv) baseline pump estimate 113.338 kJ. | No dependency. Usable as the nominal reference. Disclose signed pressure excursions and estimated losses. |
| L16 | Training evidenced. [SAC](../rl/16_flex8dof_sac.py), plain and two residual weights. | [19b](../rl/19b_flex8dof_eval100_relief3236.csv) identifies nine 100k-step runs, three seeds per family, 100 moves each. | L15. Four original checkpoints reported missing. Historic aggregates usable with provenance, full reproduction on hold pending RT-1. |
| L17 | Historical evaluation evidenced. [BC](../rl/17_flex8dof_bc.py) trained with legacy relief. | [Original P1](../rl/20_p1_summary_relief3236.csv) at corrected relief, 98% misses, 30.093 cm. Run `20261214-012353_17_flex8dof_bc_eval_s0` corroborates the aggregate. | L15. Keep as a transfer result. Hold matched-training claims, use L17b separately. |
| L17b | Matched evaluation met. BC retraining recorded at `6a38e8b`, eval run `20261215-125146_17_flex8dof_bc_eval_s0`. | [100 records](../rl/17b_flex8dof_bc_eval100_relief3236.csv) match 15e move, start, target and payload. 78% misses, 26.772 cm, 139.444 kJ absolute, 102.205 kJ pump estimate. | L17. Usable as one retrained policy. Disclose training data and single-run uncertainty. |
| L18 | Met for legacy runs. [Sensitivity script](../rl/18_flex8dof_sensitivity.py). | [18b](../rl/18b_beta_1GPa.csv) and [18c](../rl/18c_friction_x1p6.csv) each have 20 nominal and 20 perturbed moves. Mean errors 0.422 cm nominal, 0.420 at 1 GPa, 1.202 with friction ×1.6. | L15. Nominal peaks reach 332.06 bar. Hold corrected-setting claims pending configuration verification or rerun. |
| L19 | Partial. [Evaluation](../rl/19_flex8dof_eval100.py) and [RT comparison](../tools/rt1_compare.py). | [Five retained models](../rl/19_flex8dof_eval100_relief3236.csv) and four distinct `19_retrain_*.csv` runs have pump means. Duplicate entries within files are identical. Five pump entries are blank in [19c](../rl/19c_flex8dof_eval100_final.csv). | L15–17, RT-1. Join by run ID. Archive per-move SAC evidence for paired comparison. Hold a unified result until cohort selection. |
| L20 | Partial. [Summary](../rl/20_p1_summary.py), [seed statistics](../rl/20b_seed_stats.py), two figure versions. | Original plain SAC 34% misses, BC 98%. [Replacement table](../rl/20_p1_summary_final.csv) 30.333% and 78%. RT script reproduced the recovered local 20c CSV byte for byte. | L19. Freeze BC run ID instead of reading the last log row. Include pump column and sample SD by seed in the selected cohort. Separate tables usable, combined ranking on hold. |
| FIX-1 | Partial project-wide. [Plant](../dx300sim/flex8dof.py) sets 330 kgf/cm² × 0.980665 = 323.61945 bar. | Corrected P1 and 21b files exist. Historical tables and other models remain. A command limit does not bound every oil-column load. | No dependency. Usable for named corrected runs. Check settings per table and in 3D-2. |
| FIX-2 | Open. Python swing setting and [DC4](../matlab/flex8dof/run_12d_speed.m) use 275 bar. | No paired outputs at 275 bar and 275 kgf/cm² (269.683 bar). A lower threshold over an old trace cannot establish closed-loop behavior. | L21. Replay L21 and DC4 with both settings and compare tracking, saturation, pressures and work. Hold unit-dependent conclusions. |
| RT-1 | Four replacements evaluated. Equivalence open. | Plain seeds 0 and 2 change from 62 to 28% and 9 to 32% misses. Residual 0.05 seeds 0 and 2 retain zero misses but change mean error. | L16. No prior closeness threshold found. Report both cohorts and obtain a decision on the paper cohort. Hold interchangeability claims. |

## Cycle, robustness and soil

| ID | Status and implementation | Results and verification | Dependencies, remaining check and publication use |
|---|---|---|---|
| L21 | Pressure screen met for the no-soil cycle. [Python](../rl/21_flex8dof_cycle.py) and [MATLAB mirror](../matlab/flex8dof/run_10_cycle.m). | [21b rounded phases](../rl/21b_flex8dof_cycle_relief3236_phases.csv) total 23.86 s, 453.7 kJ drive and 293.5 kJ negative work, maximum 234.8 bar. [Earlier 21](../rl/21_flex8dof_cycle_phases.csv) gives 447.8 and 287.6 kJ. | L15. Usable for named simulation versions. The historical Octave comparison does not establish parity for every revision. Confirm shared settings and pump accounting. |
| DC-1 | Checks implemented. [Force atlas](../matlab/flex8dof/README.md), scripts run_12a–d. | Documented link force residual 0.000 kN at displayed precision, decomposition, nine load cases and three speed factors. Older geometry gave 159 kN bucket force vs 188 kN reference. | L21. Internal equilibrium evidence usable. Await dealer inputs and FIX-2 before revising load or speed conclusions. Hold structural capacity claims. |
| R1 | Partial. [B1 payload variants](../tools/b1_final.sh) and L18 perturbations. | PD, LQR and ADRC each have full, half-fill, fill and dump records. No common four-controller matrix covering SAC, mass mismatch and sensor noise found. | L20 + B1 + RT-1. Pair all scenarios and seeds before any robustness ranking. Hold. |
| B1 | Partial. [Control model](../dx300sim/flex8dof_ctrl.py) and [tuning](../tools/b1_tune.sh). | [Uncapped](../rl/b1_summary.csv) baseline PD/LQR/ADRC mean errors 0.471/0.177/0.191 cm. Either-side excursions in 42/157/42 of 400 each. [Capped](../rl/b1_summary_cap.csv) has none by construction. | L15. Usable as a model comparison. Hold relief compliance pending consistent saturation, estimator and valve checks. |
| L22 | Partial. [Bucket model](../dx300sim/bucket_soil.py) and [soil equations](../dx300sim/soil.py). | [Prescribed path](../rl/22_bucket_soil_peaks.csv) peaks 28.101/75.022/47.254 kN for sand/clay/gravel. Corrected clay arm ratio 0.590. No reproducible Zelenin comparison located. | L21. Usable as model predictions. Complete CHK-1 and Zelenin cross-check before force validation claims. |
| CHK-1 | Open. FEE coefficients and failure-angle search in soil code. | No equation-number concordance with McKyes (1985) and Blouin (2001) located. Passing code tests cannot supply it. | L22. Verify factors, units, admissible domain and minimization of total force against primary equations. Hold derivation. |
| L23 | Partial. [Working range](../rl/23_working_range.py), [fit](../tools/l23_envelope_fit.py), DX300 BOF/TOF model. | [Six of twelve dimensions](../rl/23_working_range.csv). A/B/C errors +0.35/+0.66/+1.60% meet the reach/depth screen. G and L exceed 2% in magnitude. A local comparison reports 132.0 vs 129.5 kN arm force, 188.3 kN bucket force fitted. | L21 + DC-1. Confirm machine variant, complete dimensions and swept 3D envelope. Reproduce the 10% force check independently of fitted quantities. Hold full validation. |
| TIP-1 | Open. [DC3](../matlab/flex8dof/run_12c_load_cases.m) includes hydraulic lift calculations. | No supported front/side tipping moment or lift-chart residual table. | L23. Establish mass distribution and support edges, compare both orientations with matching brochure charts. Hold tipping claims. |
| L24 | Timing screen met. [Fast config](../configs/24_flex8dof_cycle_fast.yaml) with overlapping lift and swing. | [Rounded phases](../rl/24_flex8dof_cycle_fast_phases.csv) total 18.02 s within 18–20 s, peak swing 256.5 bar below both candidate settings, peak boom 191.5 bar. | L21. Usable for this simulated cycle only. Confirm swing units and avoid generalizing to measured production speed. |
| L25 | Partial. [Soil cycle](../rl/25_cycle_soil.py) and [pin reconstruction](../rl/25b_pin_loads_soil.py). | [Cycle summary](../rl/25_cycle_soil_summary.csv) and [pin loads](../rl/25b_pin_loads_soil.csv) cover three soils plus controls. Stiff clay 1,381 kg, 507.7 kJ drive, 271.1 kJ negative, peak B3 307.5 kN. | L22 + L24. Account independently for input, stored energy, losses, contact work and mass transfer at pickup/dump. Report residual and denominator. Hold the required ≤1% closure claim. |
| L26 | Partial. [Cycle controllers](../rl/26_cycle_controllers.py) vary the boom controller. | [24 rows](../rl/26_cycle_controllers.csv) with no over-relief flags. Matched clay digging gives 507.7/504.3/511.3 kJ drive, PD/LQR/ADRC. Ordinary modes move 19/119/228 kg. | L25 + B1. Restrict comparisons to matched work. Verify signed limits and tracking across phases. Hold full-cycle ranking. |
| CT-1 | Optional, open. Dynamics exist in [flex8dof_dyn](../dx300sim/flex8dof_dyn.py). | No matched computed-torque cycle result found. | L25. If included, run coupling compensation under the L26 protocol. No performance claim. |
| L27 | Open. [L16](../rl/16_flex8dof_sac.py) trains single moves. | No evidence of three converged full-cycle SAC seeds. Digging-mode rows belong to L26. | L25. Establish common task and convergence check before training. Hold. |
| L28 | Open. [28 soil grid](../rl/28_soil_sensitivity.csv) is supporting evidence only. | No common cycle benchmark. The grid varies soil and update period without the required controller matrix. | L26 + L27. Compare PD, LQR, ADRC, optional CT and SAC using common work, seeds, accuracy, drive and pump energy, soil robustness, peak pin forces and time at relief. Hold. |

## Simscape

Resources are in the [adapted project](../matlab/excavator3d/dx300_excavator/),
especially [Scripts_Data](../matlab/excavator3d/dx300_excavator/Scripts_Data/).

| ID | Status and implementation | Results and verification | Dependencies, remaining check and publication use |
|---|---|---|---|
| 3D-1 | Partial. DX300 v3 pin sheet, dx300_set_pins and dx300_set_masses. | Successful assembly in Excavator_Motion and [static exports](../rl/3d4_static_check_simscape.csv). No retained result identified for the specified Lift acceptance test. | No initial dependency. Confirm swing inertia and run and archive Lift with versioned parameters. Dealer geometry pending. Hold commissioning. |
| 3D-2 | Partial. Hydraulic components and Excavator_Init_Params available. | Fluids license accessible. Script defaults include pump/function/swing relief of 350/400/260 bar. No run showing an effective main setting of 323.6 bar found. | 3D-1. Trace active variants and overrides and verify the actual valve setting and pressure response. Hold. |
| 3D-3 | Partial. [Exporter](../tools/export_cycle_to_simscape.py), dx300_soil_cycle and dx300_soil_inject. | [Sand commands](../rl/3d4_cycle_sand_stiffdig_dx300geom.csv) and [dig replay](../rl/3d4_simscape_sand_stiffdig_dx300geom.csv). A tip force is transferred to an equivalent force and moment at the bucket centre. The default test ends at 3.8 s. | 3D-2 + L22. Log applied wrench, verify axes, signs, sample timing and equivalent moment against L22. Resolve carried mass, inertia and swing for the full cycle. Hold. |
| 3D-4 | Partial. [Unshifted investigation](moving_arm.md), dx300_review_motion and [timing metrics](../rl/3d4_timing_metrics.csv). | Unloaded 14.90 s prescribed motion isolates assembly and timing. Original filtered arm fails the 10% force screen. With hold, 5 ms stages and 0.5 ms solver limit all three axes pass the unloaded screen without preview. Cylinder work is diagnostic only. | 3D-3 + L25. Run identical loaded L25 motion and compare all cylinder forces within 10% and energy on the same boundary. Hold the workbook claim. |
| 3D-5 | Partial. [Lab 21 frames](../matlab/flex8dof/lab21_cycle_3d_frames.png), run_11_cycle_3d and [2D tool](../tools/animate_cycle_2d.py). | Earlier no-soil frames and diagnostic figures only. | 3D-4. Update 3D animation and paper figures with the final soil cycle once accepted. Hold. |

## External work, repository and writing

| ID | Status and implementation | Results and verification | Dependencies, remaining check and publication use |
|---|---|---|---|
| EXT-1 | Open externally. Workbook records draft requests. | No verified dealer response or completed parameter substitution in the reviewed evidence. | No dependency. Confirm arm and bucket pins, cylinder lengths and strokes, H/I links, bucket mass and swing units. Hold OEM claims. |
| GIT-1 | Named assets pushed, draft PR open. | `8adb75a` is in remote feature history, B1 and adapted Simscape project tracked. [PR #41](https://github.com/Ahmedayyadw/dx300-sim/pull/41) targets master. | No dependency. Recovered personal files remain local. Keep draft until engineering review. Explicit approval required to merge. Process evidence only. |
| DOC-1 | Original release met. [README](../README.md) covers full arm, P1, L21 and force atlas. | Master contains PR #39, merge `6b73e95`. Feature revisions remain under review. | L20. Keep cohort and cycle version labels synchronized. Usable as documentation. |
| DOC-2 | Deck evidenced locally. | Checked the 32-slide “DX300 full arm v2 model, forces and design checks, explained” deck. Slide 30 uses the original corrected P1 numbers. Resolution of every note and colour convention unverified. | L20 + L21. Confirm feedback and table cohort before reuse. Internal presentation only. |
| W-0 | Partial. [Limits plan](j1_model_and_limits_plan.md) and engineering review. | Model assumptions and missing measurements documented. Final integrated paragraph unverified. | All labs. Include estimates, lack of machine data, ideal soil, BC data, relief ambiguity and model version differences. Hold. |
| W-1 | Open. Section plan available. | No accepted full J1 manuscript or evidence of the workbook's institutional review check. | Each lab. Ahmed writes from accepted evidence and verifies current Okan requirements. Original window 19–27 December. Hold. |
| W-2 | Open. No verified review outcome. | No evidenced approval by Dr. Can. | All labs + W-0 + W-1. Original 28 December date depends on DEC-1. Await author submission and advisor review. Hold. |
| SUB | Open. No submission evidence. | No confirmed destination or receipt. | W-2 + DEC-1. Submit only after advisor approval and author authorization. Hold. |
| OLD | Archived, thesis only. [Historical results](../README.md#archive-boom-only-study-labs-0313). | Boom studies including 03–09, 08b and 12 have separate implementations and recorded results. No fresh validation here. | No dependency. Preserve Labs 01–14 unchanged. Outside J1 except explicit citations. |
