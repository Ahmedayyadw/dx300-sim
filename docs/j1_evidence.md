# DX300 configuration and validation handover · 17 December 2026

**Resume at L23 and EXT-1. Hold full L27. L28 remains blocked.** The closest documented reference for the J1 front is the DX300LCA, serial 5001 and up, one-piece 6.245 m boom, 3.100 m arm and 1.27 m³ bucket. The implemented model is a mixed research surrogate. Its exact machine generation cannot be established from model constants. Keep the current plant and PD reference frozen as historical cases. Choosing a different generation or changing the training baseline requires researcher approval.

[Progress workbook](../outputs/01a27eeb-8269-7c83-bd7b-89ecad9e4c2b/J1_progress_20261217_evidence.xlsx) · [56 parameter records](j1_parameters.csv) · [source URLs and hashes](j1_sources.csv) · [ranked data needs](j1_missing.csv) · [comparison figure](../rl/j1_evidence.pdf) · [prior handover](j1_recovery.md)

## Evidence review

Reviewed the complete supplied DOCX, including equation images, as secondary evidence. The [manual linked as SP001749](https://s492b1fb595fbb703.jimcontent.com/download/version/1669983765/module/14518297178/name/SP001749.pdf) is byte-identical to the local 950106-00075E shop manual. It covers DX300LCA, serial 5001+. Its SP001752 is a hydraulic schematic. Electrical control is in SP002030. Manual citations below use section pages. Brochure references use PDF pages including covers. High confidence means the document states the entry for that configuration. It cannot certify an installed part.

* [LCA pp.12–15](https://cowdinsa.com/uploads/File/pdfs/doosan/DX300LCA_low.pdf#page=12) and [LC pp.7–8](https://cowdinsa.com/uploads/File/pdfs/doosan/DX300LC_EN.pdf#page=7) share cylinder dimensions and 2 × 247 L/min. DE08TIS 8071 cm³ and DL08 7640 cm³ distinguish the engines despite the shared 147 kW rating. Even the LCA cover and 600 mm shoe table differ by 300 kg. Do not use shipping mass as operating mass.
* SP002026 p.14 confirms 2330/1050 kg boom/arm and lists 260 kg per boom cylinder, 340 kg arm and 220 kg bucket cylinder. These are assembly masses. Rod splits, centres and included hardware are unresolved. Do not add them to existing inertias without a mass ledger. The inverse replay scales many accessory masses down deliberately for parity.
* [LC-5 pp.16–19](https://doosan.ee/wp-content/uploads/2019/01/EN_DX300LC-5_Brochure_D4405622_01-2017_LowRes.pdf#page=16) and [LC-7 pp.16–19](https://www.garnea-stavebni.cz/userfiles/pasova-rypadla-dx300lc-7-en-15736532986251.pdf#page=16) give different cylinders, engines and pressures from J1. Both give 1275 N m at 1300 rpm and list the standard envelope on p.19. The report's proposed schema combines -5 front masses with a -7 bucket. J1's 1120 kg matches the -5 GP listing numerically, without proving LCA fitment. The older LC table lists 1101 kg. The assumed foot and angle limits come from the repository's -5 attribution. Earlier boom studies use 1450 mm stroke. Preserve their results.
* No transfer of -7B, -7M, -7K or SLR data. Their market-specific identities and the report's wider claims about controls, modal data, fuel savings and soil properties remain unverified for this plant. The four link and four compliant actuator coordinates describe joint compliance. Structural bending, track compliance, tipping certification and predictive maintenance are outside this evidence. Density limits on bucket tables cannot identify cohesion or friction. CHK-1 still requires primary soil-law and force evidence.

## L23 methodology and results

We evaluated tooth and bucket-pin projections in a vertical plane through the swing axis. The origin is at ground level on the axis. Add the foot offset (0.120, 1.850) m once. Use cumulative boom, arm and bucket angles for link vectors and yaw the radial coordinate into world x and y. A bent silhouette does not alter a fixed pin chord. Actual mount vectors affect linkage transmission. The assumed tooth radius and bucket orientation require attachment measurements.

[Envelope table](../rl/j1_envelope.csv) pairs the historical 1.60 m and force-fitted 1.802 m radii at boom closed lengths 2.000 and 2.010 m. Boom travel endpoints use bracketed pin-distance roots. Relative angles use 321² and 641² grids with continuous boom projection, both ground intersections and a local SLSQP refinement of minimum ground reach (ftol 1e−11, height residual ≤1e−8 m). A local constrained minimum does not guarantee a global optimum. The earlier coarse L column remains in j1_range.csv. No brochure fitting or time shift was applied.

| Dimension (m) | SP002026 p.13 | LCA p.15 | J1 angular limits | J1 connected stroke branch |
|---|---:|---:|---:|---:|
| A maximum reach |10.745|10.745|10.985|10.985|
| B ground reach |10.550|10.550|10.827|10.827|
| C depth |7.380|7.360|7.629|7.629|
| F tooth height |10.310|10.330|10.490|10.278|
| G pin height |8.855|8.845|8.739|8.739|
| L minimum ground reach |0.625|0.595|0.376|2.576|

The 641², 2.010 m, 1.802 m connected case misses A/B/C by +2.24/+2.62/+3.38% relative to the manual. **The original 2% screen fails.** The report's earlier reach and height percentages do not describe this case. Reducing the radius to 1.60 m improves A/B/C but would undo a force-based identification. The LCA p.13 ISO pair implies 188.29/200.06 kN if read as kgf. SP002026 p.14 lists 177 kN without an equivalent test definition. Validate against a held-out pose, pressure mode and tooth point.

The current assumed closed lengths imply 2.009 m arm and 1.388 m bucket extension at the old lower limits. The model stops at 1.755 and 1.150 m in the diagnostic. Even moving the closed-length datum alone cannot span those angles. Arm excursion to −30° is 1.840 m and bucket excursion to the first zero moment arm is 1.183 m. Solving on the continuous branch about Design A gives −129.925° to −30° and −76.873° to +29.286°. These are conditional estimates. The poor folded reach implicates the combined mount, stroke and angle assumptions. It cannot identify a unique replacement.

[Travel](../rl/j1_travel.csv) · [MATLAB agreement](../rl/j1_matched.csv) · [v3 command comparison](../rl/j1_v3.csv). All 5403 archived poses across sand, clay and gravel lie inside this branch. Minimum bucket extension reserve is 49.80 mm. At identical poses all 12 Python and MATLAB viewer nodes agreed within 4e−12 mm. This is numerical consistency of common inputs, separate from the independently integrated clay result in the prior handover.

The Simscape CAD frame uses lateral x, forward y and up z. Its slide zero is the assembled pin distance. Negative relative commands can be valid. The optional MATLAB exporter uses the full v3 coordinates, infers reference angles and exports only kinematics. Python independently reproduced its command RMS differences of 0.0423/0.0102/0.0359 mm. Peak bucket difference 0.0516 mm cannot explain a 2.48 mm input discrepancy by itself. Recompute moment arms and forces before adopting changed commands. No SLX, pin workbook or loaded dynamics was replaced.

We rescored all 30 archived comparisons against [original](../rl/j1_interpolation.csv) and [refined](../rl/j1_refined.csv) tables. Six failures remain across variants. At 10 ms spacing and 5 ms converter stages, dump arm correlation 0.94122 misses 0.950 and bucket RMS 2.48342 mm exceeds 2.00 mm. Shorter stages alone degrade correlation to 0.72511. Denser commands alone retain 2.48343 mm travel error. Together, 1 ms offline interpolation and 2.5 ms stages at 0.25 ms maximum solver step yield 0.99782 and 1.24175 mm. All six refined windows pass including ≤10% force NRMSE. See [filter analysis](j1_recovery.md). Fixed-load prescribed motion omits independent contact, pickup and release. No physical DX300 data entered these tests.

## Hydraulic capacity

Multiply kgf/cm² by 0.980665 for bar. LCA main, pressure-up and pilot are 323.61945, 343.23275 and 39.2266 bar. SP000031 p.12 cracking is 269.682875 bar. SP001751 pp.12 and 26 give 279.489525 bar in the surge discussion and 270–280 bar locked test. Keep the historical 275 bar midpoint separate from 269.7 bar. No evidence identifies separate valve stages. Later 295 and 370 kgf/cm² correspond to 289.296175 and 362.84605 bar. With zero opposing pressure and losses, dual boom cap thrust is 2 × π × (0.140 m)² × 32.361945 MPa / 4 = 996.35 kN. This is axial thrust, distinct from digging force.

SP000068 pp.6 and 28, SP001751 pp.6,17,21,24 and SP002030 pp.57–58 support tandem operation, cross-sensing, negative control and speed feedback. Verify the installed code against the pump plate. [Kawasaki catalogue p.12](https://www.kawasakihydraulics.com/app/uploads/2025/03/Full-Product-catalogue-2025.pdf#page=12) gives 140 cm³/rev per section. [Series data p.6](https://www.kawasakihydraulics.com/app/uploads/2019/10/k3vk5vSeries.pdf#page=6) give product pressure limits. At 1900 rpm geometric delivery is 266 L/min. The 247/266 ratio conflates regulation and losses. The service EPPR checks at 250 and 400 mA give 3.67 and 15 bar at different high-idle settings. They do not define the proposed continuous current map.

[Power sensitivity](../rl/j1_allocation.csv) uses the separate [31 s demo](../rl/j1_rated.csv), whose 288.28 kW peak exceeds the 147.10 kW engine reference. Freeze recorded pressures and treat positive outlet flows as requests. Limit each to 247 L/min. Compute P = Σ max(Δp,0)Q/600 in kW with bar and L/min. Scale both flows together by min(1, budget/P), leaving zero demand unchanged. Budget = 200 PS × 0.73549875 kW/PS × mode × efficiency. Integrate by trapezoids on the saved solver clock. Applying approximate 85% and 100% output fractions to shaft capacity and sharing proportionally are modeling assumptions. The 0.80–0.90 efficiencies follow Lab 09b, with unity as an ideal ceiling. No accessory deduction, regeneration or engine dynamics.

Of 152.27 L requested, 35.42 L remains unserved even under the ideal full-power assumption. At 85% efficiency this rises to 45.69 L at full output and 55.77 L at reduced output. These scenarios bound feasibility under the stated allocation. They cannot predict actual cycle energy or completion after destroking. Obtain synchronized front and rear P-Q, engine speed, case drain, temperatures and EPPR data before fitting. The old test table contains blank flow cells. L25 pump energy remains open.

## External evidence

* [Tampere repository](https://github.com/epoc88/SecondaryBreakingDataset) provides stereo imagery. No explicit repository license was found. Exclude from hydraulic validation.
* [Figshare 29868716 v1](https://doi.org/10.6084/m9.figshare.29868716.v1) contains one MP4 only. [DataCite rights](https://api.datacite.org/dois/10.6084/m9.figshare.29868716.v1) indicate CC BY 4.0.
* Karanfil, Lindmark, Servin, Torick and Ravani (2025), [Developing A Calibrated Physics-Based Digital Twin for Construction Vehicles](https://doi.org/10.6084/m9.figshare.28928213.v2), [CC BY 4.0 per DataCite](https://api.datacite.org/dois/10.6084/m9.figshare.28928213.v2). The Figshare API license fields were empty. All four downloaded checksums matched. Encoder, roll, lift/tilt pressure and comparison files have separate time bases. We used Figures 14–15 pressure data only, converted kPa to bar and retained the first 22001 samples on complete 10 ms cells. Eight trailing points were excluded to avoid extrapolation. Taking every tenth point and linearly interpolating back to 1 ms produced [lift and tilt RMS errors](../rl/j1_loader.csv) of 0.315 and 1.224 bar. Absolute maxima were 20.82 and 94.34 bar near abrupt recorded steps at 16.00 and 18.53 s. Retain high-rate originals for transients. Step origins are unknown. This tests sampling on external wheel-loader measurements, without validating pressure dynamics, chamber differential or DX300 force.
* [UCSD electric equipment repository](https://github.com/ghosh-avik/CEV-MCS-Power-Estimation-and-Joint-Scheduling) has a repository MIT license and 23 recordings with activity labels and coarse battery SOC for a JCB 19C-1E. Per-activity powers are inferred. Exclude from diesel pump calibration.

## Reproduction and execution log

Recovered 04aaec6 on feat/b1-lqr-adrc, draft 41 to master. All 147 archived files matched. Existing local log additions and untracked outputs stayed in place. The base diff against origin/master had 572955 additions and 93 deletions. Two chassis STEP files account for 302054 additions. See [size audit](j1_size.md). No pruning. [Input hashes](j1_evidence.sha256) include the researcher-supplied report by basename and local archives. Commit 9feb779 contains the analysis. This is deterministic postprocessing with no new learning or ODE experiments.

Use the project venv and MATLAB R2026b. The full command needs saved cycle arrays, rated trace and five motion logs in the hash list. Add `--portable` for tracked sand geometry and the optional loader only. Omit `--loader` to skip external data. Use a fresh directory each time.

```bash
source .venv/bin/activate
d=$(mktemp -d)
curl -fLsS https://ndownloader.figshare.com/files/54188138 -o "$d/pressure.xlsx"
python -m tools.j1_evidence "$d/results" --loader "$d/pressure.xlsx"
export DX_RESULT="$d/results"
matlab -batch "root=pwd; addpath(fullfile(root,'matlab/flex8dof')); j1_evidence(getenv('DX_RESULT')); addpath(fullfile(root,'matlab/excavator3d/dx300_excavator/Scripts_Data')); cd('matlab/excavator3d/dx300_excavator/Models/BOF_TOF/Pin_Locations'); j1_v3_reference(root,getenv('DX_RESULT'))"
python -m pytest -q -ra
```

MATLAB's three-soil check requires full inputs. For portable mode omit the j1_evidence MATLAB call. No simulation license is needed for spreadsheet geometry. The first loader import rejected the incomplete last cell. The first MATLAB check referenced a nonexistent public boom helper. Using the viewer mount distance and excluding extrapolation resolved these implementation errors. Both MATLAB checks passed. Two Python exports matched byte for byte. Regression output was **175 passed, 4 existing Gymnasium warnings in 48.38 s**. Ruff passed for both new Python files.

## L27 researcher-only launch after baseline decision

No active protocol job or full checkpoint was found. All three pilot ZIPs passed CRC. Their clean source was d2fd802. Configuration and plant code remained unchanged through 04aaec6. [PD comparison](../rl/j1_pilot_pd.csv) shows only seed 2 met the terminal screen. No pilot establishes convergence. Offline diagnostics leave the environment unchanged. Altering pins, bucket inertia, pressure limits or available flow would affect the policy problem. Freeze the environment and repeat matched PD verification if changed. Keep any replacement protocol separate.

Reserve an estimated 7–10 CPU hours and 2 GiB based on pilots. For a fresh approved full campaign only, run serially from root. Remove already completed or interrupted seeds from the fresh list.

```bash
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
logdir=$(mktemp -d runs/l27-log.XXXXXX)
for seed in 0 1 2; do
  python -u -m tools.j1_protocol --full --seed "$seed" >"$logdir/seed-$seed.log" 2>&1 || break
done
```

For recovery use the same exports and a fresh log directory, then substitute the matching seed and last complete full block, e.g. `python -u -m tools.j1_protocol --full --seed 0 --resume runs/FULL_RUN_ID/episode_0010 >"$logdir/resume-0.log" 2>&1`. Check progress.json, protocol, RNG, buffer and model together. Never promote episode_0001 pilot files. Checkpoints are every ten cycles. Preserve parent directories. Require three converged seeds, holdouts and common matched metrics before L28.
