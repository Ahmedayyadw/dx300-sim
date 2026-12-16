# Soil strength and closed-loop response

This supporting study uses repository prefix 28. The [J1 workbook](j1_plan_v3_audit.md) reserves L28 for the full-cycle controller benchmark.

## Design

The [project material library](../dx300sim/soil.py) assigns sand, clay and gravel
respectively (0 kPa, 32°), (30 kPa, 20°), (0 kPa, 40°). These are **ESTIMATED** inputs.
The experiment spans their marginal extrema, with equal subdivisions for examining
curvature and interactions. The full Cartesian product includes hypothetical combinations
such as high cohesion and high friction. It is neither a distribution of soils nor a
prediction for a quarry. [Luengo, Singh and Cannon (1998)](https://publications.ri.cmu.edu/storage/publications/pub_files/pub1/luengo_o_1998_1/luengo_o_1998_1.pdf)
discuss excavation resistance and identifying soil properties from measured forces.
The ranges here come from the repository. No site measurements were used.

* Four cohesion levels (0, 10, 20, 30 kPa) × five internal friction angles (20, 25, 30, 35, 40°).
  Keep density at 1,800 kg/m³, steel friction at 13°, tooth stress at 1.5 MPa and adhesion
  at zero. This isolates the two factors. Neither steel friction nor adhesion tracks soil
  strength in this grid. Two additional reference rows restore the clay adhesion of 15 kPa.
* Repeat each point at 50 and 25 ms. Hold the controller, path, initial state, geometry,
  solver tolerances and 5 ms output spacing fixed. Both the soil update and the sampled
  boom controller period change. Radau takes its own internal steps.
* Use the [Lab 24 path](../configs/24_flex8dof_cycle_fast.yaml) and Lab 25 digging mode.
  The continuous actuator loop drives all joints during digging. The boom switches to PD
  for the remaining phases. The collected mass replaces the nominal payload on loaded legs.
  Relief limits the command. The optional oil torque cap is off. No policy training.
* Deterministic simulations at one seed. Period changes are numerical and control
  sensitivity checks, not independent replicates. The grid cannot support population
  confidence intervals. See [model assumptions](engineering_review.md).

## Results

[Full data](../rl/28_soil_sensitivity.csv) · [Vector PDF](../rl/28_soil_sensitivity.pdf)
· [PNG](../rl/28_soil_sensitivity.png)

![Paired sampling periods across four cohesion levels and five friction angles](../rl/28_soil_sensitivity.png)

The four corners at **25 ms** illustrate the interaction. Forces, pressure and angle
are sampled dig maxima. Work covers the full simulated cycle.

| c (kPa) | φ (°) | Contact (kN) | Arm (bar) | B3 (kN) | Arm error (°) | Mass (kg) | Drive (kJ) | kJ/t |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 20 | 17.03 | 47.4 | 126.9 | 0.63 | 1,823 | 462.1 | 253.5 |
| 0 | 40 | 20.83 | 48.5 | 124.8 | 0.77 | 1,782 | 466.0 | 261.5 |
| 30 | 20 | 49.99 | 127.0 | 281.8 | 1.87 | 1,434 | 501.5 | 349.7 |
| 30 | 40 | 91.01 | 242.7 | 535.2 | 3.26 | 1,246 | 519.8 | 417.2 |

Raising φ from 20° to 40° increases the contact peak by about 3.8 kN at zero cohesion
and 41.0 kN at 30 kPa. Tracking and fill change with load. At the high-strength corner
the machine model moves less mass for more drive work. Dividing work by collected tonnes
makes that difference visible. This quantity excludes engine and pump losses.

### Sensitivity to the update period

Across 20 paired cells, the largest absolute change relative to 50 ms was 0.28% for
cycle drive work and 0.41% for collected mass, but 18.49% for contact force, 17.40%
for peak dig arm pressure and 17.07% for peak dig B3 force. A single coarse run
understates some peaks. No sampled relief ratio reached one.

A [follow-up run](../rl/28_corner.csv) repeats the most sensitive corner (30 kPa, 40°)
on a common 1.25 ms output grid. This is an exploratory check selected after the sweep.

| Update (ms) | Contact (kN) | Arm (bar) | B3 (kN) | C4 (kN) | Arm error (°) | Drive (kJ) |
|---:|---:|---:|---:|---:|---:|---:|
| 50 | 76.81 | 206.74 | 457.35 | 230.77 | 2.896 | 520.29 |
| 25 | 91.01 | 242.69 | 535.37 | 274.78 | 3.257 | 519.64 |
| 12.5 | 92.59 | 246.79 | 545.60 | 281.98 | 3.281 | 519.14 |
| 6.25 | 93.23 | 246.56 | 545.06 | 282.26 | 3.275 | 519.01 |

The last two contact peaks differ by less than 1% at this point. The exercise does
not establish grid-wide convergence. Contact switching, angle quantization and
sample-and-hold dynamics can alter a maximum. The absolute loads still require calibration.

### Reading the CSV

Each row records material, sampling and outcomes. The contact peak is the magnitude of
the cutting, floor and tooth vector sum. Payload weight and inertia act through the links.
Depth and contact use control instants. For dig and cycle separately the CSV reports
sampled absolute pressure peaks and maximum pressure-to-limit ratio, planar pin and cylinder
magnitudes, peak absolute and RMS joint errors, positive and negative work magnitudes, and
positive work per collected tonne. The cycle ends at the nearest control tick. Dig work
includes the interpolated boundary. The reference clay row at 50 ms yields 54.26 kN
and 1,380.5 kg, consistent with the rounded Lab 25 values. Work and pin extrema can
differ slightly from Lab 25 due to sampling and boundary treatment.

## Reproduce

Use a clean checkout with the project environment active. The [run log](../runs/runs.csv)
records code commits 03bf6b7 (grid) and 995d8ef (refinement), resolved configs and seed 0.
The intervening Lab 22 correction affects the prescribed-path calculation only.
Regenerating the runs appends records. The figure command reads the grid CSV.

```bash
source .venv/bin/activate
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python rl/28_soil_sensitivity.py
python rl/28_soil_sensitivity.py 'cohesion_kPa=[30]' 'friction_deg=[40]' \
  'periods_s=[0.05,0.025,0.0125,0.00625]' sim.fine=0.00125 \
  include_reference=false workers=3 out_prefix=rl/28_corner
python tools/soil_figure.py
```

The [Hydra config](../configs/28_soil_sensitivity.yaml) accepts overrides. Use a new
`out_prefix` for variants. The paper figure expects the two-period, four-cohesion design.
