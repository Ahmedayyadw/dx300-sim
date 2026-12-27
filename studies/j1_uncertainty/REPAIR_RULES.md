# J1 repair study: rules fixed on 27 December 2026, before any sampled result

SIMULATED ESTIMATES. A share of input sets is not a probability.

## Design
- Model: tag `j1-freeze-v1`, time factor 1.12, 620 kg. Seed 20261227, 128 scrambled Sobol sets, 46 inputs (one is a dummy).
- Each soil has its own density, friction angle, soil-steel angle and penetration factor. Clay has its own strength factor. Gravel and sand get a cohesion of 0 to 4 kPa (adhesion = half of it).
- New shared inputs: tooth area x0.5 to x2, blade offset -30 to 0 deg, controller gain x0.8 to x1.2. The gain no longer follows the oil stiffness.
- Pump efficiency 0.85 and auxiliary power 10 kW are fixed.
- Not varied: start depth of the dig, cylinder masses, bucket width. Pin range +-25 mm stays narrow.
- Side checks at nominal inputs: 17 one-at-a-time cases and dump boom angle 45, 40 and 35 deg instead of 50.

## Rules
A "set" counts only when all three soils finish on that path. The number of sets that finish is always reported.
Statement HOLDS: true in at least 95 % of finished sets, on both paths. DOES NOT HOLD: true in at most 50 % on either path. Otherwise OPEN.
- T1 work order clay > gravel > sand. T2 same order per tonne of payload. T3 gravel > sand.
- T4 the boom needs the most work of the three cylinders. T5 total peak flow below 494 L/min.
- T6 without oil reuse the busier pump (bucket and boom-down on pump 2, swing on pump 1) needs more than 247 L/min in all three soils.
- T7 with full reuse while the bucket cylinder extends the busier pump stays at or below 247 L/min in all three soils.
- T7 needs total flow at or below 494 L/min, so T5 is reported beside it. `reuse_needed` = smallest share of rod oil reused that keeps the pump at 247 L/min.
Comparison with the first study: same rules, first 128 sets. The two studies differ in several inputs, so a change is not credited to one of them.
Failed sets: also give each result with failed sets counted as "not true", and the inputs that differ most between finished and failed sets.
