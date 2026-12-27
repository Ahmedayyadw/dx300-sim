# J1 uncertainty study

Question: **which conclusions of the J1 digging cycle survive when the uncertain inputs change, and which only seem to?**

All numbers are simulated estimates. Nothing here is validated on a machine. A share means "in x % of the sampled input sets". It is not a probability.

## Method

1. The model is the frozen J1 cycle (tag [`j1-freeze-v1`](https://github.com/Ahmedayyadw/dx300-sim/tree/j1-freeze-v1)). Inputs change in memory only.
2. 34 inputs vary together: soil values, masses, centres of mass, oil stiffness, pump data and pin positions (±25 mm). The ranges are judgement bounds, listed at the top of [`sens.py`](sens.py).
3. 128 scrambled Sobol sets run in clay, gravel and sand on two paths: the J1 path (620 kg) and a deeper path (boom 5° lower at the end of the cut, 1,000 kg).
4. A set is *finished* when the cycle completes in all three soils.
5. 128 new sets were run later as an extension. They do not change the decisions below.

### Rule, written before the study ran

- **HOLDS:** true in at least 95 % of the finished sets, and in at least 90 % of all sets when an unfinished set counts as false.
- **DOES NOT HOLD:** true in less than 80 % of the finished sets.
- **OPEN:** everything between.

## Results

| Statement | J1 path | Decision | Deeper path | Decision |
|---|---:|---|---:|---|
| S1 Work: clay > gravel > sand | 51/62 | OPEN | 102/111 | OPEN |
| S2 Work per tonne: clay > gravel > sand | 50/62 | OPEN | 99/111 | OPEN |
| S3 The boom does the most work | 62/62 | OPEN | 111/111 | OPEN |
| S4 The boom does more than half of the work | 62/62 | OPEN | 85/111 | DOES NOT HOLD |
| S5 Both pumps together stay under 494 L/min | 24/62 | DOES NOT HOLD | 1/111 | outside the rule |
| S6 The bucket inlet flow exceeds one pump (247 L/min) in at least one soil, before oil reuse | 62/62 | OPEN | 111/111 | outside the rule |

1. **No statement reaches HOLDS.** The J1 path finished in only 62 of 128 sets, the deeper path in 111, so neither could reach the 90 % condition. The rule stays as it was written.
2. **Unfinished runs are not random.** 66 of 128 clay runs on the J1 path did not finish. They mostly have strong clay (median strength factor 1.22 against 0.77 in the finished runs).
3. **The weak step in the soil order is clay against gravel.** Gravel needed more work than sand in every finished set.
4. The 128 new sets gave similar counts: 59 finished on the J1 path, S1 in 46 of them, S5 in 29. Full table: [`results.txt`](results.txt).

### One assumption that was never varied

The bucket cylinder is fed from one pump of 247 L/min. Peak flow in the unchanged J1 cycle:

| Soil | Bucket inlet flow, no oil reuse [L/min] | Pump flow for the bucket with full ideal reuse while extending [L/min] |
|---|---:|---:|
| Clay | 306 | 171 |
| Gravel | 338 | 171 |
| Sand | 265 | 171 |

Without reuse the bucket passes the rating of one pump. With full ideal reuse it does not. The real amount of reuse is unknown. So the no-reuse numbers are a property of the model, **not** evidence of a shortage on the real machine. The 34 varied inputs did not reveal this, because reuse was not one of them. The 171 L/min peak happens during the dump, so it is the same in every soil. This reuse check covers the unchanged cycle only, not the sampled sets.

## Known weak points

1. There are no measurements of the machine, the soil or the hydraulics.
2. The same soil shift is applied to all three soils in a set. That may protect the soil order.
3. Oil stiffness also changes the controller gains, so the two effects are mixed.
4. Tooth area, blade angle, start depth of the dig and oil reuse were not varied.
5. 20 of the 34 inputs are pin positions moved by ±25 mm. The arm and bucket pins come from an estimated design, and known differences in link lengths are larger than that.
6. On the deeper path at this speed, only 1 of 111 finished sets stays under the total pump flow. Use it as a test path, not as a feasible cycle.
7. Pump flow is checked as volume only. Pressure, valve priority and leakage are left out.
8. Handling failed runs in sensitivity studies is a known topic ([Sheikholeslami et al. 2019](https://gmd.copernicus.org/articles/12/4275/2019/)), and separate pump limits exist in earlier excavator planning work ([Lee et al. 2021](https://arxiv.org/abs/2107.02366)). This study does not claim either idea as new.

## Repair study (running, no results yet)

[`sens2.py`](sens2.py) deals with weak points 2 and 3 and part of 4. Each soil gets its own values, controller gain is separated from oil stiffness, and tooth area, blade angle and a small cohesion in gravel and sand are added. Oil reuse is counted only while the bucket cylinder extends. The decision rules were fixed before the first sampled result: [`REPAIR_RULES.md`](REPAIR_RULES.md).

## Reproduce

Recount the results from the raw cases (Python only, seconds):

```bash
python studies/j1_uncertainty/count_statements.py
```

Run the simulations (hours). The study accepts only the frozen code, so give it a checkout of the tag:

```bash
git worktree add ../dx300-j1 j1-freeze-v1
python studies/j1_uncertainty/sens.py --root ../dx300-j1 --out runs/j1-uncertainty --check
python studies/j1_uncertainty/sens.py --root ../dx300-j1 --out runs/j1-uncertainty --workers 4
```

`--check` repeats the three frozen cases and stops if a number differs.

## Files

| File | Content |
|---|---|
| `sens.py` | The study: inputs, ranges, sampling, simulation |
| `sens2.py`, `REPAIR_RULES.md` | The repair study and its rules |
| `count_statements.py`, `results.txt` | Recount of all statements, and its output |
| `data/cases_first.jsonl.gz` | 1,096 cases: 128 sets on two paths, side studies, frozen cases |
| `data/cases_second.jsonl.gz` | 771 cases: the 128 new sets and the frozen cases |
