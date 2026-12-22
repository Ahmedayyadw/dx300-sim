# DX300 excavator digital twin

Simulation of a Doosan DX300LCA front attachment (swing, boom, arm, bucket) through a full working cycle: dig, lift and swing, dump, swing back. Master's thesis work at Istanbul Okan University, advisor Dr. Can Gökçe.

**All results are simulated. The model has not been validated on a real machine.**

## Current results (J1, 22 December 2026)

The dig and the lift-swing take 12 % longer than in the original cycle. This keeps the total pump flow under the 494 L/min limit in all three soils.

| Soil | Payload [kg] | Cycle [s] | Positive hydraulic work [kJ] | Work per tonne [kJ/t] | Peak flow [L/min] |
|---|---:|---:|---:|---:|---:|
| Clay | 623.2 | 19.00 | 409.9 | 657.7 | 481.3 |
| Gravel | 620.8 | 18.95 | 385.4 | 620.9 | 489.3 |
| Sand | 618.2 (target 620) | 18.90 | 346.7 | 560.8 | 493.2 |

![Left: peak pump flow in each phase for clay, gravel and sand against the 494 L/min limit. Right: share of positive work per actuator](docs/figures/j1_freeze_v1.png)

*Left: peak pump flow in each phase of the frozen J1 cycle (time factor 1.12). Right: share of the positive work per actuator at time factors 1.0, 1.12 and 1.35. Both come from the frozen J1 runs.*

In a Simscape replay, boom, arm and bucket torque errors (NRMSE) are at most 10 % in every phase. Swing is not included in that check.

The code, figures, [evidence](https://github.com/Ahmedayyadw/dx300-sim/blob/j1-freeze-v1/docs/j1/evidence_ledger.md) and [limitations](https://github.com/Ahmedayyadw/dx300-sim/blob/j1-freeze-v1/docs/j1/limitations.md) for this table are at the tag [`j1-freeze-v1`](https://github.com/Ahmedayyadw/dx300-sim/tree/j1-freeze-v1). They are not merged into `master` yet.

## Install and test

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt -r requirements-math.txt
python -m pytest -q
```

Run every script from the repo root.

## Where things are

| Folder | Content |
|---|---|
| `dx300sim/` | Model: dynamics, hydraulics, soil, controllers |
| `rl/` | Numbered lab scripts with their results |
| `tools/` | Cycle runs, checks and reports |
| `matlab/` | MATLAB and Simscape models |
| `configs/` | Settings for each lab |
| `tests/` | Automated tests |
| `docs/` | Notes, parameter sources and [older reports](docs/archive/README.md) |
| `paper/`, `slides/` | Boom paper sources and presentations |

## More

- [Results of every lab, usage commands and equations](docs/results_history.md), including the earlier boom study (SAC, TD3, PPO, BC, CQL and IQL against PID)
- [Project status](PROJECT_STATUS.md) · [Roadmap](ROADMAP.md) · [Changelog](CHANGELOG.md)
- To cite: [CITATION.cff](CITATION.cff)

Ahmed Ayyad, Automotive Mechatronics M.Sc., Istanbul Okan University. [MIT license](LICENSE).
