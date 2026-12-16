"""Lab 25b: pin and cylinder loads of the 18 s cycle (Lab 24) WITH the soil force in the pin equations.

Same runs as rl/25_cycle_soil.py in digging mode (valve-like boom loop in the dig, economical PD elsewhere,
boom PD gains 0.8 / 0.8); the soil force on the bucket tip now enters the main-pin loads C4 -> B3 -> A
(dx300sim/flex8dof_pins.py, F_soil recovered from the generalised soil torques). Compared with the same cycle
without soil and with design check 3 LC3 (digging at full ISO force, static; matlab/flex8dof/README.md).
Usage (repo root):  python rl/25b_pin_loads_soil.py <none|sand|clay|gravel>   (one run, ~30 s, appends a row)
                    python rl/25b_pin_loads_soil.py plot                      (figure from the saved runs)
Outputs: rl/25b_pin_loads_soil.csv, rl/25b_pins_<soil>.npz, rl/25b_pin_loads_soil.png
"""
import csv
import os
import sys

import numpy as np
from omegaconf import OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE); sys.path.insert(0, ROOT)
from dx300sim import bucket_soil as B  # noqa: E402
from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim import flex8dof_cycle as Y  # noqa: E402

KEYS = ('A', 'B3', 'C4', 'boom_cyl', 'arm_cyl', 'bkt_cyl', 'rocker_C3', 'link_D1')
DC3_LC3_kN = dict(B3=690.0, C4=390.0, link_D1=380.0)     # static digging at full ISO force (approx., README)
OUT = os.path.join(HERE, "25b_pin_loads_soil.csv")


def run(soil_key):
    cfg = OmegaConf.load(os.path.join(ROOT, "configs/24_flex8dof_cycle_fast.yaml"))
    p = C.setup(payload_kg=0.0, relief=cfg.plant.relief, boom_losses=cfg.plant.boom_losses,
                bucket_L=cfg.plant.get('bucket_L', 1.60))
    ref = Y.Reference(OmegaConf.to_container(cfg.waypoints), cfg.reference.vmax, cfg.reference.amax, cfg.reference.dwell)
    ctrl = Y.CyclePD(p, kp=cfg.controller.kp, kd=cfg.controller.kd)
    soil = None if soil_key == "none" else B.SoilContact(soil_key)
    h = Y.run_cycle(p, ref, ctrl, dt=cfg.sim.dt, fine=cfg.sim.fine, pin_every=2, soil=soil, stiff_boom=('dig',))
    dig = next(s for s in ref.segments if s['name'] == 'dig')
    t = h['t']; m = (t >= dig['t_start']) & (t <= dig['t_end'])
    row = dict(soil=soil_key, soil_kg=round(soil.m_s, 0) if soil else 0.0)
    for k in KEYS:
        v = h['pins_kN'][k]
        row[f"dig_{k}_kN"] = round(float(np.nanmax(v[m])), 1)
        row[f"cycle_{k}_kN"] = round(float(np.nanmax(v)), 1)
    np.savez_compressed(os.path.join(HERE, f"25b_pins_{soil_key}.npz"), t=t, dig=np.array([dig['t_start'], dig['t_end']]),
                        **{k: h['pins_kN'][k] for k in KEYS})
    rows = [r for r in csv.DictReader(open(OUT)) if r['soil'] != soil_key] if os.path.exists(OUT) else []
    rows.append({k: str(v) for k, v in row.items()})
    order = {"none": 0, "sand": 1, "clay": 2, "gravel": 3}; rows.sort(key=lambda r: order.get(r['soil'], 9))
    with open(OUT, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(row)); w.writeheader(); w.writerows(rows)
    print(row)


def plot():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 8, "font.family": "serif"})
    rows = list(csv.DictReader(open(OUT)))
    show = ('A', 'B3', 'C4', 'arm_cyl', 'bkt_cyl', 'link_D1')
    col = {'none': '#9c9c9c', 'sand': '#f2a600', 'clay': '#f47230', 'gravel': '#257de0'}
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    w = 0.8/len(rows); x = np.arange(len(show))
    for i, r in enumerate(rows):
        ax.bar(x + (i - (len(rows) - 1)/2)*w, [float(r[f"dig_{k}_kN"]) for k in show], w, color=col.get(r['soil'], '#5f5f5f'),
               label=f"{r['soil']} ({float(r['soil_kg']):.0f} kg)")
    for j, k in enumerate(show):
        if k in DC3_LC3_kN:
            ax.plot([j - 0.45, j + 0.45], [DC3_LC3_kN[k]]*2, color='#d03030', lw=1.2)
    ax.plot([], [], color='#d03030', lw=1.2, label='design check 3: digging at full ISO force')
    ax.set_xticks(x); ax.set_xticklabels(['boom foot A', 'arm pin B3', 'bucket pin C4', 'arm cyl', 'bucket cyl', 'link D1'])
    ax.set_ylabel('Peak force in the dig phase [kN]'); ax.legend(fontsize=7, frameon=False, ncol=3)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.grid(axis='y', color='#ececec', lw=0.6)
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "25b_pin_loads_soil.png"), dpi=200)


if __name__ == "__main__":
    a = sys.argv[1] if len(sys.argv) > 1 else "sand"
    plot() if a == "plot" else run(a)
