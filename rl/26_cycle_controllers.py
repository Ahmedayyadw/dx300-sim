"""Lab 26: boom controllers on the realistic 18 s soil cycle (Lab 24 reference, Lab 25 soil model).

Controllers on the boom (swing / arm / bucket keep the model's actuator loop in every case):
  pd        economical PD (boom paper), whole cycle                     (= Lab 25 default)
  pd_dig    economical PD, valve-like actuator loop in the dig segment  (= Lab 25 --stiff-dig)
  lqr       B1 LQR (q_e = 3, q_w = 1) as a tracking law, whole cycle      (flex8dof_cycle.CycleLQR)
  adrc      B1 ADRC (wc = 1.7 rad/s, wo = 4 wc) as a tracking law, whole cycle (flex8dof_cycle.CycleADRC)
Soils: none / sand / clay / gravel (dx300sim/bucket_soil.SoilContact).
Usage (repo root):
  python rl/26_cycle_controllers.py <soil> <controller>    one run -> one row of rl/26_cycle_controllers.csv
  python rl/26_cycle_controllers.py --plot                 figure rl/26_cycle_controllers.png from the csv
"""
import csv
import os
import sys
import time

import numpy as np
from omegaconf import OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE); sys.path.insert(0, ROOT)
from dx300sim import bucket_soil as B  # noqa: E402
from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim import flex8dof_cycle as Y  # noqa: E402

OUT = os.path.join(HERE, "26_cycle_controllers.csv")
CTRLS = ("pd", "pd_dig", "lqr", "adrc", "lqr_dig", "adrc_dig")   # *_dig: stiff digging mode in the dig (L27)
RELIEF, RELIEF_SWING = 323.6, 275.0


def make(p, name, cfg):
    if name in ("pd", "pd_dig"):
        return Y.CyclePD(p, kp=cfg.controller.kp, kd=cfg.controller.kd)
    if name in ("lqr", "lqr_dig"):
        return Y.CycleLQR(p, q_e=3.0, q_w=1.0)
    if name in ("adrc", "adrc_dig"):
        return Y.CycleADRC(p, wc=1.7, wo_ratio=4.0)
    raise ValueError(name)


def run(soil_key, name):
    t0 = time.time()
    cfg = OmegaConf.load(os.path.join(ROOT, "configs/24_flex8dof_cycle_fast.yaml"))
    p = C.setup(payload_kg=0.0, relief=cfg.plant.relief, boom_losses=cfg.plant.boom_losses,
                bucket_L=cfg.plant.get('bucket_L', 1.60))
    ref = Y.Reference(OmegaConf.to_container(cfg.waypoints), cfg.reference.vmax, cfg.reference.amax, cfg.reference.dwell)
    soil = None if soil_key == "none" else B.SoilContact(soil_key)
    h = Y.run_cycle(p, ref, make(p, name, cfg), dt=cfg.sim.dt, fine=cfg.sim.fine, pin_every=10, soil=soil,
                    stiff_boom=("dig",) if name.endswith("_dig") else ())
    ph = Y.phase_summary(h, ref)
    dig = next(s for s in ref.segments if s['name'] == 'dig')
    m = (h['t'] >= dig['t_start']) & (h['t'] <= dig['t_end'])
    pk = np.max(np.abs(h['pressure_bar']), axis=0); trk = np.degrees(np.max(np.abs(h['q'] - h['q_ref']), axis=0))
    trk_dig = np.degrees(np.max(np.abs(h['q'][m] - h['q_ref'][m]), axis=0))
    lg = soil.log if soil else []
    row = dict(soil=soil_key, controller=name,
               depth_m=round(max((r['d'] for r in lg), default=0.0), 3),
               soil_kg=round(soil.m_s, 0) if soil else 0.0,
               fill_pct=round(100*soil.V/B.BUCKET_CAPACITY_M3, 1) if soil else 0.0,
               F_soil_peak_kN=round(max((r['F_tot'] for r in lg), default=0.0)/1e3, 1),
               p_boom_bar=round(float(pk[0]), 1), p_arm_bar=round(float(pk[1]), 1), p_bucket_bar=round(float(pk[2]), 1),
               p_swing_bar=round(float(pk[3]), 1),
               over_relief=int(max(pk[:3]) > RELIEF or pk[3] > RELIEF_SWING),
               track_boom_deg=round(float(trk[1]), 2), track_dig_boom_arm_bucket_deg=" / ".join(f"{v:.2f}" for v in trk_dig[1:]),
               dig_E_kJ=round(float(ph[0]['E_drive_kJ'].sum()), 1),
               cycle_E_kJ=round(float(sum(s['E_drive_kJ'].sum() for s in ph)), 1),
               cycle_regen_kJ=round(float(sum(s['E_regen_kJ'].sum() for s in ph)), 1),
               wall_s=round(time.time() - t0, 1))
    rows = [r for r in csv.DictReader(open(OUT)) if (r['soil'], r['controller']) != (soil_key, name)] if os.path.exists(OUT) else []
    rows.append({k: str(v) for k, v in row.items()})
    order = {s: i for i, s in enumerate(("none", "sand", "clay", "gravel"))}
    rows.sort(key=lambda r: (order.get(r['soil'], 9), CTRLS.index(r['controller']) if r['controller'] in CTRLS else 9))
    with open(OUT, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(row)); w.writeheader(); w.writerows(rows)
    print(row)


def plot():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = list(csv.DictReader(open(OUT)))
    soils = ["sand", "clay", "gravel"]; col = {"pd": "#257de0", "pd_dig": "#00b894", "lqr": "#8a6dd8", "adrc": "#5f5f5f", "lqr_dig": "#c08ee0", "adrc_dig": "#a8a8a8"}
    lab = {"pd": "economical PD", "pd_dig": "PD + digging mode", "lqr": "LQR (3, 1)", "adrc": "ADRC (1.7)", "lqr_dig": "LQR + digging mode", "adrc_dig": "ADRC + digging mode"}
    plt.rcParams.update({"font.size": 8, "font.family": "serif"})
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.5))
    keys = [("soil_kg", "Soil collected [kg]"), ("dig_E_kJ", "Dig energy [kJ]"), ("cycle_E_kJ", "Cycle drive energy [kJ]")]
    w = 0.8/len(CTRLS)
    for a, (k, t) in zip(axs, keys):
        for j, c in enumerate(CTRLS):
            v = [next((float(r[k]) for r in rows if r['soil'] == s and r['controller'] == c), np.nan) for s in soils]
            a.bar(np.arange(3) + (j - (len(CTRLS) - 1)/2)*w, v, w, color=col[c], label=lab[c])
        a.set_xticks(range(3)); a.set_xticklabels(soils); a.set_title(t, fontsize=8)
        for sp in ("top", "right"):
            a.spines[sp].set_visible(False)
        a.grid(axis="y", color="#ececec", lw=0.6)
    axs[0].legend(fontsize=6.5, frameon=False)
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "26_cycle_controllers.png"), dpi=200)
    print("figure: rl/26_cycle_controllers.png")


if __name__ == "__main__":
    if "--plot" in sys.argv:
        plot()
    else:
        run(sys.argv[1], sys.argv[2])
