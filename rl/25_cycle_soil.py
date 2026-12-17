"""Lab 25: the realistic 18 s cycle (Lab 24) with the bucket digging real soil, closed loop.

Same machine, controllers and reference as Lab 24; during the dig segment the five-component bucket-soil
force (dx300sim/bucket_soil.SoilContact, Lab 22) acts on the bucket through J^T F, and the soil the bucket
actually collects becomes the payload of the loaded segments (instead of the fixed 2286 kg).
Usage (repo root): python rl/25_cycle_soil.py sand [kp kd] [--stiff-dig]     (soil: sand / clay / gravel / none; boom PD gains)
Outputs: rl/25_cycle_<soil>_phases.csv, rl/25_cycle_<soil>.npz, one row in rl/25_cycle_soil_summary.csv
LIMITS: soil force held over each 0.05 s control step; pin forces (flex8dof_pins) do not include the soil force.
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


def main(soil_key, kp=None, kd=None, dig_mode="pd"):
    t0 = time.time()
    cfg = OmegaConf.load(os.path.join(ROOT, "configs/24_flex8dof_cycle_fast.yaml"))
    p = C.setup(payload_kg=0.0, relief=cfg.plant.relief, boom_losses=cfg.plant.boom_losses,
                bucket_L=cfg.plant.get('bucket_L', 1.60))
    ref = Y.Reference(OmegaConf.to_container(cfg.waypoints), cfg.reference.vmax, cfg.reference.amax, cfg.reference.dwell)
    kp = cfg.controller.kp if kp is None else kp; kd = cfg.controller.kd if kd is None else kd
    ctrl = Y.CyclePD(p, kp=kp, kd=kd)
    tag = soil_key if (kp, kd) == (cfg.controller.kp, cfg.controller.kd) else f"{soil_key}_kp{kp:g}_kd{kd:g}"
    if dig_mode == "stiff":
        tag += "_stiffdig"
    soil = None if soil_key == "none" else B.SoilContact(soil_key)
    h = Y.run_cycle(p, ref, ctrl, dt=cfg.sim.dt, fine=cfg.sim.fine, pin_every=4, soil=soil,
                    stiff_boom=('dig',) if dig_mode == "stiff" else ())
    ph = Y.phase_summary(h, ref)
    dig = next(s for s in ref.segments if s['name'] == 'dig'); m = (h['t'] >= dig['t_start']) & (h['t'] <= dig['t_end'])
    track = np.degrees(np.max(np.abs(h['q'][m] - h['q_ref'][m]), axis=0))
    lg = soil.log if soil else []
    row = dict(soil=tag, boom_kp=kp, boom_kd=kd, dig_mode=dig_mode, soil_m3=round(soil.V, 3) if soil else 0.0, soil_kg=round(soil.m_s, 0) if soil else 0.0,
               dig_d_max_m=round(max((r['d'] for r in lg), default=0.0), 3),
               dig_F_tot_peak_kN=round(max((r['F_tot'] for r in lg), default=0.0)/1e3, 1),
               dig_p_boom_peak_bar=round(float(np.max(np.abs(h['pressure_bar'][m, 0]))), 1),
               dig_p_arm_peak_bar=round(float(np.max(np.abs(h['pressure_bar'][m, 1]))), 1),
               dig_p_bucket_peak_bar=round(float(np.max(np.abs(h['pressure_bar'][m, 2]))), 1),
               dig_track_err_max_deg_boom_arm_bucket=" / ".join(f"{v:.2f}" for v in track[1:]),
               cycle_E_drive_kJ=round(float(sum(s['E_drive_kJ'].sum() for s in ph)), 1),
               cycle_E_negative_kJ=round(float(sum(s['E_negative_kJ'].sum() for s in ph)), 1),
               dig_E_drive_kJ=round(float(ph[0]['E_drive_kJ'].sum()), 1),
               p_max_bar_boom_arm_bucket_swing=" / ".join(f"{v:.0f}" for v in np.max(np.abs(h['pressure_bar']), axis=0)),
               wall_s=round(time.time() - t0, 1))
    pre = os.path.join(HERE, f"25_cycle_{tag}")
    np.savez_compressed(pre + ".npz", t=h['t'], q=h['q'], q_ref=h['q_ref'], pressure_bar=h['pressure_bar'],
                        power_kW=h['power_kW'], tip=h['tip'], **({k: np.array([r[k] for r in lg]) for k in lg[0]} if lg else {}))
    with open(pre + "_phases.csv", "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(["phase", "duration_s", "E_drive_kJ", "E_negative_kJ", "p_peak_boom_arm_bucket_swing_bar"])
        for s in ph:
            w.writerow([s['phase'], round(s['duration'], 2), round(float(s['E_drive_kJ'].sum()), 1),
                        round(float(s['E_negative_kJ'].sum()), 1), " / ".join(f"{v:.0f}" for v in s['p_peak_bar'])])
    out = os.path.join(HERE, "25_cycle_soil_summary.csv"); rows = []
    if os.path.exists(out):
        rows = [r for r in csv.DictReader(open(out)) if r['soil'] != tag]
    rows.append({k: str(v) for k, v in row.items()})
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(row)); w.writeheader(); w.writerows(rows)
    print(row)


if __name__ == "__main__":
    a = [v for v in sys.argv[1:] if v != "--stiff-dig"]
    main(a[0] if a else "sand", *(float(v) for v in a[1:3]), dig_mode="stiff" if "--stiff-dig" in sys.argv else "pd")
