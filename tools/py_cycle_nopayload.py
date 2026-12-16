"""3D-4: the Lab 24/25 cycle (no soil) with the payload removed, for the Python vs Simscape cross-check.

The Simscape Excavator_Motion run has no payload (soil load off), so the Python reference must not carry the
2286 kg either. Same machine (bucket_L from config 24), controller and reference as rl/25_cycle_soil.py none.
Output: rl/3d4_py_nopayload.npz (same keys as rl/25_cycle_<tag>.npz)
"""
import os, sys
import numpy as np
from omegaconf import OmegaConf
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT)
from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim import flex8dof_cycle as Y  # noqa: E402

cfg = OmegaConf.load(os.path.join(ROOT, "configs/24_flex8dof_cycle_fast.yaml"))
wp = OmegaConf.to_container(cfg.waypoints)
NOSWING = '--noswing' in sys.argv
for w in wp:
    w['payload'] = 0.0
    if NOSWING:
        w['q_deg'][0] = 0.0
p = C.setup(payload_kg=0.0, relief=cfg.plant.relief, boom_losses=cfg.plant.boom_losses, bucket_L=cfg.plant.get('bucket_L', 1.60))
ref = Y.Reference(wp, cfg.reference.vmax, cfg.reference.amax, cfg.reference.dwell)
h = Y.run_cycle(p, ref, Y.CyclePD(p, kp=cfg.controller.kp, kd=cfg.controller.kd), dt=cfg.sim.dt, fine=cfg.sim.fine, pin_every=4)
np.savez_compressed(os.path.join(ROOT, "rl", "3d4_py_nopayload_noswing.npz" if NOSWING else "3d4_py_nopayload.npz"), t=h['t'], q=h['q'], q_ref=h['q_ref'],
                    pressure_bar=h['pressure_bar'], power_kW=h['power_kW'], tip=h['tip'], cyl_force_kN=h['cyl_force_kN'])
print("wrote", "noswing" if NOSWING else "",  len(h['t']), "samples, cycle", round(float(h['t'][-1]), 2), "s")
