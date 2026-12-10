"""Lab 18: one-at-a-time +-20 % sensitivity of the full-model results (economical PD, full geometry).

Parameters (all ESTIMATED or ASSUMED, see matlab/flex8dof/README.md): link centres of mass lc, oil bulk
modulus beta, dead oil volume Vh, upper-structure swing inertia I1, boom cylinder friction (Fc and cv
together), actuator inertias J. Official values (masses, lengths, cylinder sizes, relief, pump flow) are
not varied. Metrics per variant: mean over the moves of boom-tip error, E_mech, and the max over the moves
of boom pressure, boom-foot joint force, bucket-tip error and arm oscillation.

Usage (repo root):  python rl/18_flex8dof_sensitivity.py
"""
import csv
import multiprocessing as mp
import os
import sys
import time

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, ROOT]

from dx300sim import flex8dof as F  # noqa: E402
from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim import flex8dof_dyn as fd  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402


def make(param, factor, payload):
    p = C.setup(payload_kg=payload, relief=True, boom_losses=True)
    if param == 'lc':
        p['lc'] = p['lc']*factor
    elif param == 'beta':
        p['beta'] *= factor
    elif param == 'Vh':
        p['Vh'] *= factor
    elif param == 'I1':
        p['I1'] *= factor
    elif param == 'Fc_cv':
        p['Fc'] *= factor; p['cv'] *= factor
    elif param == 'J_act':
        p['J'] = p['J']*factor
    elif param != 'nominal':
        raise ValueError(param)
    # quantities derived from the changed values, as in flex8dof.params()
    k = p['k'].copy()
    for i in range(3):
        b, r, s, a = p['cyl'][i]; AA = np.pi/4*b**2; AB = AA - np.pi/4*r**2
        k[i+1] = p['beta']*(AA**2/(AA*s/2 + p['Vh']) + AB**2/(AB*s/2 + p['Vh']))*a**2
    k[0] = 2*p['beta']*p['Dm']**2/0.002*p['ig']**2
    p['k'] = k; p['K'] = np.diag(k)
    p['P'] = fd.params_vector(p)
    m_empty = p['m'].copy(); m_empty[2] = 1120.0        # params() sets the loop gains with the empty bucket
    M0 = fd.M(p['q0'], fd.params_vector(dict(p, m=m_empty, Ic=m_empty*p['L']**2/12)))
    p['D'] = np.diag(2*0.05*np.sqrt(k*np.diag(M0)))
    p['Kp'] = 0.5*p['K']
    p['Kd'] = np.diag(2*0.9*np.sqrt(np.diag(p['Kp'])*(np.diag(p['J']) + np.diag(M0))))
    return p


def one(job):
    param, factor, payload, i, s, tg = job
    p = make(param, factor, payload)
    m, _ = C.run_move(p, C.EconomicalPD(p, estimator=True), s, tg)
    return dict(param=param, factor=factor, move=i, **{k: float(v) for k, v in m.items()})


@hydra.main(version_base=None, config_path="../configs", config_name="18_flex8dof_sensitivity")
def main(cfg: DictConfig):
    set_global_seed(cfg.seed)
    run = start_run(cfg.name, OmegaConf.to_container(cfg, resolve=True), seed=cfg.seed)
    t0 = time.time()
    cases = [('nominal', 1.0)] + [(pn, f) for pn in cfg.params for f in cfg.factors]
    scen = C.scenarios(cfg.scenarios.seed, cfg.scenarios.n)
    jobs = [(pn, f, cfg.payload_kg, i, s, tg) for pn, f in cases for i, (s, tg) in enumerate(scen)]
    with mp.Pool(cfg.workers) as pool:
        rows = pool.map(one, jobs)
    with open(os.path.join(ROOT, cfg.out_csv), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    summary = {}
    print(f"{'case':14s} {'err cm':>7s} {'E kJ':>7s} {'p bar':>6s} {'R kN':>6s} {'tip cm':>7s} {'arm deg':>7s}")
    for pn, f in cases:
        r = [x for x in rows if x['param'] == pn and x['factor'] == f]
        v = [np.mean([x['err_boomtip_cm'] for x in r]), np.mean([x['E_mech_kJ'] for x in r]),
             max(x['p_boom_max_bar'] for x in r), max(x['R_boomfoot_max_kN'] for x in r),
             max(x['err_buckettip_cm'] for x in r), max(x['arm_osc_deg'] for x in r)]
        key = f"{pn}_x{f}"
        for name, val in zip(['err_cm', 'E_kJ', 'p_bar', 'R_kN', 'tip_cm', 'arm_deg'], v):
            summary[f"{key}_{name}"] = float(val)
        print(f"{key:14s} {v[0]:7.2f} {v[1]:7.1f} {v[2]:6.0f} {v[3]:6.1f} {v[4]:7.2f} {v[5]:7.2f}")
    summary["wall_s"] = round(time.time() - t0, 1)
    run.finish(summary)


if __name__ == "__main__":
    main()
