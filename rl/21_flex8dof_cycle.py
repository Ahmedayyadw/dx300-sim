"""Lab 21: full working cycle (dig -> lift -> swing -> dump -> swing back), all four joints moving,
every force recorded. No soil forces (P2); payload switches at the phase boundaries.

Outputs (repo root):
  rl/21_flex8dof_cycle_phases.csv   per phase: duration, peak pressures, peak pin forces, energy
  rl/21_flex8dof_cycle.npz          full time history
  rl/21_flex8dof_cycle_{motion,pressures,pins}.png

Usage (repo root):  python rl/21_flex8dof_cycle.py
"""
import csv
import os
import sys
import time

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, ROOT]

from dx300sim import flex8dof_ctrl as C  # noqa: E402
from dx300sim import flex8dof_cycle as Y  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402

COL = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#8a6dd8']


def spread(ys, gap):
    """Label positions near ys, at least `gap` apart (keeps the order of the values)."""
    order = np.argsort(ys); out = np.array(ys, float)
    for k in range(1, len(order)):
        i, j = order[k], order[k - 1]
        out[i] = max(out[i], out[j] + gap)
    return out


def figures(h, ref, prefix):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "font.family": "serif"})
    t = h['t']

    def phases(ax):
        for s in ref.segments:
            ax.axvline(s['t_start'], color='#d0d0d0', lw=0.6, zorder=0)
        for s in ref.segments:
            ax.text(0.5*(s['t_start'] + s['t_end']), 1.01, s['name'].replace('_', ' '), transform=ax.get_xaxis_transform(),
                    ha='center', va='bottom', fontsize=7, color='#5f5f5f')

    def style(ax):
        for sp in ('top', 'right'):
            ax.spines[sp].set_visible(False)
        ax.grid(axis='y', color='#ececec', lw=0.6)

    def endlabels(ax, ends, labs, gap):
        for y, lab in zip(spread(ends, gap), labs):
            ax.text(t[-1] + 0.15, y, lab, fontsize=8, va='center', color='#1f1f1f')

    # 1 motion: joint angles + tip height
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.2, 5.2), sharex=True, gridspec_kw={'height_ratios': [2, 1]})
    names = ['swing', 'boom', 'arm', 'bucket']
    for j in range(4):
        a1.plot(t, np.degrees(h['q_ref'][:, j]), color=COL[j], lw=0.9, ls='--')
        a1.plot(t, np.degrees(h['q'][:, j]), color=COL[j], lw=1.6)
    endlabels(a1, [np.degrees(h['q'][-1, j]) for j in range(4)], names, 11)
    a1.set_ylabel('Joint angle [deg]'); phases(a1); style(a1)
    a1.text(0.01, 0.02, 'solid: actual   dashed: reference', transform=a1.transAxes, fontsize=7, color='#5f5f5f')
    a2.plot(t, h['tip'][:, 2], color='#1f1f1f', lw=1.6); a2.axhline(0, color='#9c9c9c', lw=0.8)
    a2.set_ylabel('Tip height [m]'); a2.set_xlabel('Time [s]'); style(a2)
    fig.tight_layout(); fig.subplots_adjust(right=0.86); fig.savefig(prefix + '_motion.png', dpi=200); plt.close(fig)

    # 2 pressures (one unit, one axis)
    fig, ax = plt.subplots(figsize=(7.2, 3.6))
    labs = ['boom cylinders', 'arm cylinder', 'bucket cylinder', 'swing motor']
    for j in range(4):
        ax.plot(t, np.abs(h['pressure_bar'][:, j]), color=COL[j], lw=1.4)
    endlabels(ax, [abs(h['pressure_bar'][-1, j]) for j in range(4)], labs, 18)
    ax.axhline(330, color='#9c9c9c', lw=0.8, ls='--'); ax.text(0.3, 334, 'relief 330 bar', fontsize=7, color='#5f5f5f')
    ax.set_ylabel('|Pressure| [bar]'); ax.set_xlabel('Time [s]'); phases(ax); style(ax)
    fig.tight_layout(); fig.subplots_adjust(right=0.84); fig.savefig(prefix + '_pressures.png', dpi=200); plt.close(fig)

    # 3 pin and cylinder forces
    fig, ax = plt.subplots(figsize=(7.2, 3.8))
    keys = [('boom_cyl', 'boom cylinders'), ('A', 'boom-foot pin A1'), ('B3', 'boom-arm pin B3'),
            ('arm_cyl', 'arm cylinder'), ('C4', 'arm-bucket pin C4'), ('bkt_cyl', 'bucket cylinder')]
    ends = []
    for (k, lab), c in zip(keys, COL):
        y = h['pins_kN'][k]; m = ~np.isnan(y)
        ax.plot(t[m], y[m], color=c, lw=1.4); ends.append(y[m][-1])
    endlabels(ax, ends, [lab for _, lab in keys], 24)
    ax.set_ylabel('Force [kN]'); ax.set_xlabel('Time [s]'); phases(ax); style(ax)
    fig.tight_layout(); fig.subplots_adjust(right=0.82); fig.savefig(prefix + '_pins.png', dpi=200); plt.close(fig)


@hydra.main(version_base=None, config_path="../configs", config_name="21_flex8dof_cycle")
def main(cfg: DictConfig):
    set_global_seed(cfg.seed)
    run = start_run(cfg.name, OmegaConf.to_container(cfg, resolve=True), seed=cfg.seed)
    t0 = time.time()
    p = C.setup(payload_kg=0.0, relief=cfg.plant.relief, boom_losses=cfg.plant.boom_losses,
                bucket_L=cfg.plant.get('bucket_L', 1.60))
    wps = OmegaConf.to_container(cfg.waypoints, resolve=True)
    ref = Y.Reference(wps, cfg.reference.vmax, cfg.reference.amax, dwell=cfg.reference.dwell)
    ctrl = Y.CyclePD(p, kp=cfg.controller.kp, kd=cfg.controller.kd)
    h = Y.run_cycle(p, ref, ctrl, dt=cfg.sim.dt, fine=cfg.sim.fine, pin_every=cfg.sim.pin_every)
    s = Y.phase_summary(h, ref)
    pre = os.path.join(ROOT, cfg.out_prefix)
    np.savez_compressed(pre + '.npz', **{k: v for k, v in h.items() if k != 'pins_kN'},
                        **{'pin_' + k: v for k, v in h['pins_kN'].items()})
    rows = []
    for ph in s:
        r = dict(phase=ph['phase'], t_start_s=round(ph['t_start'], 2), duration_s=round(ph['duration'], 2),
                 payload_kg=ph['payload'])
        for j, n in enumerate(['boom', 'arm', 'bucket', 'swing']):
            r[f'p_{n}_peak_bar'] = round(float(ph['p_peak_bar'][j]), 1)
        for k, v in ph['pins_peak_kN'].items():
            r[f'F_{k}_peak_kN'] = round(v, 1)
        for j, n in enumerate(['swing', 'boom', 'arm', 'bucket']):
            r[f'E_drive_{n}_kJ'] = round(float(ph['E_drive_kJ'][j]), 1)
            r[f'E_negative_{n}_kJ'] = round(float(ph['E_negative_kJ'][j]), 1)
        rows.append(r)
    with open(pre + '_phases.csv', 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    figures(h, ref, pre)
    err_end = np.degrees(np.abs(h['q'][-1] - h['q_ref'][-1]))
    track = np.degrees(np.max(np.abs(h['q'] - h['q_ref']), axis=0))
    E_drive = float(sum(ph['E_drive_kJ'].sum() for ph in s)); E_negative = float(sum(ph['E_negative_kJ'].sum() for ph in s))
    metrics = dict(cycle_s=round(ref.T, 2), E_drive_kJ=round(E_drive, 1), E_negative_kJ=round(E_negative, 1),
                   p_max_bar=[round(float(v), 1) for v in np.max(np.abs(h['pressure_bar']), axis=0)],
                   pin_A_max_kN=round(float(np.nanmax(h['pins_kN']['A'])), 1),
                   track_err_max_deg=[round(float(v), 2) for v in track],
                   end_err_deg=[round(float(v), 3) for v in err_end], wall_s=round(time.time() - t0, 1))
    for ph in rows:
        print(ph['phase'], {k: v for k, v in ph.items() if k.startswith(('p_', 'E_drive', 'E_negative'))})
    print(metrics)
    run.finish(metrics)


if __name__ == "__main__":
    main()
