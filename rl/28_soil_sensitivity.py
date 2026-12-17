"""Lab 28. Closed-loop factorial sweep on the Lab 24 cycle with Lab 25 digging mode."""

import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from itertools import product, repeat
from pathlib import Path

import hydra
import numpy as np
from omegaconf import DictConfig, OmegaConf

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from dx300sim import bucket_soil, flex8dof_ctrl, flex8dof_cycle, soil  # noqa: E402
from dx300sim.runlog import set_global_seed, start_run  # noqa: E402


def contact(key, c_kPa, phi_deg, ca_kPa):
    if min(c_kPa, ca_kPa) < 0 or not 0 <= phi_deg < 90:
        raise ValueError("Invalid strength parameters")
    material = replace(soil.SOILS[key], c=c_kPa * 1e3, phi_deg=phi_deg, ca=ca_kPa * 1e3)
    return bucket_soil.SoilContact(key, soil=material)


def cases(cfg):
    base = soil.SOILS[cfg.base_soil]
    for dt in cfg.periods_s:
        if (
            dt <= 0
            or cfg.sim.fine <= 0
            or not np.isclose(dt / cfg.sim.fine, round(dt / cfg.sim.fine))
        ):
            raise ValueError("Each control period must contain whole output intervals")
        for c, phi in product(cfg.cohesion_kPa, cfg.friction_deg):
            yield "grid", c, phi, cfg.adhesion_kPa, dt
        if cfg.include_reference:
            yield "reference", base.c / 1e3, base.phi_deg, base.ca / 1e3, dt


def work(t, power, end):
    """Trapezoids of positive/negative per-axis power up to an interpolated endpoint."""
    if not t[0] < end <= t[-1]:
        raise ValueError("Energy interval outside history")
    inside = t < end
    data = np.vstack([power[inside], [np.interp(end, t, p) for p in power.T]])
    return tuple(
        float(np.trapezoid(np.maximum(sign * data, 0).sum(axis=1), np.r_[t[inside], end]))
        for sign in (1, -1)
    )


def simulate(job, cfg):
    kind, c, phi, adhesion, dt = job
    obj = contact(cfg.base_soil, c, phi, adhesion)
    p = flex8dof_ctrl.setup(**cfg.plant)
    ref = flex8dof_cycle.Reference(OmegaConf.to_container(cfg.waypoints), **cfg.reference)
    dig = ref.segments[0]
    if dig["name"] != "dig" or not p["sat"]:
        raise ValueError("Requires dig-first cycle with command relief")
    ctrl = flex8dof_cycle.CyclePD(p, **cfg.controller)
    h = flex8dof_cycle.run_cycle(
        p,
        ref,
        ctrl,
        dt=dt,
        fine=cfg.sim.fine,
        pin_every=cfg.sim.pin_every,
        soil=obj,
        stiff_boom=("dig",),
    )
    t = h["t"]
    if not np.allclose(np.diff(t), cfg.sim.fine) or not np.isclose(t[-1], round(ref.T / dt) * dt):
        raise RuntimeError(f"Incomplete solution: {job}")
    row = dict(
        case=kind,
        c_kPa=c,
        phi_deg=phi,
        ca_kPa=adhesion,
        dt_s=dt,
        rho_kg_m3=obj.soil.rho,
        delta_deg=obj.soil.delta_deg,
        width_m=obj.width,
        penetration_MPa=bucket_soil.SIGMA_PEN_PA[obj.key] / 1e6,
        mass_kg=obj.m_s,
        fill_pct=100 * obj.V / bucket_soil.BUCKET_CAPACITY_M3,
        depth_m=max(r["d"] for r in obj.log),
        contact_kN=max(r["F_tot"] for r in obj.log) / 1e3,
        cutting_kN=max(r["F_cut"] for r in obj.log) / 1e3,
    )
    if row["depth_m"] >= obj.dp[-1] or obj.m_s <= 0:
        raise ValueError(f"Outside contact table or empty bucket: {job}")
    limits = np.array([p["relief"]] * 3 + [p["relief_swing"]]) / 1e5
    for phase, end in (("dig", dig["t_end"]), ("cycle", t[-1])):
        m = t <= end
        prefix = phase + "_"
        row[prefix + "s"] = end
        pressures = np.abs(h["pressure_bar"][m]).max(axis=0)
        row[prefix + "relief_ratio"] = max(pressures / limits)
        for axis, peak in zip(("boom", "arm", "bucket", "swing"), pressures, strict=True):
            row[prefix + axis + "_bar"] = peak
        for pin, force in h["pins_kN"].items():
            row[prefix + pin + "_kN"] = np.nanmax(force[m])
        errors = np.degrees(h["q"][m] - h["q_ref"][m])
        for axis, err in zip(("swing", "boom", "arm", "bucket"), errors.T, strict=True):
            row[prefix + axis + "_max_deg"] = max(abs(err))
            row[prefix + axis + "_rms_deg"] = np.sqrt(np.mean(err**2))
        pos, neg = work(t, h["power_kW"], end)
        row[prefix + "drive_kJ"] = pos
        row[prefix + "negative_kJ"] = neg
        row[prefix + "kJ_per_t"] = pos * 1e3 / obj.m_s
    if not all(np.isfinite(v) for k, v in row.items() if k != "case"):
        raise ValueError(f"Non-finite result: {job}")
    return row


@hydra.main(version_base=None, config_path="../configs", config_name="28_soil_sensitivity")
def main(cfg: DictConfig):
    set_global_seed(cfg.seed)
    jobs = list(cases(cfg))
    if not jobs or len(set(jobs)) != len(jobs):
        raise ValueError("Empty or duplicate cases")
    run = start_run(cfg.name, cfg, seed=cfg.seed)
    with ProcessPoolExecutor(max_workers=cfg.workers) as pool:
        rows = []
        for row in pool.map(simulate, jobs, repeat(cfg)):
            rows.append(row)
            print(len(rows), "/", len(jobs), row["contact_kN"], flush=True)
    with open(cfg.out_prefix + ".csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    run.finish(
        {
            "cases": len(rows),
            "max_contact_kN": float(max(r["contact_kN"] for r in rows)),
            "max_relief_ratio": float(max(r["cycle_relief_ratio"] for r in rows)),
        }
    )


if __name__ == "__main__":
    main()
