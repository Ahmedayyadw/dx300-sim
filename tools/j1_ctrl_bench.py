"""Fair, reproducible controller benchmarking harness (PD, PID, LQR, ADRC).

All controllers share the exact same:
- Flow-feasible retimed reference (f_dig = 1.50, T = 19.80 s)
- Common stiff-boom digging prefix (identical initial state & payload entering lift_swing)
- Nominal empty-bucket gravity feedforward (no oracle payload sensor)
- Strict shared supply (494 L/min pooled, 147 kW net, eta = 0.85, aux = 10 kW)
- PARTIAL_CONFLUENCE_ROUTING (provisional, not OEM)
- Pose-updated Cartesian tip force (cartesian_tip_force = True)
- Exact linear-crossing energy quadrature (gross_exact_kJ, negative_exact_kJ, recovered=0)
- Exact anti-windup applied_mean feedback to controllers supporting applied()
"""

import argparse
import csv
import json
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np
from omegaconf import OmegaConf
from scipy.integrate import solve_ivp, trapezoid

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_cycle as Y
from dx300sim.j1_cycle_env import CycleEnv
from dx300sim.j1_hydraulics import PARTIAL_CONFLUENCE_ROUTING, pump_demand
from tools.j1_diesel_baseline import BRACKETS, simulate_shaft
from tools.j1_duty import excess
from tools.j1_energy import storage
from tools.j1_protocol import config
from tools.j1_retime import RetimedReference
from tools.j1_screen import NET_KW

DEFAULT_CSV = Path("docs/archive/round-06/CONTROLLER_BENCHMARK_RESULTS.csv")

# Published/fixed controller gains (separated from evaluation scenarios; no post-hoc tuning).
CTRL_SPECS = {
    "PD": lambda p, dt: Y.CyclePD(p, kp=0.8, kd=0.8),
    "PID": lambda p, dt: Y.CyclePID(p, kp=0.8, ki=0.25, kd=0.8, dt=dt, i_limit=0.5),
    "LQR": lambda p, dt: Y.CycleLQR(p, q_e=3.0, q_w=1.0, dt=dt),
    "ADRC": lambda p, dt: Y.CycleADRC(p, wc=1.7, wo_ratio=4.0, dt=dt),
}


def make_controller(name, p, dt=0.05):
    if name not in CTRL_SPECS:
        raise ValueError(f"Unknown controller: {name}")
    ctrl = CTRL_SPECS[name](p, dt)
    if hasattr(ctrl, "reset"):
        ctrl.reset()
    return ctrl


def run_benchmark_case(
    ctrl_name,
    scenario="nominal_clay",
    *,
    soil="clay",
    factor=1.50,
    fill_mode="vertical_gate",
    beta_gpa=None,
    vh_boom=None,
    payload_bias_kg=0.0,
    disturb_nm=0.0,
    disturb_window=(5.5, 6.5),
    noise_q_rad=0.0,
    noise_qd_rads=0.0,
    seed=0,
    method="Radau",
    strict=True,
    fine_s=0.0025,
):
    """Run one controlled cycle and return a flat dict of engineering metrics."""
    wall_t0 = time.monotonic()
    rng = np.random.default_rng(seed)
    cfg = OmegaConf.merge(config(), {"soil": soil, "seed": seed})
    env = CycleEnv(cfg)
    env.reset(seed=seed)
    dt = env.dt
    ref = RetimedReference(env.ref, factor=factor, segments=("dig",))
    n_ctrl = round(ref.T / dt)
    samples = C.samples(dt, fine_s)

    # Nominal controller plant (always empty bucket, unperturbed nominal beta/Vh_boom).
    ctrl_plant = C.with_payload(dict(env.base, nominal_control=True), 0.0)
    ctrl = make_controller(ctrl_name, ctrl_plant, dt=dt)

    # True plant (may carry parametric uncertainty).
    base = dict(env.base, cartesian_tip_force=True)
    if beta_gpa is not None:
        base["beta"] = float(beta_gpa) * 1e9
    if vh_boom is not None:
        base["Vh_boom"] = float(vh_boom)
    if strict:
        base["supply"] = dict(
            shaft_kw=NET_KW, efficiency=0.85, auxiliary_kw=10.0, reject_shortfall=True
        )

    contact = B.SoilContact(soil, fill_mode=fill_mode)
    payload = ref.segments[0]["payload"]
    q0, _ = ref(0.0)
    p = C.with_payload(base, payload)
    u0 = q0 + np.linalg.solve(F.kvec(q0, p), F.fd.G(q0, p["P"]))
    x = np.r_[q0, np.zeros(4), u0, np.zeros(4)]

    initial_e = storage(x, p)
    mass_j = soil_j = dist_j = gross_j = neg_j = gross_ex_j = neg_ex_j = loss_j = net_j = 0.0
    pos_errs, vel_errs, u_reqs = [], [], []
    sat_steps = ctrl_steps = 0
    ctrl_wall_s = 0.0
    peak_cyl_bar = peak_swing_bar = peak_ratio = 0.0
    max_overshoot_deg = 0.0
    ts_all, q_all, b1_all, b2_all, p_bnk_all = [], [], [], [], []
    strict_error = None
    last_move_t = ref.segments[-1]["t_move"]
    settling_time_s = 0.0
    q_final_boom = ref(ref.T)[0][1]

    for k in range(n_ctrl):
        t0 = float(k * dt)
        t1 = float((k + 1) * dt)
        seg = ref.segment_at(t0 + 1e-9)
        name = seg["name"]
        dig = name == "dig"
        before = storage(x, p)
        p_step = C.with_payload(base, payload)
        if dig:
            tau_ext = contact.step(x, ref(t0)[1], p_step, dt)
            p_step["tau_ext"] = tau_ext
            p_step["F_tip_ext"] = contact.F_tip.copy()
            payload = contact.m_s
        else:
            payload = (contact.m_s + payload_bias_kg) if seg["payload"] > 0 else 0.0
        p = C.with_payload(p_step, payload)
        mass_j += storage(x, p) - before

        # External step disturbance on boom joint (outside dig).
        d_boom = (
            float(disturb_nm)
            if (not dig and disturb_nm != 0.0 and disturb_window[0] <= t0 < disturb_window[1])
            else 0.0
        )

        qr, vr = ref(t0)
        if not dig:
            x_meas = x.copy()
            if noise_q_rad > 0.0:
                x_meas[:4] += rng.normal(0.0, noise_q_rad, 4)
            if noise_qd_rads > 0.0:
                x_meas[4:8] += rng.normal(0.0, noise_qd_rads, 4)
            tc0 = time.perf_counter()
            u_req = float(ctrl.boom(x_meas, qr, vr, ctrl_plant))
            ctrl_wall_s += time.perf_counter() - tc0
            ctrl_steps += 1
            u_reqs.append(u_req)
        else:
            u_req = None

        def command(t, y, pp, ur=u_req):
            tau = ctrl.actuator_loop(t, y, ctrl_plant, ref)
            if ur is not None:
                tau[1] = ur
            return tau

        p["tau_fn"] = command
        if d_boom != 0.0:
            p = dict(p, tau_ext=p.get("tau_ext", np.zeros(4)) + np.array([0.0, d_boom, 0.0, 0.0]))

        grid = np.linspace(t0, t1, samples + 1)
        try:
            sol = solve_ivp(
                lambda s, y: F.dyn(s, y, p),
                (t0, t1),
                x,
                t_eval=grid[1:],
                method=method,
                rtol=cfg.rtol,
                atol=cfg.atol,
            )
            C.check_solution(sol, grid[1:])
        except ValueError as exc:
            strict_error = f"k={k}, t0={t0:.4f}s ({name}): {exc}"
            break

        X = np.vstack([x, sol.y.T])
        if u_req is not None:
            delivered = float(C.applied_mean(grid, X, p))
            if abs(delivered - u_req) > 1e-3 * ctrl.k_ref:
                sat_steps += 1
            if hasattr(ctrl, "applied"):
                ctrl.applied(u_req, delivered)

        bw_seg = PARTIAL_CONFLUENCE_ROUTING[name]
        rates, pw_axes = [], []
        for s_t, y in zip(grid, X, strict=True):
            tau_app = F.actuator_torque(s_t, y, p)
            w, v = y[12:16], y[4:8]
            pdem = pump_demand(y[:4], w, tau_app, p, 1900.0, bw_seg)
            _, _, pr_c, dps, _ = F.forces(s_t, y, p)
            peak_cyl_bar = max(peak_cyl_bar, float(np.max(np.abs(pr_c)) / 1e5))
            peak_swing_bar = max(peak_swing_bar, float(abs(dps) / 1e5))
            lo, hi = F.relief_limits(y[:4], p)
            link = F.spring_torque(*y.reshape(4, 4), p)
            peak_ratio = max(peak_ratio, float(np.max(link / np.where(link >= 0, hi, lo))))
            ts_all.append(s_t)
            q_all.append(pdem["total_lpm"])
            b1_all.append(float(pdem["bank_lpm"][0]))
            b2_all.append(float(pdem["bank_lpm"][1]))
            p_bnk_all.append(pdem["bank_total_kw"])
            pw, lo_w = F.drive_power(s_t, y, p)
            pw_axes.append(pw)
            damp = float(w @ p["B"] @ w + (w - v) @ p["D"] @ (w - v))
            rates.append(
                (
                    float(np.maximum(pw, 0.0).sum()),
                    float(np.maximum(-pw, 0.0).sum()),
                    float(lo_w.sum()),
                    float(pw.sum() - lo_w.sum() - damp),
                )
            )
            if name == "lift_swing":
                # Overshoot above lift_swing target boom angle (50 deg).
                tgt = ref.segments[1]["t_move"]
                q_tgt = ref(tgt)[0][1]
                max_overshoot_deg = max(max_overshoot_deg, float(np.degrees(y[1] - q_tgt)))
            if s_t >= last_move_t and abs(np.degrees(y[1] - q_final_boom)) > 0.5:
                settling_time_s = float(s_t - last_move_t)

        dg, dn, dl, dnet = trapezoid(rates, grid, axis=0)
        pw_arr = np.asarray(pw_axes, float)
        for ax in range(4):
            gross_ex_j += float(excess(grid, pw_arr[:, ax], 0.0))
            neg_ex_j += float(excess(grid, -pw_arr[:, ax], 0.0))
        gross_j += float(dg)
        neg_j += float(dn)
        loss_j += float(dl)
        net_j += float(dnet)
        end = X[-1].copy()
        if dig:
            soil_j += float(p["F_tip_ext"] @ (B.kin(end[:4], p)[0] - B.kin(x[:4], p)[0]))
        if d_boom != 0.0:
            dist_j += float(d_boom * (end[1] - x[1]))
        x = end
        if not dig:
            q_end, v_end = ref(t1)
            pos_errs.append(float(q_end[1] - x[1]))
            vel_errs.append(float(v_end[1] - x[5]))

    ts_arr = np.maximum.accumulate(np.asarray(ts_all, float)) if ts_all else np.array([])
    m_collected = float(contact.m_s)
    m_carried = m_collected + payload_bias_kg
    pe = np.asarray(pos_errs, float) if pos_errs else np.array([np.nan])
    ve = np.asarray(vel_errs, float) if vel_errs else np.array([np.nan])
    ur = np.asarray(u_reqs, float) if u_reqs else np.array([np.nan])

    fuel = {}
    if strict_error is None and len(ts_arr) >= 2:
        for bname in ("optimistic", "nominal", "conservative"):
            ds = simulate_shaft(ts_arr, p_bnk_all, q_all, BRACKETS[bname], payload_kg=m_carried)
            fuel[bname] = ds

    peak_lpm = float(np.max(q_all)) if q_all else 0.0
    peak_b1 = float(np.max(b1_all)) if b1_all else 0.0
    peak_b2 = float(np.max(b2_all)) if b2_all else 0.0
    res_j = net_j + soil_j + dist_j + mass_j - (storage(x, p) - initial_e)

    return dict(
        controller=ctrl_name,
        scenario=scenario,
        soil=soil,
        fill_mode=fill_mode,
        factor=factor,
        seed=seed,
        method=method,
        strict_feasible=(strict_error is None) if strict else None,
        dual_feasible=(strict_error is None and peak_b1 <= 247.0 and peak_b2 <= 247.0),
        strict_error=strict_error or "",
        pos_rmse_rad=float(np.sqrt(np.mean(pe**2))),
        vel_rmse_rad_s=float(np.sqrt(np.mean(ve**2))),
        iae_rad_s=float(np.sum(np.abs(pe)) * dt),
        peak_err_deg=float(np.degrees(np.max(np.abs(pe)))),
        terminal_err_deg=float(np.degrees(abs(pe[-1]))),
        overshoot_deg=max_overshoot_deg,
        settling_time_s=settling_time_s,
        control_effort_kNm_rms=float(np.sqrt(np.mean(ur**2)) / 1000.0),
        saturation_pct=100.0 * sat_steps / max(ctrl_steps, 1),
        payload_kg=m_carried,
        gross_kJ=gross_j / 1000.0,
        gross_exact_kJ=gross_ex_j / 1000.0,
        negative_exact_kJ=neg_ex_j / 1000.0,
        recovered_kJ=0.0,
        loss_kJ=loss_j / 1000.0,
        specific_kJ_per_kg=(gross_ex_j / 1000.0 / m_carried) if m_carried > 0 else float("nan"),
        residual_J=res_j,
        peak_lpm=peak_lpm,
        peak_b1_lpm=peak_b1,
        peak_b2_lpm=peak_b2,
        peak_cyl_bar=peak_cyl_bar,
        peak_swing_bar=peak_swing_bar,
        peak_link_ratio=peak_ratio,
        fuel_opt_g=fuel["optimistic"]["fuel_g"] if "optimistic" in fuel else float("nan"),
        fuel_nom_g=fuel["nominal"]["fuel_g"] if "nominal" in fuel else float("nan"),
        fuel_con_g=fuel["conservative"]["fuel_g"] if "conservative" in fuel else float("nan"),
        fuel_nom_L_h=fuel["nominal"]["fuel_L_per_h"] if "nominal" in fuel else float("nan"),
        ctrl_wall_ms=ctrl_wall_s * 1000.0,
        sim_wall_s=round(time.monotonic() - wall_t0, 2),
    )


SCENARIOS = [
    ("nom_clay", dict(soil="clay")),
    ("nom_sand", dict(soil="sand")),
    ("nom_gravel", dict(soil="gravel")),
    ("clay_proj_fill", dict(soil="clay", fill_mode="projected")),
    ("clay_beta_0p8", dict(soil="clay", beta_gpa=0.8)),
    ("clay_vh_0p006", dict(soil="clay", vh_boom=0.006)),
    ("clay_pay_p300", dict(soil="clay", payload_bias_kg=300.0)),
    ("clay_dist_15kNm", dict(soil="clay", disturb_nm=15000.0)),
    ("clay_noise_s42", dict(soil="clay", noise_q_rad=0.002, noise_qd_rads=0.01, seed=42)),
    ("clay_bdf", dict(soil="clay", method="BDF")),
]


def _worker(job):
    cname, sname, kw = job
    return run_benchmark_case(cname, scenario=sname, **kw)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--out-csv", type=Path, default=DEFAULT_CSV)
    args = parser.parse_args()

    jobs = [(c, s, kw) for s, kw in SCENARIOS for c in ("PD", "PID", "LQR", "ADRC")]
    rows = []
    jsonl = args.out_csv.with_suffix(".jsonl")
    jsonl.write_text("")
    print(f"Launching {len(jobs)} benchmark runs on {args.workers} workers...", flush=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futs = [pool.submit(_worker, j) for j in jobs]
        for fut in as_completed(futs):
            r = fut.result()
            rows.append(r)
            with jsonl.open("a") as fh:
                fh.write(json.dumps(r) + "\n")
            print(
                f"[{r['sim_wall_s']:5.1f}s] {r['scenario']:16s} {r['controller']:4s} "
                f"feas={str(r['strict_feasible']):5s} dual={str(r['dual_feasible']):5s} "
                f"rmse={r['pos_rmse_rad']*1000:5.2f}mrad pk={r['peak_err_deg']:4.2f}deg "
                f"E={r['gross_exact_kJ']:6.2f}kJ fuel={r['fuel_nom_g']:5.2f}g "
                f"Q={r['peak_lpm']:6.2f} B1={r['peak_b1_lpm']:5.1f} B2={r['peak_b2_lpm']:5.1f} "
                f"ctrl={r['ctrl_wall_ms']:4.1f}ms",
                flush=True,
            )
    rows.sort(key=lambda r: (r["scenario"], r["controller"]))
    with args.out_csv.open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"Wrote {len(rows)} rows to {args.out_csv}", flush=True)


if __name__ == "__main__":
    main()
