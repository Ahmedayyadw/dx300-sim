"""Isolated B1 stress experiment. No changes to the historical plant or runner."""

from concurrent.futures import ProcessPoolExecutor

import numpy as np
from omegaconf import OmegaConf
from scipy.integrate import solve_ivp, trapezoid

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_dyn as D
from dx300sim import runlog
from tools.j1_b1 import KINDS, baseline, stress_moves
from tools.j1_checks import write


def sense(x, request, p):
    q, v, u, w = x.reshape(4, 4)
    raw = (F.kvec(q, p) @ (u - q) + p["D"] @ (w - v))[1]
    link = F.spring_torque(q, v, u, w, p)[1]
    lo, hi = F.relief_limits(q, p)
    return raw, link, np.clip(request, lo[1], hi[1]) if p["sat"] else request


def feedback(u, request, applied, scale):
    return u + (applied - request) / scale


def observation(states, t, link, p):
    """Quadrature of boom-row inverse dynamics. Free motion, constant mass per hold."""
    q, v = states[:, :4], states[:, 4:8]

    def impulse(payload):
        par = C.with_payload(p, payload)["P"]
        M = np.array([D.M(a, par)[1] for a in q])
        bias = np.array([(D.h(a, b, par) + D.G(a, par))[1] for a, b in zip(q, v)])
        return np.sum((M[1:] + M[:-1]) * 0.5 * np.diff(v, axis=0)) + trapezoid(bias, t)

    empty = impulse(0)
    scale = impulse(C.PAYLOAD_FULL_KG) - empty
    return scale / C.PAYLOAD_FULL_KG, trapezoid(link, t) - empty


def fit(mass, info, leverage, residual, alpha):
    updated = (1 - alpha) * info + alpha * leverage**2
    if updated == 0:
        return mass, 0.0
    return mass + alpha * leverage * (residual - leverage * mass) / updated, updated


def estimate(states, t, link, p):
    scale, residual = observation(states, t, link, p)
    if abs(scale) <= np.finfo(float).eps:
        raise ValueError("Unobservable payload")
    return residual / scale


def case(job, audit=None, estimator=estimate, factory=None):
    cfg, kind, move, mode, fine = job
    old = baseline(kind, True)[move]
    mass = float(old["payload_kg"])
    if audit is not None:
        mass = audit.initial
    start, target = C.scenarios(**cfg.scenarios)[move]
    p = C.setup(mass, cfg.relief, cfg.plant.boom_losses, cfg.plant.arm_bucket_pins)
    p["relief_cap"] = True
    cfg.ctrl.type = kind
    plant = p
    if audit is not None:
        plant = audit.perturb(p)
    ctrl = C.make_ctrl(p, cfg.ctrl) if factory is None else factory(p)
    q = np.array([0.0, start, np.radians(C.ARM_DEG), np.radians(C.BUCKET_DEG)])
    g = D.G(q, plant["P"])
    u = q + np.linalg.solve(F.kvec(q, p), g)
    x = np.r_[q, np.zeros(4), u, np.zeros(4)]

    def drive(t, y, pp):
        tau = g + pp["Kp"] @ (u - y[8:12]) - pp["Kd"] @ y[12:]
        tau[1] = request
        return tau

    plant["tau_fn"] = drive
    dt = cfg.move.dt
    n = round(dt / fine)
    assert np.isclose(n * fine, dt) and np.isclose(dt, ctrl.dt)
    # Initialize information with one static-equilibrium sensitivity squared.
    info = (dt * (D.G(q, C.with_payload(p, 1)["P"])[1] - D.G(q, C.with_payload(p, 0)["P"])[1])) ** 2
    errors = []
    gaps = []
    work = clip = 0.0
    for i in range(round(cfg.move.T / dt)):
        t0 = i * dt
        if audit is not None and audit.final != mass and np.isclose(t0, cfg.switch_s):
            mass = audit.final
            plant = C.with_payload(plant, mass)
        request = ctrl(x, target, p)
        errors.append(ctrl.m_hat - mass)
        sol = solve_ivp(
            lambda t, y: F.dyn(t, y, plant),
            (t0, t0 + dt),
            x,
            method="Radau",
            t_eval=np.linspace(t0, t0 + dt, n + 1)[1:],
            rtol=cfg.rtol,
            atol=cfg.atol,
        )
        if not sol.success:
            raise RuntimeError(sol.message)
        X = np.vstack([x, sol.y.T])
        t = np.r_[t0, sol.t]
        raw, link, applied = np.array([sense(y, request, plant) for y in X]).T
        work += trapezoid(abs(link * X[:, 5]), t)
        clip += trapezoid((applied != request).astype(float), t)
        gaps.append(abs(np.mean(raw - link)))
        factor = 1.0
        if audit is not None:
            factor = audit.observe(t, X, mass, ctrl.m_hat, request, raw, link, applied, plant, p)
        if mode in ("raw", "transmitted"):
            ctrl.measured(factor * np.mean(raw if mode == "raw" else link))
        elif mode == "weighted":
            a, b = observation(X, t, factor * link, p)
            updated, info = fit(ctrl.m_hat, info, a, b, ctrl.alpha)
            ctrl.m_hat = float(np.clip(updated, 0, 2 * C.PAYLOAD_FULL_KG))
            ctrl.prev = None
        else:
            observed = estimator(X, t, link, p)
            ctrl.m_hat = float(
                np.clip(ctrl.m_hat + ctrl.alpha * (observed - ctrl.m_hat), 0, 2 * C.PAYLOAD_FULL_KG)
            )
            ctrl.prev = None
        if mode in ("applied", "weighted") and kind == "adrc":
            ctrl.u_prev = feedback(ctrl.u_prev, request, trapezoid(applied, t) / dt, ctrl.k_ref)
        x = X[-1]
    work /= 1000
    err = abs(target - x[1]) * p["L"][0] * 100
    return dict(
        controller=kind,
        move=move,
        mode=mode,
        sample_ms=fine * 1000,
        peak_estimate_error_kg=max(abs(np.asarray(errors))),
        rms_estimate_error_kg=np.sqrt(np.mean(np.square(errors))),
        peak_mean_torque_gap_kNm=max(gaps) / 1000,
        command_clip_s=clip,
        absolute_boom_work_kJ=work,
        tip_error_cm=err,
        delta_historical_kJ=work - float(old["E_mech_kJ"]),
        delta_historical_cm=err - float(old["err_boomtip_cm"]),
    )


if __name__ == "__main__":
    cfg = OmegaConf.load("configs/15_flex8dof_pd.yaml")
    del cfg.hydra
    cfg = OmegaConf.merge(cfg, OmegaConf.load("configs/j1_link.yaml"))
    cfg.scenarios = OmegaConf.load("configs/j1_checks.yaml").b1
    cfg.plant.relief_cap = True
    cfg.moves = stress_moves()
    cfg.ctrl.type = "paired"
    cfg.out_csv = "rl/j1_link.csv"
    runlog.set_global_seed(cfg.seed)
    import sys

    weighted = sys.argv[1:] == ["--weighted"]
    name = "weighted" if weighted else "link"
    if weighted:
        cfg.modes = ["weighted"]
        cfg.out_csv = "rl/j1_weighted.csv"
    run = runlog.start_run("j1_" + name, cfg, cfg.seed)
    jobs = [
        (cfg, k, m, v, cfg.fine_s)
        for k in KINDS
        for m in cfg.moves
        for v in cfg.modes
        if v != "applied" or k == "adrc"
    ]
    if weighted:
        jobs.extend((cfg, k, m, "weighted", cfg.refine_s) for k in KINDS for m in cfg.moves)
    else:
        jobs.extend((cfg, "lqr", m, "coupled", cfg.refine_s) for m in cfg.moves)
    with ProcessPoolExecutor(max_workers=cfg.workers) as pool:
        rows = list(pool.map(case, jobs))
    write(name, rows)
    if weighted:
        run.finish(
            {"cases": len(rows), "peak_kg": float(max(r["peak_estimate_error_kg"] for r in rows))}
        )
        sys.exit(0)
    run.finish(
        {
            "cases": len(rows),
            "max_raw_delta_kJ": float(
                max(abs(r["delta_historical_kJ"]) for r in rows if r["mode"] == "raw")
            ),
        }
    )
