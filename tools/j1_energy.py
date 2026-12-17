"""Loaded cycle ledger. Evaluate both sides of every held-input boundary."""

from concurrent.futures import ProcessPoolExecutor

import numpy as np
from scipy.integrate import trapezoid

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_cycle as Y
from dx300sim import flex8dof_dyn as fd
from dx300sim import soil as S
from tools.j1_checks import CFG, setup, start, write


def ledger_drive(t, x, p, tau):
    """Replay the recorded command through the plant's actual supply and loss law."""
    replay = dict(p, tau_fn=lambda *_: tau)
    power, loss = F.drive_power(t, x, replay)
    return power, loss.sum(), F.actuator_torque(t, x, replay)


def storage(x, p, *, conservative=True):
    if conservative and p.get("sat") and p.get("relief_cap"):
        raise ValueError("Clipped spring has no conservative quadratic storage law")
    q, v, u, w = x.reshape(4, 4)
    sn = np.sin(np.cumsum(q[1:]))
    z = p["z0"] + np.r_[0, np.cumsum(p["L"] * sn)[:-1]] + p["lc"] * sn
    return (v @ fd.M(q, p["P"]) @ v + w @ p["J"] @ w + (u - q) @ F.kvec(q, p) @ (u - q)) / 2 + p[
        "g"
    ] * (p["m"] @ z)


def alternative(contact):
    s = contact.soil
    for i, a in enumerate(contact.al):
        factors = []
        for b in np.linspace(5, 85, 400):
            n = S.n_factors(*np.radians([a, b, s.phi_deg, s.delta_deg]))
            if b + s.phi_deg < 130 and n[0] > 0:
                factors.append(n)
        ng, nc, na, _ = min(factors)
        d = contact.dp
        contact.P[i] = contact.width * d * (s.rho * S.G * d * ng + s.c * nc + s.ca * na)


class Recorded:
    """Record only actual sampled calls. During stiff digging there are none."""

    def __init__(self, ctrl):
        self.ctrl = ctrl
        if hasattr(ctrl, "dt"):
            self.dt = ctrl.dt
        if hasattr(ctrl, "applied"):
            self.applied = ctrl.applied
        self.commands = []
        self.actuator_loop = ctrl.actuator_loop

    def reset(self):
        self.commands.clear()
        if hasattr(self.ctrl, "reset"):
            self.ctrl.reset()

    def boom(self, *args):
        self.commands.append(self.ctrl.boom(*args))
        return self.commands[-1]


def cycle(case, controller=None):
    key, variant, setting = case
    p, ref, ctrl, sim = setup("24_flex8dof_cycle_fast", setting)
    p.update(elastic_gradient=True, nominal_control=True, strict_geometry=True)
    contact = B.SoilContact(key) if key != "none" else None
    if variant == "gamma":
        alternative(contact)
    fine = min(CFG.fine_s)
    m = round(sim.dt / fine)
    assert np.isclose(m * fine, sim.dt)
    if controller == "adrc":
        ctrl = Y.CycleADRC(p)
    elif controller == "lqr":
        ctrl = Y.CycleLQR(p)
    elif controller == "ct":
        from tools.j1_ct import ComputedBoom

        ctrl = ComputedBoom(ctrl, ref, sim.dt)
    elif controller not in (None, "pd"):
        raise ValueError(controller)
    recorder = Recorded(ctrl)
    h = Y.run_cycle(p, ref, recorder, sim.dt, fine, 4, contact, ("dig",))
    t = h["t"]
    X = np.column_stack([h[k] for k in ("q", "qd", "th", "thd")])
    K = np.array([np.diag(F.kvec(q, p)) for q in h["q"]])
    delta = h["th"] - h["q"]
    held = iter(recorder.commands)
    steps = []
    telemetry = []
    log = iter(contact.log) if contact else None
    for i in range(0, len(t) - 1, m):
        k = i // m
        j = i + m
        t0 = k * sim.dt
        payload = h["payload"][i + 1]
        pp = C.with_payload(p, payload)
        qr, vr = ref(t0)
        dig = ref.segment_at(t0 + 1e-9)["name"] == "dig"
        boom = Y.CyclePD.boom(ctrl, X[i], qr, vr, Y.controller_plant(pp)) if dig else next(held)
        ext = np.zeros(4)
        load = next(log) if dig and log is not None else {}
        if load:
            ext[1:] = B.kin(X[i, :4], p)[2].T @ [load["Fr"], load["Fz"]]
        jump = storage(X[i], pp) - storage(X[i], C.with_payload(p, h["payload"][i]))
        steps.append(
            dict(
                t=t0,
                payload=payload,
                dig=int(dig),
                boom=boom,
                arm_ext=ext[2],
                boom_ext=ext[1],
                bucket_ext=ext[3],
                Fr=load.get("Fr", 0),
                Fz=load.get("Fz", 0),
                soil_N=load.get("F_tot", 0),
                depth_m=load.get("d", 0),
                mass_J=jump,
                soil_J=ext @ (X[j, :4] - X[i, :4]),
            )
        )
        for n in range(i, j + 1):
            q, v, u, w = X[n].reshape(4, 4)
            tau = ctrl.actuator_loop(t[n], X[n], Y.controller_plant(pp), ref)
            if not dig:
                tau[1] = boom
            power, loss, applied = ledger_drive(t[n], X[n], pp, tau)
            drive = power.copy()
            drive[1] -= loss
            damp = w @ p["B"] @ w + (w - v) @ p["D"] @ (w - v)
            transmitted = (K[n] * (u - q) + p["D"] @ (w - v)) * v
            telemetry.append(
                [
                    np.maximum(power, 0).sum(),
                    np.maximum(-power, 0).sum(),
                    loss,
                    damp,
                    np.maximum(drive, 0).sum(),
                    np.maximum(-drive, 0).sum(),
                    np.maximum(transmitted, 0).sum(),
                    np.maximum(-transmitted, 0).sum(),
                    float(np.any(applied != tau)),
                ]
            )
    assert next(held, None) is None
    data = np.array(telemetry).reshape(len(steps), m + 1, -1)
    change = storage(X[-1], C.with_payload(p, h["payload"][-1])) - storage(
        X[0], C.with_payload(p, h["payload"][0])
    )
    soil = sum(a["soil_J"] for a in steps)
    mass = sum(a["mass_J"] for a in steps)
    if controller is None and key == "clay" and variant == "total" and setting == CFG.swing_bar[0]:
        write("clay_inputs_v2", steps)
        # Full resolution for local visualization / MATLAB comparison only.
        np.savez(
            "runs/j1_clay_v2.npz",
            t=t,
            X=X,
            pressure=h["pressure_bar"],
            tip=h["tip"],
            power=data[:, :-1, :].reshape(-1, data.shape[-1]),
            payload=h["payload"],
        )
    rows = []
    for dt in CFG.fine_s:
        stride = round(dt / fine)
        assert m % stride == 0 and np.isclose(dt, stride * fine)
        positive, negative, loss, damp, drive, back, link, ret, clip = trapezoid(
            data[:, ::stride, :], dx=dt, axis=1
        ).sum(axis=0)
        e = delta[::stride]
        param = np.sum(np.diff(K[::stride], axis=0) * (e[:-1] ** 2 + e[1:] ** 2) / 4)
        residual = positive - negative - loss - damp + soil + mass - change
        pressure = np.abs(h["pressure_bar"][::stride])
        rows.append(
            dict(
                soil=key,
                objective=variant,
                setting_bar=setting,
                output_ms=dt * 1000,
                payload_kg=max(h["payload"]),
                peak_soil_kN=max(a["soil_N"] for a in steps) / 1000,
                max_cylinder_bar=pressure[:, :3].max(),
                max_swing_bar=pressure[:, 3].max(),
                clipping_s=clip,
                over_limit_s=trapezoid(
                    np.any(pressure > np.array([p["relief"] / 1e5] * 3 + [setting]), axis=1).astype(
                        float
                    ),
                    dx=dt,
                ),
                input_kJ=positive / 1000,
                negative_kJ=negative / 1000,
                loss_kJ=loss / 1000,
                damping_kJ=damp / 1000,
                drive_kJ=positive / 1000,
                post_loss_drive_kJ=drive / 1000,
                back_kJ=negative / 1000,
                post_loss_back_kJ=back / 1000,
                link_kJ=link / 1000,
                link_return_kJ=ret / 1000,
                soil_kJ=soil / 1000,
                mass_kJ=mass / 1000,
                stored_change_kJ=change / 1000,
                stiffness_kJ=param / 1000,
                residual_kJ=residual / 1000,
                error_pct=100 * abs(residual) / positive,
                numerical_pct=100 * abs(residual) / positive,
                passed=bool(abs(residual) <= 0.01 * positive),
            )
        )
    if controller:
        for row in rows:
            row.update(
                controller=controller,
                peak_boom_deg=np.degrees(np.abs(h["q"][:, 1] - h["q_ref"][:, 1])).max(),
                peak_B3_kN=np.nanmax(h["pins_kN"]["B3"]),
                peak_A_kN=np.nanmax(h["pins_kN"]["A"]),
            )
    return rows


if __name__ == "__main__":
    run = start("l25_v2")
    cases = [(s, "total", p) for s in CFG.soils for p in CFG.swing_bar] + [
        ("none", "total", 275),
        ("clay", "gamma", 275),
    ]
    with ProcessPoolExecutor(max_workers=4) as pool:
        rows = [row for group in pool.map(cycle, cases) for row in group]
    write("l25_v2", rows)
    run.finish(dict(cases=len(cases), max_error_pct=float(max(r["error_pct"] for r in rows))))
