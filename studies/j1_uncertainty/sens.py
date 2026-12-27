#!/usr/bin/env python3
# ruff: noqa: E501, E402, E731
"""J1 uncertainty study on the frozen plant (tag j1-freeze-v1). No model file is changed: inputs are replaced in memory.

    sens.py --root REPO --out DIR --check          frozen code present, nominal case reproduces the frozen numbers
    sens.py --root REPO --out DIR --workers 4      run everything, resumable: the same command continues
    sens.py --root REPO --out DIR --limit 20       only the next 20 cases
Stages: 1 pump fix and load, 2 uncertain inputs on both paths, 3 one input at a time and time factor.
Ranges are JUDGEMENT bounds, not measured spreads. A share of cases is not a probability. SIMULATED estimates.
"""

import os

for _n in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[_n] = "1"
import argparse
import itertools
import json
import math
import signal
import subprocess
import sys
import tempfile
import time
import types
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

SEED, N_SAMPLE, N_FIRST, N_TIMING, TIMEOUT_S = 20261226, 256, 128, 32, 1800
SOILS = ("clay", "gravel", "sand")
F_MAIN, F_TIMING = 1.12, (1.35,)
FROZEN = {
    "clay": (
        409.8960514463007,
        623.2362673937553,
        481.3461463083443,
    ),  # gross kJ, payload kg, peak L/min
    "gravel": (385.4211022752729, 620.7770954858931, None),
    "sand": (346.67415151993515, 618.1741209504834, 493.17),
}

# name: (low, nominal, high, unit, group). s = scale, d = shift.
SCALARS = {
    "soil.density_s": (0.90, 1, 1.10, "x", "soil density"),
    "soil.strength_s": (
        0.50,
        1,
        1.50,
        "x cohesion and adhesion (clay only: zero in sand, gravel)",
        "soil strength",
    ),
    "soil.phi_d": (-4.0, 0, 4.0, "deg", "soil strength"),
    "soil.delta_d": (-4.0, 0, 4.0, "deg", "soil strength"),
    "soil.penetration_s": (0.50, 1, 1.50, "x", "penetration"),
    "mass.boom_s": (0.90, 1, 1.10, "x", "masses"),
    "mass.arm_s": (0.85, 1, 1.15, "x", "masses"),
    "mass.bucket_s": (0.80, 1, 1.20, "x", "masses"),
    "com.boom_s": (0.90, 1, 1.10, "x", "centres of mass"),
    "com.arm_s": (0.85, 1, 1.15, "x", "centres of mass"),
    "com.bucket_s": (0.85, 1, 1.15, "x", "centres of mass"),
    "oil.bulk_modulus_s": (0.60, 1, 1.20, "x", "oil stiffness"),
    "supply.efficiency": (0.75, 0.85, 0.92, "-", "pump supply"),
    "supply.aux_kw": (5.0, 10.0, 15.0, "kW", "pump supply"),
}
PIN_MM = 25.0
AB = ("B2", "B3", "C1", "C2", "C3", "C4", "E1", "D1")
PINS = {
    f"pin.{n}.{a}": (-PIN_MM, 0, PIN_MM, "mm", "pins arm/bucket" if n in AB else "pins boom")
    for n in ("Bpin", "Cref", *AB)
    for a in "rz"
}
FACTORS = {**SCALARS, **PINS, "dummy": (0, 0.5, 1, "-", "dummy")}
NOMINAL = {k: float(v[1]) for k, v in FACTORS.items()}


def sample():
    from scipy.stats import qmc

    u = qmc.Sobol(d=len(FACTORS), scramble=True, seed=SEED).random(N_SAMPLE)
    lo, hi = (np.array([v[i] for v in FACTORS.values()], float) for i in (0, 2))
    return lo + u * (hi - lo)


PATHS = {
    "frozen": {},
    "deep": {"dig_boom_deg": -10.0, "target_kg": 1000.0},
}  # deep: boom 5 deg lower at the end of the cut


def cases(part="laptop"):
    """Run order: a stop at any time leaves a complete smaller design. part "colab" = the second half of the samples."""
    pts, out, seen, names = sample(), [], set(), list(FACTORS)

    def add(design, stage, soil, f, values, tag, path="frozen", **extra):
        c = dict(
            id=f"{design}/{path}/{soil}/f{f:g}/{tag}",
            design=design,
            stage=stage,
            path=path,
            soil=soil,
            factor=f,
            values=values,
            **{**PATHS[path], **extra},
        )
        key = json.dumps(
            {
                k: c.get(k)
                for k in ("soil", "factor", "values", "dig_boom_deg", "target_kg", "exit_s")
            },
            sort_keys=True,
        )
        if key not in seen:  # the same run under two names is done once
            seen.add(key)
            out.append(c)

    row = [dict(zip(names, map(float, p))) for p in pts]
    for s in SOILS:
        add("nominal", 1, s, F_MAIN, NOMINAL, "0")
    if part == "colab":
        for i, path, s in itertools.product(range(N_FIRST, N_SAMPLE), PATHS, SOILS):
            add("sample", 9, s, F_MAIN, row[i], f"{i:04d}", path)
        return out
    for path, f, e, s in itertools.product(
        PATHS, (1.12, 1.16, 1.2, 1.3), (None, 3.5, 4.5, 6.0), SOILS
    ):
        add(
            "design",
            1,
            s,
            f,
            NOMINAL,
            "auto" if e is None else f"exit{e:g}",
            path,
            **({} if e is None else {"exit_s": e}),
        )
    for kg, s in itertools.product((400.0, 620.0, 800.0, 1200.0), SOILS):
        add("payload", 1, s, F_MAIN, NOMINAL, f"{kg:g}kg", "deep", target_kg=kg)
    for i, path, s in itertools.product(range(N_FIRST), PATHS, SOILS):
        add("sample", 2, s, F_MAIN, row[i], f"{i:04d}", path)
    for k, end, s in itertools.product(SCALARS, (0, 2), SOILS):
        add(
            "oat",
            3,
            s,
            F_MAIN,
            {**NOMINAL, k: float(FACTORS[k][end])},
            f"{k}/{'low' if end == 0 else 'high'}",
        )
    for k, end in itertools.product(PINS, (0, 2)):
        add(
            "oat",
            3,
            "clay",
            F_MAIN,
            {**NOMINAL, k: float(FACTORS[k][end])},
            f"{k}/{'low' if end == 0 else 'high'}",
        )
    for i, f, s in itertools.product(range(N_TIMING), F_TIMING, SOILS):
        add("timing", 3, s, f, row[i], f"{i:04d}")
    return out


# --- model ------------------------------------------------------------------------------------------------------------
G = {}


def load(root):
    """Import the frozen model once per process. torch and SB3 are imported by it but not used here."""
    if G:
        return
    os.chdir(root)
    sys.path.insert(0, str(root))
    for name, attrs in (("torch", ("Tensor",)), ("stable_baselines3", ("SAC",))):
        m = types.ModuleType(name)
        for a in attrs:
            setattr(m, a, type(a, (), {}))
        sys.modules[name] = m
    os.environ.setdefault("MPLBACKEND", "Agg")
    from dx300sim import bucket_soil as B
    from dx300sim import flex8dof as F
    from dx300sim import soil as S
    from tools import j1_retime as R

    for name in ("torch", "stable_baselines3"):  # scipy looks for torch in sys.modules
        del sys.modules[name]
    G.update(
        B=B,
        F=F,
        S=S,
        R=R,
        params=F.params,
        demand=R.pump_demand,
        soils=dict(S.SOILS),
        pen=dict(B.SIGMA_PEN_PA),
    )


def table(fn, ref, p, hi=math.inf):
    """Length and lever over +-100 deg as flex8dof.params builds them, cut where moved pins cannot close the linkage."""
    qq = ref + np.radians(np.arange(-100.0, 100.0001, 0.05))
    qq = qq[qq <= hi]
    vals = np.full((len(qq), 2), np.nan)
    for i, v in enumerate(qq):
        try:
            vals[i] = fn(v, p)
        except ValueError:
            pass
    ok, mid = np.isfinite(vals[:, 0]), int(np.argmin(abs(qq - ref)))
    a = b = mid
    while a > 0 and ok[a - 1]:
        a -= 1
    while b < len(qq) - 1 and ok[b + 1]:
        b += 1
    return qq[a : b + 1], vals[a : b + 1]


def patched_params(v):
    from scipy.interpolate import CubicSpline

    F = G["F"]

    def params(*args, **kw):
        p = G["params"](*args, **kw)
        p["m"] = p["m"] * [v["mass.boom_s"], v["mass.arm_s"], v["mass.bucket_s"]]
        p["Ic"] = p["m"] * p["L"] ** 2 / 12
        p["lc"] = p["lc"] * [v["com.boom_s"], v["com.arm_s"], v["com.bucket_s"]]
        p["beta"] = p["beta"] * v["oil.bulk_modulus_s"]
        k = p["k"] * v["oil.bulk_modulus_s"]
        p["k"], p["K"] = k, np.diag(k)
        move = lambda n: np.array([v[f"pin.{n}.r"], v[f"pin.{n}.z"]]) / 1000
        before = np.linalg.norm(p["Cref"] - p["Bpin"])
        p["Bpin"], p["Cref"] = p["Bpin"] + move("Bpin"), p["Cref"] + move("Cref")
        p["Lclosed"] += (
            np.linalg.norm(p["Cref"] - p["Bpin"]) - before
        )  # same rod extension in the drawing pose
        g = p["pins_ab"] = dict(p["pins_ab"])
        for n in AB:
            g[n] = tuple(float(x) for x in np.array(g[n]) + move(n))
        g["L3_closed"] = (
            F.arm_cyl(g["q3_ref"], p)[0] - p["cyl"][1, 2] / 2
        )  # as params(): drawing pose = mid stroke
        g["L4_closed"] = F.bucket_cyl(g["q4_ref"], p)[0] - p["cyl"][2, 2] / 2
        sig = F._pin_signature(g)
        if G.get("tab_for") != sig:
            G["tabs"] = {}
            for key, fn, ref, hi in (
                ("tab3", F.arm_cyl, g["q3_ref"], math.inf),
                ("tab4", F.bucket_cyl, g["q4_ref"], np.deg2rad(p["q4_lim_deg"][1])),
            ):
                qq, vals = table(fn, ref, p, hi)
                F._SPLINES[key] = CubicSpline(qq, vals[:, 0], extrapolate=False)
                G["tabs"][key] = (qq, vals[:, 0].copy(), vals[:, 1].copy())
            G["tab_for"] = sig
        g.update(G["tabs"])
        g["tab_signature"] = sig
        fd = F.fd
        p["P"] = fd.params_vector(p)  # from here on: the same lines as flex8dof.params
        p["tau0"] = fd.G(p["q0"], p["P"])
        p["th0"] = p["q0"] + np.linalg.solve(F.kvec(p["q0"], p), p["tau0"])
        M0 = fd.M(p["q0"], p["P"])
        p["D"] = np.diag(2 * 0.05 * np.sqrt(k * np.diag(M0)))
        p["Kp"] = 0.5 * p["K"]
        p["Kd"] = np.diag(2 * 0.9 * np.sqrt(np.diag(p["Kp"]) * (np.diag(p["J"]) + np.diag(M0))))
        return p

    return params


def simulate(case):
    from dataclasses import replace

    v, R = case["values"], G["R"]
    G["F"].params = patched_params(v)
    for key, s in G["soils"].items():
        G["S"].SOILS[key] = replace(
            s,
            rho=s.rho * v["soil.density_s"],
            c=s.c * v["soil.strength_s"],
            ca=s.ca * v["soil.strength_s"],
            phi_deg=s.phi_deg + v["soil.phi_d"],
            delta_deg=s.delta_deg + v["soil.delta_d"],
        )
        G["B"].SIGMA_PEN_PA[key] = G["pen"][key] * v["soil.penetration_s"]
    flows = []

    def demand(q, speed, torque, p, *a, **k):
        d = G["demand"](q, speed, torque, p, *a, **k)
        if np.any(torque):  # zero torque: planning of the exit move, not the simulated motion
            flows.append([*d["branch_lpm"], speed[1] < 0])
        return d

    R.pump_demand = demand
    cfg = R.retime_config()
    cfg.soil = case["soil"]
    if "dig_boom_deg" in case:  # lower the boom during the cut: a deeper path that can fill more
        from omegaconf import OmegaConf

        c = OmegaConf.load(cfg.reference_file)
        c.waypoints[1].q_deg[1] = case["dig_boom_deg"]
        path = Path(tempfile.gettempdir()) / f"j1sens_reference_{case['dig_boom_deg']:g}.yaml"
        part = path.with_suffix(f".{os.getpid()}")
        OmegaConf.save(c, part)
        part.replace(path)
        cfg.reference_file = str(path)
    ref = R.RetimedReference(
        R.CycleEnv(cfg).ref, factor=case["factor"], segments=("dig", "lift_swing")
    )
    r, trace = R.simulate_cycle(  # flags of runs/j1-freeze2-20261220/run.sh
        cfg,
        ref,
        cartesian=True,
        contact_parts=4,
        supply=R.strict_supply(v["supply.efficiency"], v["supply.aux_kw"], share=True),
        target_payload_kg=case.get("target_kg", 620.0),
        record_trace=True,
        stop_ramp_s=None,
        diagnose_strict=True,
        soil_after_stop=True,
        exit_phase="curl",
        exit_s=case.get("exit_s", "auto"),
        handover="bumpless",
        post_stop_mode="rhs",
        fill_stop="predictive",
    )
    log = np.array(flows)
    q, down = log[:, :4], log[:, 4] > 0  # swing, boom, arm, bucket; boom going down
    t = trace["t_s"]
    if len(t) != len(q):
        raise RuntimeError("flow log and time grid differ")
    stop, window = r.get("fill_stop_s"), r.get("curl_exit_window_s")
    part = np.where(
        t <= (stop or 0), "dig", np.where(t <= (window or [0, 0])[1], "curl_exit", "rest")
    )
    w = (
        0,
        0.25,
        0.5,
        0.75,
        1,
    )  # part of boom and arm flow taken from pump 2; swing on pump 1, bucket on pump 2 (ASSUMED)
    bank = {
        f"{b:g},{a:g}": float(np.maximum(q @ [1, 1 - b, 1 - a, 0], q @ [0, b, a, 1]).max())
        for b in w
        for a in w
    }
    free = float(
        np.maximum(q.sum(1) / 2, np.maximum(q[:, 0], q[:, 3])).max()
    )  # split chosen anew at every instant: lower bound
    # shop manual: boom down and bucket on pump 2 only, swing on pump 1 only, boom up and arm on both (oil reuse left out)
    p2 = q[:, 3] + np.where(down, q[:, 1], 0)
    manual = np.maximum(q.sum(1) / 2, np.maximum(q[:, 0], p2))
    keep = (
        "payload_kg",
        "gross_kJ",
        "negative_kJ",
        "loss_kJ",
        "residual_J",
        "cycle_s",
        "peak_lpm",
        "peak_powered_lpm",
        "peak_ind_kw",
        "peak_link_ratio",
        "strict_error",
        "feasible",
        "strict_feasible",
        "exit_applied",
        "fill_stop_s",
        "soil_exit_s",
        "surface_crossings",
        "clipped_samples",
        "peak_boom_deg",
        "target_reached",
        "predicted_reached",
        "actuator_work_kJ",
        "actuator_negative_kJ",
    )
    if case.get("trace_dir"):
        R.write_trace_csv(trace, Path(case["trace_dir"]) / (case["id"].replace("/", "_") + ".csv"))
    out = {k: r.get(k) for k in keep}
    out.update(
        phase_peak_lpm={
            k: q[part == k].max(0).tolist()
            for k in ("dig", "curl_exit", "rest")
            if np.any(part == k)
        },
        bucket_over_s=float(np.sum(np.diff(t)[q[1:, 3] > 247.0])),
        branch_peak_lpm=q.max(0).tolist(),
        bank_peak_lpm=bank,
        bank_free_lpm=free,
        bank_manual_lpm=float(manual.max()),
        bank_manual_phase=[str(part[int(manual.argmax())]), bool(down[int(manual.argmax())])],
        bank_manual_over_s=float(np.sum(np.diff(t)[manual[1:] > 247.0])),
        segment_peak_lpm={k: s["peak_lpm"] for k, s in r["segments"].items()},
        min_share=r["share"]["min_scale"],
    )
    return out


def job(root, case):
    start = time.perf_counter()

    def late(*_):
        raise TimeoutError(f"over {TIMEOUT_S} s")

    signal.signal(signal.SIGALRM, late)
    signal.alarm(TIMEOUT_S)
    try:
        load(root)
        res = simulate(case)
        res["status"] = "ok" if not res["strict_error"] and res["exit_applied"] else "incomplete"
    except Exception as e:  # noqa: BLE001  a failed case is a result
        res = dict(status="error", error=f"{type(e).__name__}: {e}")
    finally:
        signal.alarm(0)
    return {**case, **res, "wall_s": round(time.perf_counter() - start, 1)}


def frozen_code(root):
    git = lambda *a: subprocess.run(["git", "-C", str(root), *a], capture_output=True, text=True)
    r = git("diff", "--stat", "j1-freeze-v1", "--", "dx300sim", "tools", "configs")
    return (r.returncode == 0 and not r.stdout.strip()), (r.stdout + r.stderr).strip()


def compare(rows):
    ok = True
    for r in rows:
        if r["status"] != "ok":
            print(f"{r['soil']}: {r}")
            ok = False
            continue
        g, m, q = FROZEN[r["soil"]]
        e = [
            abs(r["gross_kJ"] / g - 1),
            abs(r["payload_kg"] / m - 1),
            0 if q is None else abs(r["peak_lpm"] - q) / q,
        ]
        good = e[0] < 1e-4 and e[1] < 1e-4 and e[2] < 1e-4
        ok &= good
        print(
            f"{r['soil']:7} work {r['gross_kJ']:.4f} kJ (frozen {g:.4f})  payload {r['payload_kg']:.4f} kg ({m:.4f})  peak {r['peak_lpm']:.2f} L/min  {r['wall_s']} s  {'SAME' if good else 'DIFFERENT'}"
        )
    return ok


def main():
    a = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    a.add_argument("--root", type=Path, required=True)
    a.add_argument("--out", type=Path, required=True)
    a.add_argument("--workers", type=int, default=4)
    a.add_argument("--limit", type=int)
    a.add_argument("--part", choices=("laptop", "colab"), default="laptop")
    a.add_argument(
        "--traces",
        help="also write motion traces of the cases of --only into this folder, results are not stored",
    )
    a.add_argument("--only", help="run only cases whose id contains this text")
    a.add_argument("--check", action="store_true")
    a.add_argument("--ready", action="store_true", help="only look: frozen code there, model loads")
    a = a.parse_args()
    a.root, a.out = a.root.resolve(), a.out.resolve()
    a.out.mkdir(parents=True, exist_ok=True)
    same, text = frozen_code(a.root)
    if not same:
        print("STOP: the code is not the frozen J1 code:\n" + text)
        return 1
    if a.ready:
        load(a.root)
        print(
            f"frozen J1 code found, {len(cases())} cases planned, about {len(cases()) * 95 / a.workers / 3600:.1f} h"
        )
        return 0
    todo = cases(a.part)
    if a.traces:
        chosen = [
            dict(c, trace_dir=str(Path(a.traces).resolve()))
            for c in todo
            if c["id"] in a.only.split(",")
        ]
        with ProcessPoolExecutor(a.workers) as pool:
            rows = list(pool.map(job, [a.root] * len(chosen), chosen))
        for r in rows:
            print(
                r["id"], r["status"], r.get("error") or "", round(r.get("gross_kJ") or 0, 3), "kJ"
            )
        return 0 if rows and all(r["status"] == "ok" for r in rows) else 1
    plan = json.dumps(
        dict(
            seed=SEED,
            part=a.part,
            paths=PATHS,
            tag="j1-freeze-v1",
            factors=FACTORS,
            sizes=[N_FIRST, N_SAMPLE, N_TIMING],
            cases=len(todo),
        ),
        indent=1,
    )
    if (a.out / "plan.json").exists() and (a.out / "plan.json").read_text() != plan:
        print("STOP: this folder holds results of another plan")
        return 1
    (a.out / "plan.json").write_text(plan)
    file, done = a.out / "cases.jsonl", {}
    if file.exists():
        raw = file.read_text()
        for line in raw.splitlines():
            try:
                r = json.loads(line)
                if r["design"] != "nominal" or r["status"] == "ok":  # a failed check is repeated
                    done[r["id"]] = r
            except ValueError:  # half a line after a power cut
                pass
        if raw and not raw.endswith("\n"):
            file.write_text("".join(json.dumps(r) + "\n" for r in done.values()))
    done = {
        c["id"]: done[c["id"]]
        for c in todo
        if c["id"] in done
        and np.allclose(
            [done[c["id"]]["values"][k] for k in FACTORS],
            [c["values"][k] for k in FACTORS],
            rtol=1e-9,
        )
    }  # same inputs, not only the same name
    nominal = [c for c in todo if c["design"] == "nominal"]
    with ProcessPoolExecutor(a.workers) as pool, open(file, "a") as f:

        def run(batch):
            if not batch:
                return []
            started, rows = time.time(), []
            futures = {pool.submit(job, a.root, c): c for c in batch}
            for n, fut in enumerate(as_completed(futures), 1):
                r = fut.result()
                rows.append(r)
                f.write(json.dumps(r) + "\n")
                f.flush()
                left = (time.time() - started) / n * (len(batch) - n) / 3600
                print(
                    f"{time.strftime('%H:%M')} {n}/{len(batch)} {r['id']} {r['status']} {r['wall_s']} s, about {left:.1f} h left",
                    flush=True,
                )
            return rows

        first = [done.get(c["id"]) for c in nominal]
        if None in first:
            first = run([c for c in nominal if c["id"] not in done]) + [r for r in first if r]
        if not compare(first):
            print("STOP: the nominal cases do not give the frozen J1 numbers..")
            return 1
        print("nominal cases give the frozen J1 numbers")
        if a.check:
            return 0
        rest = [
            c
            for c in todo
            if c["id"] not in done
            and c["design"] != "nominal"
            and (not a.only or a.only in c["id"])
        ]
        print(f"{len(rest)} cases to run, {len(done)} were there already", flush=True)
        if a.limit or a.only:
            run(rest[: a.limit])
            return 0
        for stage in sorted(
            {c["stage"] for c in todo}
        ):  # each stage is a complete result, a marker file says so
            run([c for c in rest if c["stage"] == stage])
            (a.out / f".stage{stage}").write_text(time.strftime("%F %T\n"))
    if a.limit is None:
        (a.out / ".finished").write_text(time.strftime("%F %T\n"))
        print("ALL CASES FINISHED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
