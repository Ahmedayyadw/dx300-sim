"""Trajectory retiming and strict shared-supply verification for the DX300 cycle.

Preserves the 18 s reference (configs/24_flex8dof_cycle_fast.yaml) as the failing
control. Constructs separate stretched references, recomputes full closed-loop
dynamics (with soil contact and optional pose-updated Cartesian tip force), and
screens both pooled (494 L/min) and provisional dual-bank (2 x 247 L/min) limits.
Diagnostic only; does not modify historical configs or committed CSVs.
"""

import argparse
import copy
import json
import time
import traceback
from pathlib import Path

import numpy as np
from omegaconf import OmegaConf
from scipy.integrate import solve_ivp, trapezoid

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_cycle as Y
from dx300sim import flex8dof_pins as P
from dx300sim import j1_controllers as J1C
from dx300sim.j1_cycle_env import CycleEnv
from dx300sim import j1_hydraulics as H
from dx300sim.j1_hydraulics import PROVISIONAL_CONFLUENCE, pump_demand
from tools.j1_duty import excess
from tools.j1_energy import storage
from tools.j1_protocol import config
from tools.j1_screen import NET_KW

SOILS = ("clay", "sand", "gravel")
S_G = B.S.G
TRACE_AXES = ("swing", "boom", "arm", "bucket")  # state order x[0:4]
# docs/j1/simscape_trace_spec.md: one row per output sample
TRACE_COLUMNS = (
    ["t_s"]
    + [f"q_{a}_rad" for a in TRACE_AXES]
    + [f"qd_{a}_rad_s" for a in TRACE_AXES]
    + [f"tau_{a}_Nm" for a in TRACE_AXES]
    + ["soil_Fr_N", "soil_Fz_N", "tip_r_m", "tip_z_m", "piv_r_m", "piv_z_m", "payload_kg", "segment"]
)


def retime_config():
    """Protocol config plus the opt-in retiming settings in configs/27_j1_protocol_v2.yaml."""
    return OmegaConf.merge(config(), OmegaConf.load("configs/27_j1_protocol_v2.yaml"))


def strict_supply(eff, aux_kw, share=False, flow_prop=False):
    """Shared pooled supply limit used by the strict CLI and tests.

    share=True scales actuator flows to the pooled cap (negative flow control + HP regulation)
    instead of rejecting; the key is added only then, so the default dict is unchanged.
    Share mode is first-order and computed after the run: the trajectory is NOT slowed, _limit_power
    still caps torque, and energy and payload come from the full-speed motion. Any sub-step with
    served_ratio < 1 makes strict_feasible False.
    flow_prop=True limits actuator speeds inside the plant instead (closed loop, proportional to the
    reference speeds); served_ratio then reflects shaft power only."""
    supply = dict(shaft_kw=NET_KW, efficiency=eff, auxiliary_kw=aux_kw, reject_shortfall=True)
    if share:
        supply["shortfall"] = "share"
    if flow_prop:
        supply["shortfall"] = "flow_prop"
    return supply


def share_time_lost(t, served_ratio):
    """First-order time penalty from flow sharing on one interval, computed after the run.

    If every actuator runs at scale s(t) <= 1 of its demand, the same motion would take ~1/s longer.
    Returns (integral of (1/s - 1) dt [s], min s). The trajectory is NOT slowed: this does not feed
    back into dynamics, _limit_power still caps torque, and energy and payload come from the full-speed motion."""
    s = np.asarray(served_ratio, float)
    t = np.asarray(t, float)
    if s.size < 2:
        return 0.0, float(s.min()) if s.size else 1.0
    return float(trapezoid(1.0 / s - 1.0, t)), float(s.min())


CURL_MARGIN_DEG = 0.2  # keep the bucket this far inside the strict-geometry curl limit


def _strict_ok(q, p):
    try:
        F.kvec(q, p)
    except ValueError:
        return False
    return True


def curl_exit_pose(q_stop, z_surf, clearance_m, p):
    """Exit pose after the fill stop: bucket to the reachable curl limit, then boom raised until the tip
    reaches z_surf + clearance_m. Arm and swing stay at the stop pose (ASSUMPTION: boom-only lift).

    Returns (q_exit, bucket_limit_rad). The bucket limit is found by bisection on strict geometry
    (F.kvec raises outside the cylinder stroke); the pose sits CURL_MARGIN_DEG inside it.
    Raises ValueError if the stop pose is not strict-feasible or the boom cannot reach the clearance."""
    ps = dict(p, strict_geometry=True)
    q = np.asarray(q_stop, float).copy()
    if not _strict_ok(q, ps):
        raise ValueError("Stop pose is outside strict geometry")
    lo, hi = float(q[3]), float(np.radians(-90.0))
    if _strict_ok(np.r_[q[:3], hi], ps):
        raise ValueError("Bucket curl limit not found above -90 deg")
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if _strict_ok(np.r_[q[:3], mid], ps):
            lo = mid
        else:
            hi = mid
    qc = np.r_[q[:3], lo + np.radians(CURL_MARGIN_DEG)]
    if not _strict_ok(qc, ps):
        raise ValueError("Curl pose with margin is outside strict geometry")
    target_z = float(z_surf) + float(clearance_m)

    def tip_z(qq):
        return float(B.kin(qq, ps)[0][1])

    if tip_z(qc) >= target_z:
        return qc, lo
    step = np.radians(0.05)
    b = float(qc[1])
    for _ in range(int(round(np.radians(90.0) / step))):
        b_next = b + step
        cand = qc.copy()
        cand[1] = b_next
        if not _strict_ok(cand, ps):
            raise ValueError("Boom stroke limit reached before the tip clears the surface")
        if tip_z(cand) >= target_z:
            a, c = b, b_next
            for _ in range(60):
                m = 0.5 * (a + c)
                cm = qc.copy()
                cm[1] = m
                if tip_z(cm) >= target_z:
                    c = m
                else:
                    a = m
            qe = qc.copy()
            qe[1] = c
            return qe, lo
        b = b_next
    raise ValueError("Boom cannot raise the tip to the clearance height")


def reference_peak_lpm(q0, d, vmax, amax, T, p, samples=401):
    """Peak total pump flow [L/min] of the reference rest-to-rest move q0 -> q0 + d lasting T.

    Reference kinematics only: no servo lag, spring deflection or controller transients."""
    zero = np.zeros(4)
    peak = 0.0
    for tau in np.linspace(0.0, T, samples):
        pos, vel = np.zeros(4), np.zeros(4)
        for j in range(4):
            pos[j], vel[j] = Y._trap(tau, d[j], vmax[j], amax[j], T)
        peak = max(peak, pump_demand(q0 + pos, vel, zero, p, 1900.0)["total_lpm"])  # rpm-free
    return float(peak)


def auto_exit_s(q0, d, vmax, amax, p, limit_lpm):
    """Shortest duration with reference pump flow <= limit_lpm. Returns (T [s], peak [L/min])."""
    lo = max(Y._duration(abs(d[j]), vmax[j], amax[j]) for j in range(4))
    if lo <= 0:
        raise ValueError("Exit move has no distance")

    def peak(T):
        return reference_peak_lpm(q0, d, vmax, amax, T, p)

    if peak(lo) <= limit_lpm:
        return float(lo), peak(lo)
    hi = 2.0 * lo
    while peak(hi) > limit_lpm:
        hi *= 2.0
        if hi > 1e3:
            raise ValueError("No exit duration meets the flow limit")
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if peak(mid) <= limit_lpm else (mid, hi)
    return float(hi), peak(hi)


class RetimedReference:
    """Stretch selected segments of a Reference while keeping waypoint poses exact.

    Each segment carries its own start pose q0, end pose and limits, so segments can be
    replaced or inserted after a fill stop without index bookkeeping."""

    def __init__(self, base_ref, factor=1.0, segments=None):
        if not np.isfinite(factor) or factor <= 0:
            raise ValueError("Retiming factor must be positive and finite")
        targets = None if segments is None else set(segments)
        unknown = (targets or set()) - {s["name"] for s in base_ref.segments}
        if unknown:
            raise ValueError(f"unknown segment names: {sorted(unknown)}")
        self.wp = [w.copy() for w in base_ref.wp]
        self.segments = []
        t = 0.0
        for s in base_ref.segments:
            f = float(factor) if (targets is None or s["name"] in targets) else 1.0
            dwell = s["t_end"] - s["t_move"]
            tm = s["T"] * f
            self.segments.append(
                dict(
                    index=s["index"],
                    name=s["name"],
                    t_start=t,
                    t_move=t + tm,
                    t_end=t + tm + dwell,
                    d=s["d"].copy(),
                    T=tm,
                    payload=s["payload"],
                    q0=self.wp[s["index"]].copy(),
                    end_q=self.wp[s["index"] + 1].copy(),
                    vmax=base_ref.vmax / f,
                    amax=base_ref.amax / (f * f),
                )
            )
            t += tm + dwell
        self.T = t

    def segment_at(self, t):
        for s in self.segments:
            if t < s["t_end"] - 1e-12:
                return s
        return self.segments[-1]

    def __call__(self, t):
        s = self.segment_at(t)
        tau = t - s["t_start"]
        if s.get("kind") == "ramp":
            # Cubic-in-time deceleration from v0 to rest: vel = v0 (1 - u)^2, u = tau / T.
            u = min(max(tau / s["T"], 0.0), 1.0)
            return s["q0"] + s["v0"] * s["T"] * (1.0 - (1.0 - u) ** 3) / 3.0, s["v0"] * (1.0 - u) ** 2
        pos, vel = np.zeros(4), np.zeros(4)
        for j in range(4):
            pos[j], vel[j] = Y._trap(tau, s["d"][j], s["vmax"][j], s["amax"][j], s["T"])
        return s["q0"] + pos, vel

    def stop_segment(self, t_stop, q_stop, ramp_s=None, exit_to=None, exit_s=None, exit_flow=None):
        """End the dig at t_stop and continue from the reached state q_stop.

        Without ramp_s the next segment starts rest-to-rest at q_stop. With ramp_s a deceleration
        segment of that length starts at the dig reference velocity at t_stop and reaches rest
        after ramp_s; the next segment then starts from the ramp end pose. Its absolute end pose
        is kept, and later segments shift in time with dwells preserved.

        exit_to with exit_s inserts a rest-to-rest "curl_exit" segment (same trapezoid as the other
        segments, duration max(exit_s, fastest move time)) after the ramp, ending at exit_to. The next segment starts from
        exit_to. exit_s="auto" with exit_flow=(p, limit_lpm) uses auto_exit_s for the duration."""
        i = next(j for j, s in enumerate(self.segments) if s["t_start"] <= t_stop < s["t_end"] - 1e-12)
        cur = self.segments[i]
        if i + 1 == len(self.segments):
            cur["t_end"] = float(t_stop)
            self.T = float(t_stop)
            return
        v_stop = self(t_stop)[1]
        cur["t_end"] = float(t_stop)
        nxt = self.segments[i + 1]
        q_next0 = np.asarray(q_stop, float).copy()
        t = float(t_stop)
        ramp = None
        if ramp_s is not None:
            if not np.isfinite(ramp_s) or ramp_s <= 0:
                raise ValueError("stop ramp must be positive and finite")
            ramp = dict(
                kind="ramp",
                name="stop_ramp",
                index=nxt["index"],
                t_start=t,
                T=float(ramp_s),
                t_move=t + float(ramp_s),
                t_end=t + float(ramp_s),
                payload=nxt["payload"],
                q0=q_next0,
                v0=np.asarray(v_stop, float).copy(),
                d=np.zeros(4),
                vmax=nxt["vmax"],
                amax=nxt["amax"],
            )
            q_next0 = q_next0 + ramp["v0"] * ramp["T"] / 3.0
            self.segments.insert(i + 1, ramp)
            t = ramp["t_end"]
            nxt = self.segments[i + 2]
        pos = i + 2 if ramp is not None else i + 1
        if exit_to is not None:
            auto = isinstance(exit_s, str)
            if (auto and (exit_s != "auto" or exit_flow is None)) or (
                not auto and (exit_s is None or not np.isfinite(exit_s) or exit_s <= 0)
            ):
                raise ValueError("exit_s must be positive and finite, or 'auto' with exit_flow")
            exit_to = np.asarray(exit_to, float).copy()
            d_e = exit_to - q_next0
            need = max(Y._duration(abs(d_e[j]), nxt["vmax"][j], nxt["amax"][j]) for j in range(4))
            # The requested exit_s is a floor: the boom/bucket reference limits cannot make the move faster.
            if auto:
                t_exit, ref_peak = auto_exit_s(q_next0, d_e, nxt["vmax"], nxt["amax"], *exit_flow)
            else:
                t_exit = max(float(exit_s), need)
            ex = dict(
                index=nxt["index"],
                name="curl_exit",
                t_start=t,
                T=t_exit,
                t_move=t + t_exit,
                t_end=t + t_exit,
                d=d_e,
                payload=nxt["payload"],
                q0=q_next0.copy(),
                end_q=exit_to.copy(),
                vmax=nxt["vmax"],
                amax=nxt["amax"],
            )
            if auto:
                ex["ref_peak_lpm"] = ref_peak
            self.segments.insert(pos, ex)
            t = ex["t_end"]
            q_next0 = exit_to.copy()
            pos += 1
            nxt = self.segments[pos]
        d = nxt["end_q"] - q_next0
        tm = max(Y._duration(abs(d[j]), nxt["vmax"][j], nxt["amax"][j]) for j in range(4))
        nxt.update(q0=q_next0, d=d, T=tm)
        first = pos
        for j in range(first, len(self.segments)):
            s = self.segments[j]
            dwell = s["t_end"] - s["t_move"]
            s["t_start"] = t
            s["t_move"] = t + s["T"]
            s["t_end"] = s["t_move"] + dwell
            t = s["t_end"]
        self.T = self.segments[-1]["t_end"]


def solve_post_stop(soil, p, x, grid, v_eps, method, rtol, atol):
    """One post-stop sub-step with the soil force inside the ODE (post_stop_mode='rhs').

    The soil work is an extra state, W' = F(y) . v_tip(y), v_tip = J(q) qd[1:4], integrated by the solver
    with the same tolerances. The tip reaching the soil surface (tip_z = z_surf, going up) is a terminal
    event: the rest of the sub-step is integrated from there with no soil force (W' = 0), so the solver
    never steps across the jump of the force law. Returns (solution on grid[1:] with W stripped, work [J],
    states where the tip crosses the surface); solution.t_stop is the event time or None."""

    def surface(s, y):
        return B.kin(y[:4], p)[0][1] - soil.z_surf

    def fun(s, y):
        force = soil.resist_smooth(y[:16], p, v_eps)
        power = force @ (B.kin(y[:4], p)[2] @ y[5:8])
        return np.r_[F.dyn(s, y[:16], {**p, "F_tip_ext": force}), power]

    def fun_free(s, y):
        return np.r_[F.dyn(s, y[:16], {**p, "F_tip_ext": np.zeros(2)}), 0.0]

    def leg(rhs, t_start, y_start, t_eval, event):
        return solve_ivp(
            rhs, (t_start, grid[-1]), y_start, t_eval=t_eval, events=event,
            method=method, rtol=rtol, atol=atol,
        )

    surface.terminal = True
    surface.direction = 1.0
    out = grid[1:]
    sol = leg(fun, grid[0], np.r_[x, 0.0], out, surface)
    t = np.asarray(sol.t, float)
    y = np.asarray(sol.y, float).reshape(17, len(t))
    crossings = [c[:16].copy() for c in sol.y_events[0]]
    sol.t_stop = None
    if sol.status == 1:  # stopped at the surface
        sol.t_stop = float(sol.t_events[0][0])
        y_stop = sol.y_events[0][0]
        work = float(y_stop[16])
        if sol.t_stop < grid[-1]:
            # count, without stopping, any further crossing in the force-free remainder
            def recross(s, v):
                return surface(s, v)

            rest = leg(fun_free, sol.t_stop, y_stop, out[out > sol.t_stop], recross)
            t = np.r_[t, rest.t]
            y = np.hstack([y, np.asarray(rest.y, float).reshape(17, len(rest.t))])
            # the root at the start of this leg is the event already counted
            crossings += [
                c[:16].copy()
                for tc, c in zip(rest.t_events[0], rest.y_events[0], strict=True)
                if tc > sol.t_stop + 1e-9
            ]
            sol.success, sol.message = rest.success, rest.message
    else:
        work = float(y[16, -1]) if len(t) else 0.0
    sol.t, sol.y = t, y[:16]
    return sol, work, crossings


def surface_jump_N(soil, p, x, v_eps):
    """Size of the resist_smooth step at the soil surface [N]: force just below it, at the state x."""
    probe = copy.copy(soil)
    probe.z_surf = float(B.kin(x[:4], p)[0][1]) + 1e-9
    return float(np.linalg.norm(probe.resist_smooth(x, p, v_eps)))


def count_reversals(v_r, deadband=1e-3):
    """Sign changes of a velocity series [m/s]; samples with |v| <= deadband are ignored."""
    signs = [np.sign(v) for v in v_r if abs(v) > deadband]
    return int(sum(a != b for a, b in zip(signs, signs[1:], strict=False)))


def simulate_cycle(
    cfg,
    ref,
    *,
    cartesian=False,
    contact_parts=1,
    supply=None,
    method="Radau",
    fine_s=0.0025,
    engine_rpm=1900.0,
    bank_weights=PROVISIONAL_CONFLUENCE,
    fill_mode="vertical_gate",
    record_trace=False,
    target_payload_kg=None,
    stop_ramp_s=None,
    diagnose_strict=False,
    soil_after_stop=False,
    exit_phase="none",
    exit_s=1.0,
    exit_clearance_m=0.3,
    exit_margin=0.02,
    post_stop_mode="zoh",
    post_stop_veps=0.05,
    handover="step",
    handover_s=0.2,
    fill_stop="boundary",
    controller=None,
):
    """Run full closed-loop cycle on `ref` and return summary metrics (plus optional trace).

    controller: None keeps the built-in law. A dx300sim.j1_controllers.Controller commands swing, boom
    and arm outside the dig (dig and bucket stay common) and records the response.

    soil_after_stop: False keeps the original behaviour (no soil force after a fill stop). True applies
    soil contact on non-dig segments while the tip is below the soil surface, with the collected mass frozen;
    adds soil_exit_s, post_stop_soil_kJ and post_stop_payload_change_kg to the summary.
    exit_phase: "none" keeps the fill stop as the end of the dig. "curl" inserts a "curl_exit" segment after
    the fill stop (and after any stop ramp): bucket to the reachable curl limit, boom raised until the tip is
    exit_clearance_m above the soil surface, over exit_s seconds. Needs target_payload_kg.
    exit_s="auto": shortest curl_exit with reference pump flow <= cap * (1 - exit_margin);
    adds exit_ref_peak_lpm and exit_flow_limit_lpm. Bounds the planned motion only, not closed-loop
    transients such as the boom torque handover at the fill stop.
    handover: the boom runs the stiff actuator loop in the dig and the sampled PD elsewhere. "step" switches
    at once (original behaviour). "bumpless" starts all joints from their commands before the
    switch and blends linearly to the new law over handover_s seconds; adds handover_switches.
    diagnose_strict: False leaves the summary unchanged. True adds `strict_diag` (binding limit,
    requested vs cap, per-actuator demand/served/pressure proxy, tip and soil contact state) on failure.

    target_payload_kg: None keeps the fixed-trajectory dig. A number ends the dig at the first control
    step where collected soil mass reaches it, then continues with the next segment from the reached state.
    fill_stop: "boundary" (default) tests the target once per control step, so the payload overshoots by up to
    one step of filling. "predictive" tests after every contact sub-step h and stops when
    m + mdot * h/2 >= target (nearest sub-step); the rest of that control step already runs on the next segment.
    target_reached then stays False if the measured payload is below the target, and predicted_reached is True.
    stop_ramp_s: None starts the next segment rest-to-rest at the stop. A number first decelerates the dig
    reference velocity to rest over that many seconds (velocity continuous at the stop)."""
    if post_stop_mode not in ("zoh", "rhs"):
        raise ValueError(f"post_stop_mode must be zoh or rhs, got {post_stop_mode!r}")
    if post_stop_mode == "rhs" and not cartesian:
        raise ValueError("post_stop_mode='rhs' needs cartesian tip force")
    if not (np.isfinite(post_stop_veps) and post_stop_veps > 0):
        raise ValueError("post_stop_veps must be positive and finite")
    if fill_stop not in ("boundary", "predictive"):
        raise ValueError(f"fill_stop must be boundary or predictive, got {fill_stop!r}")
    predictive = fill_stop == "predictive"
    if predictive and target_payload_kg is None:
        raise ValueError("fill_stop='predictive' needs a fill target: set target_payload_kg")
    if exit_phase not in ("none", "curl"):
        raise ValueError(f"exit_phase must be 'none' or 'curl', got {exit_phase!r}")
    if handover not in ("step", "bumpless"):
        raise ValueError(f"handover must be 'step' or 'bumpless', got {handover!r}")
    if not (np.isfinite(handover_s) and handover_s > 0):
        raise ValueError("handover_s must be positive and finite")
    if not 0.0 <= exit_margin < 1.0:
        raise ValueError(f"exit_margin must be in [0, 1), got {exit_margin!r}")
    if exit_phase == "curl" and target_payload_kg is None:
        raise ValueError("exit_phase='curl' needs a fill stop: set target_payload_kg")
    env = CycleEnv(cfg)
    env.reset(seed=cfg.seed)
    dt = env.dt
    if target_payload_kg is not None:
        ref = copy.deepcopy(ref)
    n_ctrl = round(ref.T / dt)
    fill_stop_s = None
    exit_info = None
    base = dict(env.base, cartesian_tip_force=bool(cartesian))
    if supply is not None:
        base["supply"] = dict(supply)
        if F.flow_limited(base):
            base["flow_ref"] = ref  # same object: follows stop_segment edits
    soil = B.SoilContact(cfg.soil, fill_mode=fill_mode)
    payload = ref.segments[0]["payload"]
    q0, _ = ref(0.0)
    p = C.with_payload(base, payload)
    u0 = q0 + np.linalg.solve(F.kvec(q0, p), F.fd.G(q0, p["P"]))
    x = np.r_[q0, np.zeros(4), u0, np.zeros(4)]

    initial_e = storage(x, p)
    mass_j = soil_j = gross_j = neg_j = loss_j = net_j = gross_ex_j = neg_ex_j = 0.0
    boom_errs = []
    peak_ratio = peak_mismatch = 0.0
    clipped_samples = 0
    ts_all, q_all, qp_all, qm_all, p_ind_all, p_com_all, p_bnk_all, b1_all, b2_all = (
        [],
        [],
        [],
        [],
        [],
        [],
        [],
        [],
        [],
    )
    share = bool(supply is not None and supply.get("shortfall") in ("share", "flow_prop"))
    throttle_j, q_log = 0.0, []
    act_pos, act_neg = np.zeros(4), np.zeros(4)  # per-actuator hydraulic work [J], order swing, boom, arm, bucket
    lift_pos = lift_net = 0.0  # payload lift work m g dz/dt [J]
    spec = {c: [] for c in TRACE_COLUMNS} if record_trace else None
    share_overshoot = False
    seg_share = {
        s["name"]: dict(time_lost_s=0.0, min_scale=1.0) for s in ref.segments
    }
    seg_peaks = {
        s["name"]: dict(
            peak_lpm=0.0,
            peak_bank_lpm=0.0,
            peak_ind_kw=0.0,
            peak_com_kw=0.0,
            peak_ratio=0.0,
        )
        for s in ref.segments
    }
    strict_error = None
    strict_diag = None
    limit_lpm = base["Q"] * 60000.0

    post_soil = dict(exit_s=None, J=0.0, m_stop=None, v_r=[], crossings=0, jump_N=0.0)

    def _tip_z(q):
        return float(B.kin(q[:4], base)[0][1])

    bumpless = handover == "bumpless"
    switches = []
    last_stiff = last_u = blend = None  # previous step law and final torques; active blend
    external = controller is not None and controller.kind != "baseline"
    blend_idx = list(range(4))  # stop_segment resets the reference of every joint

    def stop_dig(t_stop):
        nonlocal fill_stop_s, exit_info, n_ctrl
        fill_stop_s = t_stop
        post_soil["m_stop"] = float(soil.m_s)
        exit_to = None
        exit_flow = None
        if exit_phase == "curl" and exit_s == "auto":
            cap = min((supply or {}).get("max_lpm", np.inf), limit_lpm)
            exit_flow = (base, cap * (1.0 - exit_margin))
        if exit_phase == "curl":
            if soil.z_surf is None:
                raise ValueError("exit_phase='curl' needs a soil surface from the dig contact")
            exit_to, bucket_limit = curl_exit_pose(x[:4], soil.z_surf, exit_clearance_m, base)
        ref.stop_segment(
            fill_stop_s,
            x[:4],
            ramp_s=stop_ramp_s,
            exit_to=exit_to,
            exit_s=exit_s if exit_to is not None else None,
            exit_flow=exit_flow,
        )
        if exit_to is not None:
            ex = next(s for s in ref.segments if s["name"] == "curl_exit")
            exit_info = dict(
                T=float(ex["T"]),
                window=[float(ex["t_start"]), float(ex["t_end"])],
                end_q=ex["end_q"].copy(),
                end_tip_z=float(B.kin(ex["end_q"], base)[0][1]),
                bucket_limit=float(bucket_limit),
                z_surf=float(soil.z_surf),
            )
            if exit_flow is not None:
                exit_info.update(ref_peak=ex["ref_peak_lpm"], limit=float(exit_flow[1]))
        n_ctrl = round(ref.T / dt)

    k = 0
    while k < n_ctrl:
        t_ctrl = k * dt
        seg = ref.segment_at(t_ctrl + 1e-9)
        name = seg["name"]
        dig = name == "dig"
        post_contact = bool(
            soil_after_stop
            and fill_stop_s is not None
            and not dig
            and post_soil["exit_s"] is None
            and soil.z_surf is not None
            and _tip_z(x) < soil.z_surf
        )
        parts = int(contact_parts) if (dig or post_contact) else 1
        h = dt / parts
        samples = C.samples(h, fine_s)
        qr, vr = ref(t_ctrl)
        base_u = None if dig else env.pd.boom(x, qr, vr, env.base)
        held = None if dig or controller is None else controller.step(x, qr, vr)

        def command(t, y, pp):
            tau = env.pd.actuator_loop(t, y, env.base, ref)
            if not dig and not external:
                tau[1] = base_u
            if held is not None:
                tau[J1C.DRIVEN] = held[J1C.DRIVEN]
            if blend is not None:
                w = min(max((t - blend[0]) / handover_s, 0.0), 1.0)
                tau[blend_idx] = blend[1] + w * (tau[blend_idx] - blend[1])
            return tau

        def record_switch(t_sw, segment, from_u):
            to_u = float(command(t_sw, x, p)[1])  # the new law alone: call with blend = None
            from_boom = float(from_u[blend_idx.index(1)])
            switches.append(dict(t_s=float(t_sw), segment=segment, from_Nm=from_boom, to_Nm=to_u))

        # stiff: the dig law is still commanding (an external controller takes over at a control tick)
        stiff = dig or (external and held is None)
        if bumpless and last_stiff is not None and stiff != last_stiff:
            blend = None
            record_switch(t_ctrl, name, last_u)
            blend = (t_ctrl, last_u)

        t_edges = np.linspace(k * dt, (k + 1) * dt, parts + 1)
        for sub in range(parts):
            t0 = float(t_edges[sub])
            t1 = float(t_edges[sub + 1])
            before = storage(x, p)
            m_before = soil.m_s
            p_step = C.with_payload(base, payload)
            engaged = False
            if dig:
                tau_ext = soil.step(x, ref(t0)[1], p_step, h)
                p_step["tau_ext"] = tau_ext
                p_step["F_tip_ext"] = soil.F_tip.copy()
                payload = soil.m_s
            else:
                if (
                    soil_after_stop
                    and fill_stop_s is not None
                    and post_soil["exit_s"] is None
                    and soil.z_surf is not None
                ):
                    if _tip_z(x) < soil.z_surf:
                        engaged = True
                        if post_stop_mode == "rhs":
                            # fix A: force evaluated inside the ODE right-hand side (continuous in state)
                            p_step["F_tip_ext"] = soil.resist_smooth(x, p_step, post_stop_veps)
                        else:
                            tau_ext = soil.step(x, ref(t0)[1], p_step, h, freeze_fill=True)
                            p_step["tau_ext"] = tau_ext
                            p_step["F_tip_ext"] = soil.F_tip.copy()
                    else:
                        post_soil["exit_s"] = t0
                payload = soil.m_s if seg["payload"] > 0 else 0.0
            p = C.with_payload(p_step, payload)
            p["tau_fn"] = command
            mass_j += storage(x, p) - before

            grid = np.linspace(t0, t1, samples + 1)
            rhs_now = engaged and post_stop_mode == "rhs"
            try:
                if rhs_now:
                    sol, rhs_work, crossed = solve_post_stop(
                        soil, p, x, grid, post_stop_veps, method, cfg.rtol, cfg.atol
                    )
                    post_soil["crossings"] += len(crossed)
                    for y_cross in crossed:
                        post_soil["jump_N"] = max(
                            post_soil["jump_N"], surface_jump_N(soil, p, y_cross, post_stop_veps)
                        )
                else:
                    sol = solve_ivp(
                        lambda s, y: F.dyn(s, y, p),
                        (grid[0], grid[-1]),
                        x,
                        t_eval=grid[1:],
                        method=method,
                        rtol=cfg.rtol,
                        atol=cfg.atol,
                    )
                C.check_solution(sol, grid[1:])
            except ValueError as exc:
                strict_error = f"k={k}, sub={sub}, t0={t0:.4f}s ({name}): {exc}"
                if diagnose_strict:
                    tip = B.kin(x[:4], p)[0]
                    strict_diag = dict(
                        getattr(exc, "diag", {}),
                        exception=str(exc),
                        segment=name,
                        k=k,
                        sub=sub,
                        t0=t0,
                        t1=t1,
                        payload_kg=float(payload),
                        tip_radius_m=float(tip[0]),
                        tip_height_m=float(tip[1]),
                        soil_surface_z_m=None if soil.z_surf is None else float(soil.z_surf),
                        tip_above_surface_m=None
                        if soil.z_surf is None
                        else float(tip[1] - soil.z_surf),
                        soil_V_m3=float(soil.V),
                        tau_ext_Nm=[float(v) for v in np.atleast_1d(p.get("tau_ext", 0.0))],
                    )
                break

            X = np.vstack([x, sol.y.T])
            rates = []
            pw_axes = []
            bw_seg = bank_weights[name] if isinstance(bank_weights, dict) else bank_weights
            sp = seg_peaks.setdefault(
            name, dict(peak_lpm=0.0, peak_bank_lpm=0.0, peak_ind_kw=0.0, peak_com_kw=0.0, peak_ratio=0.0)
        )
            share_s, throttle_w = [], []
            if record_trace:
                held_F = np.zeros(2) if p.get("F_tip_ext") is None else np.asarray(p["F_tip_ext"], float)
                held_tip, held_piv = B.kin(x[:4], p)[:2]  # where a held force was evaluated
            for i_row, (s_t, y) in enumerate(zip(grid, X, strict=True)):
                tau_app = F.actuator_torque(s_t, y, p)
                if share:
                    share_s.append(H.supply_state(y[:4], y[12:16], tau_app, p)["served_ratio"])
                    q_log.append(y[:4].copy())
                    if F.flow_limited(p):
                        throttle_w.append(float(H.throttle_torque(s_t, y, p) @ y[12:16]))
                tau_req = F.actuator_torque(
                    s_t, y, {kk: vv for kk, vv in p.items() if kk not in ("supply", "sat")} | {"sat": False}
                )
                if np.any(tau_req != tau_app):
                    clipped_samples += 1
                w = y[12:16]
                v = y[4:8]
                pdem = pump_demand(y[:4], w, tau_app, p, engine_rpm, bw_seg)
                lo, hi = F.relief_limits(y[:4], p)
                link = F.spring_torque(*y.reshape(4, 4), p)
                rt = float(np.max(link / np.where(link >= 0, hi, lo)))
                peak_ratio = max(peak_ratio, rt)
                sp["peak_lpm"] = max(sp["peak_lpm"], pdem["total_lpm"])
                sp["peak_bank_lpm"] = max(sp["peak_bank_lpm"], float(pdem["bank_lpm"].max()))
                sp["peak_ind_kw"] = max(sp["peak_ind_kw"], pdem["independent_kw"])
                sp["peak_com_kw"] = max(sp["peak_com_kw"], pdem["common_manifold_kw"])
                sp["peak_ratio"] = max(sp["peak_ratio"], rt)

                ts_all.append(s_t)
                q_all.append(pdem["total_lpm"])
                qp_all.append(pdem["powered_lpm"])
                qm_all.append(pdem["makeup_lpm"])
                p_ind_all.append(pdem["independent_kw"])
                p_com_all.append(pdem["common_manifold_kw"])
                p_bnk_all.append(pdem["bank_total_kw"])
                b1_all.append(float(pdem["bank_lpm"][0]))
                b2_all.append(float(pdem["bank_lpm"][1]))

                pw, lo_w = F.drive_power(s_t, y, p)
                pw_axes.append(pw)
                damp = float(w @ p["B"] @ w + (w - v) @ p["D"] @ (w - v))
                m_g_vz = float(payload * S_G * (B.kin(y[:4], p)[2] @ y[5:8])[1])
                rates.append(
                    (
                        float(np.maximum(pw, 0.0).sum()),
                        float(np.maximum(-pw, 0.0).sum()),
                        float(lo_w.sum()),
                        float(pw.sum() - lo_w.sum() - damp),
                        *np.maximum(pw, 0.0),
                        *np.maximum(-pw, 0.0),
                        max(m_g_vz, 0.0),
                        m_g_vz,
                    )
                )
                if record_trace and (i_row > 0 or (k == 0 and sub == 0)):  # start row repeats the last end row
                    if rhs_now:
                        f_row = soil.resist_smooth(y, p, post_stop_veps)
                        tip_row, piv_row = B.kin(y[:4], p)[:2]
                    else:
                        f_row, tip_row, piv_row = held_F, held_tip, held_piv
                    spec["t_s"].append(float(s_t))
                    for j, a in enumerate(TRACE_AXES):
                        spec[f"q_{a}_rad"].append(float(y[j]))
                        spec[f"qd_{a}_rad_s"].append(float(y[4 + j]))
                        spec[f"tau_{a}_Nm"].append(float(link[j]))
                    spec["soil_Fr_N"].append(float(f_row[0]))
                    spec["soil_Fz_N"].append(float(f_row[1]))
                    spec["tip_r_m"].append(float(tip_row[0]))
                    spec["tip_z_m"].append(float(tip_row[1]))
                    spec["piv_r_m"].append(float(piv_row[0]))
                    spec["piv_z_m"].append(float(piv_row[1]))
                    spec["payload_kg"].append(float(payload))
                    spec["segment"].append(name)
            if share:
                lost_s, min_s = share_time_lost(grid, share_s)
                sh = seg_share.setdefault(name, dict(time_lost_s=0.0, min_scale=1.0))
                sh["time_lost_s"] += lost_s
                sh["min_scale"] = min(sh["min_scale"], min_s)
                if min_s < 1 - 1e-9:
                    share_overshoot = True
            if throttle_w:
                throttle_j += float(trapezoid(throttle_w, grid))
            dg, dn, dl, dnet, *dact = trapezoid(rates, grid, axis=0)
            act_pos += dact[0:4]
            act_neg += dact[4:8]
            lift_pos += float(dact[8])
            lift_net += float(dact[9])
            pw_arr = np.asarray(pw_axes, float)
            for ax in range(4):
                gross_ex_j += float(excess(grid, pw_arr[:, ax], 0.0))
                neg_ex_j += float(excess(grid, -pw_arr[:, ax], 0.0))
            gross_j += float(dg)
            neg_j += float(dn)
            loss_j += float(dl)
            net_j += float(dnet)
            end = X[-1].copy()
            if controller is not None:
                controller.observe(name, grid, X, p, ref)
            if dig:
                if cartesian:
                    soil_j += float(p["F_tip_ext"] @ (B.kin(end[:4], p)[0] - B.kin(x[:4], p)[0]))
                else:
                    soil_j += float(p["tau_ext"] @ (end[:4] - x[:4]))
                _, extra = P.pitch_couples(end, p)
                peak_mismatch = max(peak_mismatch, float(np.max(np.abs(extra))))
            if engaged:
                post_soil["v_r"].extend(float((B.kin(row[:4], p)[2] @ row[5:8])[0]) for row in X)
                if rhs_now:
                    work = rhs_work
                elif cartesian:
                    work = float(p["F_tip_ext"] @ (B.kin(end[:4], p)[0] - B.kin(x[:4], p)[0]))
                else:
                    work = float(p["tau_ext"] @ (end[:4] - x[:4]))
                post_soil["J"] += work
                soil_j += work  # enters residual_J, same as dig-phase soil work
                _, extra = P.pitch_couples(end, p)
                peak_mismatch = max(peak_mismatch, float(np.max(np.abs(extra))))
                if _tip_z(end) >= soil.z_surf:
                    post_soil["exit_s"] = t1
            x = end
            if (
                predictive
                and dig
                and fill_stop_s is None
                and soil.m_s + 0.5 * (soil.m_s - m_before) >= target_payload_kg
                and t1 < seg["t_end"] - 1e-12
            ):
                # torque of the dig law just before the stop, for a bumpless switch inside this step
                u_dig = command(t1, x, p)[blend_idx].copy() if bumpless else None
                stop_dig(t1)
                if sub + 1 < parts:  # rest of this control step runs on the segment after the dig
                    seg = ref.segment_at(t1 + 1e-9)
                    name, dig = seg["name"], False
                    base_u = env.pd.boom(x, *ref(t1), env.base)
                    # also with an external controller: the dig law now follows a reference that jumped
                    if bumpless:
                        blend = None
                        record_switch(t1, name, u_dig)
                        blend = (t1, u_dig)
        if strict_error is not None:
            break
        if bumpless:
            # before any stop_segment edit of ref: torque of this step's law at its end
            last_stiff = dig or (external and held is None)
            if predictive and fill_stop_s == t1 and dig:
                last_u = u_dig  # stop on the final contact sub-step, before the reference edit
            else:
                last_u = command((k + 1) * dt - 1e-9, x, p)[blend_idx].copy()
        if (
            not predictive
            and target_payload_kg is not None
            and fill_stop_s is None
            and seg["name"] == "dig"
            and soil.m_s >= target_payload_kg
            and (k + 1) * dt < seg["t_end"]
        ):
            stop_dig((k + 1) * dt)
        qr_end, _ = ref((k + 1) * dt)
        boom_errs.append(float(qr_end[1] - x[1]))
        k += 1

    ts_arr = np.asarray(ts_all, float)
    q_arr = np.asarray(q_all, float)
    if len(ts_arr) >= 2:
        # Guard sub-ULP rounding between adjacent hold boundaries without altering timestamps.
        if np.any(np.diff(ts_arr) < -1e-12):
            raise RuntimeError("Non-monotonic simulation timestamp grid")
        ts_arr = np.maximum.accumulate(ts_arr)
        ex_l = float(excess(ts_arr, q_arr, limit_lpm) / 60.0)
        over = ts_arr[q_arr > limit_lpm]
        first_over = float(over[0]) if len(over) else None
    else:
        ex_l = 0.0
        first_over = None

    m_s = float(soil.m_s)
    errs = np.asarray(boom_errs, float) if boom_errs else np.array([np.nan])
    dig_s = float(ref.segments[0]["t_end"] - ref.segments[0]["t_start"])
    extra = {"strict_diag": strict_diag} if diagnose_strict else {}
    if soil_after_stop:
        extra["soil_exit_s"] = post_soil["exit_s"]
        extra["post_stop_soil_kJ"] = post_soil["J"] / 1000.0
        extra["post_stop_payload_change_kg"] = (
            0.0 if post_soil["m_stop"] is None else float(soil.m_s - post_soil["m_stop"])
        )
    if exit_phase == "curl":
        # No fill stop (target never reached) means no curl_exit segment: report it, leave the fields None.
        ei = exit_info
        applied = ei is not None
        extra.update(
            exit_phase="curl",
            exit_applied=applied,
            exit_s=exit_s if exit_s == "auto" else float(exit_s),
            exit_s_effective=float(ei["T"]) if applied else None,
            curl_exit_peak_lpm=float(seg_peaks["curl_exit"]["peak_lpm"]) if applied else None,
            soil_exit_s=post_soil["exit_s"] if applied else None,
            payload_at_exit_kg=float(soil.m_s) if applied else None,  # fill is frozen from the stop
            z_surf_m=ei["z_surf"] if applied else None,
            curl_exit_window_s=ei["window"] if applied else None,
            curl_exit_end_pose_deg=[float(v) for v in np.degrees(ei["end_q"])] if applied else None,
            curl_exit_end_tip_z_m=ei["end_tip_z"] if applied else None,
            curl_bucket_limit_deg=float(np.degrees(ei["bucket_limit"])) if applied else None,
        )
        if exit_s == "auto":
            extra.update(
                exit_ref_peak_lpm=ei["ref_peak"] if applied else None,
                exit_flow_limit_lpm=ei["limit"] if applied else None,
            )
    if share:
        min_scale = float(min(v["min_scale"] for v in seg_share.values()))
        extra["share"] = dict(
            total_time_lost_s=float(sum(v["time_lost_s"] for v in seg_share.values())),
            min_scale=min_scale,
            max_overshoot_pct=100.0 * (1.0 / min_scale - 1.0),
            share_feasible=True,
            per_segment=seg_share,
        )
    if bumpless:
        extra.update(handover=handover, handover_s=float(handover_s), handover_switches=switches)
    if F.flow_limited(base):
        extra["flow_limit"] = dict(throttle_loss_kJ=throttle_j / 1000.0)
    if soil_after_stop:
        rhs = post_stop_mode == "rhs"
        extra["post_stop_mode"] = post_stop_mode
        extra["post_stop_veps"] = float(post_stop_veps) if rhs else None
        extra["post_stop_reversals"] = count_reversals(post_soil["v_r"])
        extra["surface_crossings"] = post_soil["crossings"] if rhs else None
        extra["surface_jump_max_kN"] = post_soil["jump_N"] / 1000.0 if rhs else None
    # measured payload at the stop; a predictive stop can fire while it is still short of the target
    reached = fill_stop_s is not None and post_soil["m_stop"] >= target_payload_kg
    if predictive:
        extra["fill_stop"] = fill_stop
        extra["predicted_reached"] = fill_stop_s is not None and not reached
    summary = dict(
        **extra,
        feasible=strict_error is None and (first_over is None) and not share_overshoot,
        strict_feasible=(strict_error is None and not share_overshoot) if supply is not None else None,
        strict_error=strict_error,
        method=method,
        cartesian=bool(cartesian),
        target_payload_kg=target_payload_kg,
        target_reached=None if target_payload_kg is None else reached,
        fill_stop_s=fill_stop_s,
        stop_ramp_s=stop_ramp_s,
        contact_ms=dt * 1000.0 / contact_parts,
        cycle_s=float(n_ctrl * dt),
        dig_s=dig_s,
        payload_kg=m_s,
        gross_kJ=gross_j / 1000.0,
        negative_kJ=neg_j / 1000.0,
        gross_exact_kJ=gross_ex_j / 1000.0,
        negative_exact_kJ=neg_ex_j / 1000.0,
        recovered_kJ=0.0,
        net_exact_kJ=(gross_ex_j - neg_ex_j) / 1000.0,
        quad_bias_J=gross_j - gross_ex_j,
        loss_kJ=loss_j / 1000.0,
        specific_kJ_per_kg=(gross_j / 1000.0 / m_s) if m_s > 0 else float("nan"),
        residual_J=net_j + soil_j + mass_j - (storage(x, p) - initial_e),
        peak_lpm=float(q_arr.max()) if len(q_arr) else 0.0,
        peak_powered_lpm=float(np.max(qp_all)) if qp_all else 0.0,
        peak_makeup_lpm=float(np.max(qm_all)) if qm_all else 0.0,
        first_over_494_s=first_over,
        excess_L=ex_l,
        peak_bank1_lpm=float(np.max(b1_all)) if b1_all else 0.0,
        peak_bank2_lpm=float(np.max(b2_all)) if b2_all else 0.0,
        peak_disp_cc_rev=float(q_arr.max()) * 1000.0 / engine_rpm / 2.0 if len(q_arr) else 0.0,
        peak_ind_kw=float(np.max(p_ind_all)) if p_ind_all else 0.0,
        peak_common_kw=float(np.max(p_com_all)) if p_com_all else 0.0,
        peak_bank_kw=float(np.max(p_bnk_all)) if p_bnk_all else 0.0,
        peak_link_ratio=peak_ratio,
        peak_pin_mismatch_Nm=peak_mismatch,
        clipped_samples=int(clipped_samples),
        rms_boom_rad=float(np.sqrt(np.mean(errs**2))),
        peak_boom_deg=float(np.degrees(np.max(np.abs(errs)))),
        terminal_boom_rad=float(abs(errs[-1])),
        segments=seg_peaks,
        actuator_work_kJ=dict(zip(TRACE_AXES, (act_pos / 1000.0).tolist(), strict=True)),
        actuator_negative_kJ=dict(zip(TRACE_AXES, (act_neg / 1000.0).tolist(), strict=True)),
        payload_lift_kJ=dict(positive=lift_pos / 1000.0, net=lift_net / 1000.0),
    )
    if not record_trace:
        return summary
    trace = dict(
        t_s=ts_arr,
        total_lpm=q_arr,
        powered_lpm=np.asarray(qp_all, float),
        makeup_lpm=np.asarray(qm_all, float),
        ind_kw=np.asarray(p_ind_all, float),
        common_kw=np.asarray(p_com_all, float),
        bank_kw=np.asarray(p_bnk_all, float),
        bank1_lpm=np.asarray(b1_all, float),
        bank2_lpm=np.asarray(b2_all, float),
    )
    if share:
        trace["q"] = np.asarray(q_log, float).reshape(-1, 4)
    trace["simscape"] = {c: np.asarray(v, str if c == "segment" else float) for c, v in spec.items()}
    return summary, trace


def write_trace_csv(trace, path):
    """Write the Simscape cross-check trace (docs/j1/simscape_trace_spec.md) of a record_trace run."""
    import pandas as pd

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    pd.DataFrame(trace["simscape"], columns=TRACE_COLUMNS).to_csv(path, index=False)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("dig", "uniform"), default="dig")
    parser.add_argument("--factors", type=float, nargs="+", default=[1.0, 1.21656, 1.25, 1.30, 1.35])
    parser.add_argument(
        "--retime-segments",
        nargs="+",
        default=None,
        help="Segments the factor stretches in --mode dig (default: dig)",
    )
    parser.add_argument("--cartesian", action="store_true")
    parser.add_argument("--parts", type=int, default=1)
    parser.add_argument("--strict", action="store_true")
    parser.add_argument(
        "--supply-mode",
        choices=("reject", "share", "flow_prop"),
        default="reject",
        help="share: scale flows to the pooled cap and report time lost; "
        "flow_prop: limit actuator speeds to the cap in the plant (both require --strict)",
    )
    parser.add_argument(
        "--soil-after-stop",
        action="store_true",
        help="Opt-in: soil contact after the fill stop while the tip is below the surface (fill frozen)",
    )
    parser.add_argument(
        "--diagnose-strict",
        action="store_true",
        help="On strict failure, add strict_diag (limit, requested vs cap, per-actuator, contact state)",
    )
    parser.add_argument(
        "--exit-phase",
        choices=("none", "curl"),
        default="none",
        help="curl: after the fill stop, curl the bucket to its reachable limit and raise the tip before lift_swing",
    )
    parser.add_argument(
        "--exit-s",
        type=lambda v: v if v == "auto" else float(v),
        default=1.0,
        help="curl_exit duration [s], or auto: shortest with reference flow under the pump cap",
    )
    parser.add_argument(
        "--exit-margin", type=float, default=0.02, help="Margin under the cap for --exit-s auto"
    )
    parser.add_argument(
        "--handover",
        choices=("step", "bumpless"),
        default="step",
        help="Bumpless handover blends all joints from their pre-switch commands",
    )
    parser.add_argument("--handover-s", type=float, default=0.2, help="Bumpless blend window [s]")
    parser.add_argument(
        "--post-stop-mode",
        choices=("zoh", "rhs"),
        default="zoh",
        help="Post-stop soil (needs --soil-after-stop): zoh = held per sub-step (default); rhs = inside ODE",
    )
    parser.add_argument(
        "--post-stop-veps",
        type=float,
        default=0.05,
        help="Smoothing speed for rhs mode [m/s] (default: %(default)s); convergence: <0.5 %% post-stop work "
        "change vs 0.005-0.01 on gravel 1.0; values <=0.005 may fail with step-size errors",
    )
    parser.add_argument(
        "--exit-clearance-m", type=float, default=0.3, help="Tip height above the soil surface at the exit end [m]"
    )
    parser.add_argument(
        "--record-trace",
        type=Path,
        default=None,
        metavar="DIR",
        help="Write one Simscape cross-check trace CSV per factor to DIR/{soil}_f{factor}.csv "
        "(docs/j1/simscape_trace_spec.md)",
    )
    parser.add_argument("--eff", type=float, default=1.0)
    parser.add_argument("--aux-kw", type=float, default=0.0)
    parser.add_argument("--method", choices=("Radau", "BDF"), default="Radau")
    parser.add_argument("--rtol", type=float, default=None, help="Solver rtol; default from configs/27_j1_cycle.yaml")
    parser.add_argument("--out", type=Path)
    parser.add_argument(
        "--soil", choices=SOILS, default=None, help="Soil key; default from configs/27_j1_cycle.yaml"
    )
    parser.add_argument(
        "--stop-ramp-s",
        type=float,
        default=None,
        help="Decelerate the dig reference to rest over this many seconds at the fill stop; default from configs/27_j1_protocol_v2.yaml (null)",
    )
    parser.add_argument(
        "--fill-stop",
        choices=("boundary", "predictive"),
        default="boundary",
        help="Fill-stop test (needs a fill target): once per control step (default), or per contact sub-step "
        "with a half-sub-step prediction of the collected mass",
    )
    parser.add_argument(
        "--target-payload-kg",
        type=float,
        default=None,
        help="End the dig at this collected soil mass; default from configs/27_j1_protocol_v2.yaml (null)",
    )
    args = parser.parse_args()
    if args.supply_mode == "flow_prop" and not args.strict:
        parser.error("--supply-mode flow_prop requires --strict")

    cfg = retime_config()
    if args.soil is not None:
        cfg.soil = args.soil
    if args.rtol is not None:
        cfg.rtol = args.rtol
    target = args.target_payload_kg if args.target_payload_kg is not None else cfg.target_payload_kg
    ramp = args.stop_ramp_s if args.stop_ramp_s is not None else cfg.stop_ramp_s
    base_ref = CycleEnv(cfg).ref
    if args.retime_segments is not None and args.mode != "dig":
        parser.error("--retime-segments needs --mode dig (uniform already stretches every segment)")
    segs = tuple(args.retime_segments or ("dig",)) if args.mode == "dig" else None
    supply = (
        strict_supply(
            args.eff, args.aux_kw, share=args.supply_mode == "share", flow_prop=args.supply_mode == "flow_prop"
        )
        if args.strict
        else None
    )
    rows = []
    for f in args.factors:
        # One failing factor must not stop the others: record the error and continue.
        started = time.perf_counter()
        try:
            ref = RetimedReference(base_ref, factor=f, segments=segs)
            res = simulate_cycle(
                cfg,
                ref,
                cartesian=args.cartesian,
                contact_parts=args.parts,
                supply=supply,
                method=args.method,
                target_payload_kg=target,
                stop_ramp_s=ramp,
                diagnose_strict=args.diagnose_strict,
                soil_after_stop=args.soil_after_stop,
                exit_phase=args.exit_phase,
                exit_s=args.exit_s,
                exit_clearance_m=args.exit_clearance_m,
                exit_margin=args.exit_margin,
                handover=args.handover,
                handover_s=args.handover_s,
                post_stop_mode=args.post_stop_mode,
                post_stop_veps=args.post_stop_veps,
                fill_stop=args.fill_stop,
                record_trace=args.record_trace is not None,
            )
            if args.record_trace is not None:
                res, trace = res
                res["trace_csv"] = str(
                    write_trace_csv(trace, args.record_trace / f"{cfg.soil}_f{f:g}.csv")
                )
        except Exception as exc:  # noqa: BLE001 - recorded per factor, run continues
            res = dict(error=f"{type(exc).__name__}: {exc}", error_tb=traceback.format_exc())
        res["mode"] = args.mode
        if args.retime_segments is not None:
            res["retime_segments"] = args.retime_segments
        res["factor"] = f
        res.update(
            soil=cfg.soil, contact_parts=args.parts, rtol=float(cfg.rtol), wall_s=time.perf_counter() - started
        )
        rows.append(res)
        print(json.dumps(res, allow_nan=True), flush=True)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    if any("error" in r for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
