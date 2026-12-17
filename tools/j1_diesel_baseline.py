"""Provisional coupled diesel-shaft baseline over a verified hydraulic power trace.

WARNING — EVIDENCE CLASSIFICATION:
No OEM DE08TIS BSFC map is bundled (see EXT-4). The surrogate map below is anchored
ONLY to the three published DX300LCA brochure points (147 kW net @ 1900 rpm,
86 kgf·m = 843.3719 N·m @ 1300 rpm, and 165 g/(PS·h) = 224.3376 g/kWh at rated).
All part-load BSFC curvature, idle fuel rates, shaft inertia, auxiliary loads, and
pump efficiencies are ESTIMATED / [CHECK] bracketed surrogates. Do not cite these
fuel numbers as verified OEM predictions.
"""

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from dx300sim.j1_engine import DieselMap

# Published DX300LCA brochure anchors (docs/parameters/PARAMETER_EVIDENCE_REGISTER.csv)
RATED_POWER_W = 147_000.0  # SAE J1349 net, LCA brochure pp. 1, 12
RATED_RPM = 1900.0
RATED_RAD_S = RATED_RPM * math.pi / 30.0
RATED_TORQUE_NM = RATED_POWER_W / RATED_RAD_S  # 738.814 N·m
PEAK_TORQUE_RPM = 1300.0
PEAK_TORQUE_NM = 86.0 * 9.80665  # 843.3719 N·m @ 1300 rpm
RATED_BSFC_G_KWH = 165.0 / 0.73549875  # 224.3376 g/kWh @ rated point only

# ESTIMATED standard diesel fuel constants [CHECK]
DIESEL_DENSITY_KG_L = 0.835
DIESEL_LHV_KJ_KG = 42_700.0

SURROGATE_SOURCE = (
    "PROVISIONAL SYNTHETIC SURROGATE — NOT AN OEM MAP; anchored only to DX300LCA "
    "brochure rated point (147 kW net @ 1900 rpm, 843.37 N·m @ 1300 rpm, "
    "224.34 g/kWh rated). Part-load curvature, idle fuel, inertia, aux and pump "
    "efficiency are ESTIMATED (EXT-4 pending)."
)


@dataclass(frozen=True)
class SurrogateBracket:
    """ESTIMATED / [CHECK] bracketed powertrain assumptions."""

    name: str
    pump_efficiency: float  # overall mechanical * volumetric pump efficiency
    aux_kw: float  # additional auxiliary shaft load above SAE J1349 net curve
    bsfc_scale: float  # multiplier on part-load BSFC penalty above rated
    idle_kg_s_rated: float  # ESTIMATED unloaded fuel flow at 1900 rpm [kg/s]
    inertia_kg_m2: float  # ESTIMATED engine + flywheel + pump shaft inertia [kg·m²]
    target_rpm: float = RATED_RPM
    kp_nm_per_rads: float = 120.0  # ESTIMATED governor proportional gain
    ki_nm_per_rad: float = 180.0  # ESTIMATED governor integral gain


BRACKETS = {
    "optimistic": SurrogateBracket(
        name="optimistic",
        pump_efficiency=0.90,
        aux_kw=0.0,
        bsfc_scale=0.70,
        idle_kg_s_rated=0.00045,  # ~1.62 kg/h
        inertia_kg_m2=3.5,
    ),
    "nominal": SurrogateBracket(
        name="nominal",
        pump_efficiency=0.85,
        aux_kw=8.0,
        bsfc_scale=1.00,
        idle_kg_s_rated=0.00065,  # ~2.34 kg/h
        inertia_kg_m2=2.5,
    ),
    "conservative": SurrogateBracket(
        name="conservative",
        pump_efficiency=0.78,
        aux_kw=15.0,
        bsfc_scale=1.35,
        idle_kg_s_rated=0.00090,  # ~3.24 kg/h
        inertia_kg_m2=1.8,
    ),
}


def build_surrogate_map(bsfc_scale: float = 1.0, idle_kg_s_rated: float = 0.00065) -> DieselMap:
    """Construct a smooth provisional DieselMap anchored to the brochure points."""
    if not np.isfinite([bsfc_scale, idle_kg_s_rated]).all() or min(bsfc_scale, idle_kg_s_rated) <= 0:
        raise ValueError("Invalid surrogate map scaling")
    rpms = np.array([850.0, 1100.0, 1300.0, 1600.0, 1900.0, 2050.0])
    speeds = rpms * math.pi / 30.0
    # ESTIMATED full-load torque envelope passing through 843.37 @ 1300 and 738.81 @ 1900 rpm.
    max_torque = np.array([620.0, 770.0, PEAK_TORQUE_NM, 805.0, RATED_TORQUE_NM, 660.0])
    loads = np.array([0.15, 0.30, 0.50, 0.75, 0.90, 1.00])
    # ESTIMATED part-load BSFC penalty relative to rated point (0 penalty at 1900 rpm, load=1.0).
    base_penalty = np.array(
        [
            [115.0, 62.0, 30.0, 12.0, 10.0, 14.0],  # 850 rpm
            [100.0, 52.0, 22.0, 5.0, 4.0, 8.0],     # 1100 rpm
            [92.0, 44.0, 16.0, 0.0, -2.0, 4.0],     # 1300 rpm
            [90.0, 42.0, 15.0, -2.0, -4.0, 2.0],    # 1600 rpm
            [98.0, 48.0, 20.0, 2.0, -1.0, 0.0],     # 1900 rpm (rated anchor = 0 at load 1.0)
            [108.0, 56.0, 26.0, 8.0, 5.0, 8.0],     # 2050 rpm
        ]
    )
    bsfc = np.maximum(RATED_BSFC_G_KWH + bsfc_scale * base_penalty, 180.0)
    # Idle fuel scales roughly linearly with friction speed (ESTIMATED).
    idle = idle_kg_s_rated * (0.35 + 0.65 * (rpms / RATED_RPM))
    return DieselMap(
        speed_rad_s=speeds,
        max_torque_nm=max_torque,
        load_fraction=loads,
        bsfc_g_kwh=bsfc,
        idle_kg_s=idle,
        source=SURROGATE_SOURCE,
    )


def simulate_shaft(
    t_s,
    hyd_kw,
    total_lpm,
    bracket: SurrogateBracket,
    *,
    payload_kg: float = 0.0,
    n_pumps: int = 2,
    engine_map: DieselMap | None = None,
):
    """Integrate J dω/dt = τ_eng - τ_pump - τ_aux with a clamped PI governor.

    Handles duplicate timestamps at hold boundaries by skipping zero-length intervals.
    Uses sub-stepped RK4 so shaft energy balance closes tightly.
    """
    t = np.asarray(t_s, dtype=float)
    p_hyd = np.asarray(hyd_kw, dtype=float)
    q_lpm = np.asarray(total_lpm, dtype=float)
    if t.ndim != 1 or t.shape != p_hyd.shape or t.shape != q_lpm.shape or len(t) < 2:
        raise ValueError("Expected matching 1-D trace arrays of length >= 2")
    if not np.isfinite([t, p_hyd, q_lpm]).all() or np.any(np.diff(t) < 0):
        raise ValueError("Trace arrays must be finite with nondecreasing times")
    if not np.isfinite([payload_kg]) or payload_kg < 0:
        raise ValueError("payload_kg must be finite and nonnegative")
    if not 0 < bracket.pump_efficiency <= 1.0 or bracket.aux_kw < 0 or bracket.inertia_kg_m2 <= 0:
        raise ValueError("Invalid bracket parameters")

    emap = engine_map or build_surrogate_map(bracket.bsfc_scale, bracket.idle_kg_s_rated)
    w_ref = bracket.target_rpm * math.pi / 30.0
    w_min_map, w_max_map = float(emap.speed[0]), float(emap.speed[-1])
    if not w_min_map <= w_ref <= w_max_map:
        raise ValueError("target_rpm outside engine map range")

    w = w_ref
    e_int = 0.0
    J = bracket.inertia_kg_m2
    eta = bracket.pump_efficiency
    aux_w = bracket.aux_kw * 1000.0
    w_init = w

    w_min_obs = w_max_obs = w
    max_load_frac = 0.0
    torque_limited_s = 0.0
    max_disp_cc_rev = 0.0
    peak_pump_shaft_kw = 0.0
    peak_brake_kw = 0.0
    speed_boundary_hit = False
    infeasible_overload = False
    stopped_at_s = None
    boundary_clamp_j = 0.0

    hyd_j = pump_j = aux_j = brake_j = fuel_kg = 0.0

    def eval_point(w_cur, e_cur, ph_w):
        w_clamped = min(max(w_cur, w_min_map), w_max_map)
        t_pump = (max(ph_w, 0.0) / eta) / w_clamped
        t_aux = aux_w / w_clamped
        err = w_ref - w_clamped
        t_req = max(0.0, t_aux + bracket.kp_nm_per_rads * err + bracket.ki_nm_per_rad * e_cur)
        pt = emap.point(w_clamped, t_req, t_pump, t_aux, J)
        return pt, t_req, err

    for i in range(len(t) - 1):
        dt_full = float(t[i + 1] - t[i])
        if dt_full <= 0.0:
            continue
        # Sub-step to <= 0.0025 s for tight shaft-energy closure.
        n_sub = max(1, int(math.ceil(dt_full / 0.0025)))
        h = dt_full / n_sub
        ph0, ph1 = max(float(p_hyd[i]), 0.0) * 1000.0, max(float(p_hyd[i + 1]), 0.0) * 1000.0
        q0, q1 = max(float(q_lpm[i]), 0.0), max(float(q_lpm[i + 1]), 0.0)
        for s in range(n_sub):
            f0, f1 = s / n_sub, (s + 1) / n_sub
            fm = 0.5 * (f0 + f1)
            ph_a = ph0 + (ph1 - ph0) * f0
            ph_m = ph0 + (ph1 - ph0) * fm
            ph_b = ph0 + (ph1 - ph0) * f1
            q_m = q0 + (q1 - q0) * fm

            pt1, _, err1 = eval_point(w, e_int, ph_a)
            w2 = w + 0.5 * h * pt1.alpha_rad_s2
            e2 = e_int + 0.5 * h * (0.0 if (pt1.unserved_nm > 0 and err1 > 0) else err1)
            pt2, _, err2 = eval_point(w2, e2, ph_m)
            w3 = w + 0.5 * h * pt2.alpha_rad_s2
            e3 = e_int + 0.5 * h * (0.0 if (pt2.unserved_nm > 0 and err2 > 0) else err2)
            pt3, _, err3 = eval_point(w3, e3, ph_m)
            w4 = w + h * pt3.alpha_rad_s2
            e4 = e_int + h * (0.0 if (pt3.unserved_nm > 0 and err3 > 0) else err3)
            pt4, _, err4 = eval_point(w4, e4, ph_b)

            dw = (h / 6.0) * (
                pt1.alpha_rad_s2 + 2 * pt2.alpha_rad_s2 + 2 * pt3.alpha_rad_s2 + pt4.alpha_rad_s2
            )
            de = (h / 6.0) * (
                (0.0 if (pt1.unserved_nm > 0 and err1 > 0) else err1)
                + 2 * (0.0 if (pt2.unserved_nm > 0 and err2 > 0) else err2)
                + 2 * (0.0 if (pt3.unserved_nm > 0 and err3 > 0) else err3)
                + (0.0 if (pt4.unserved_nm > 0 and err4 > 0) else err4)
            )
            w_next = w + dw
            if w_next < w_min_map or w_next > w_max_map:
                speed_boundary_hit = True
                infeasible_overload = w_next < w_min_map
                stopped_at_s = float(t[i] + s * h)
                break

            # Simpson quadrature matching RK4 stages
            hyd_j += (h / 6.0) * (ph_a + 4 * ph_m + ph_b)
            pump_j += (h / 6.0) * (pt1.pump_w + 2 * pt2.pump_w + 2 * pt3.pump_w + pt4.pump_w)
            aux_j += (h / 6.0) * (pt1.aux_w + 2 * pt2.aux_w + 2 * pt3.aux_w + pt4.aux_w)
            brake_j += (h / 6.0) * (pt1.brake_w + 2 * pt2.brake_w + 2 * pt3.brake_w + pt4.brake_w)
            fuel_kg += (h / 6.0) * (
                pt1.fuel_kg_s + 2 * pt2.fuel_kg_s + 2 * pt3.fuel_kg_s + pt4.fuel_kg_s
            )

            w_mid = min(max(0.5 * (w + w_next), w_min_map), w_max_map)
            w_min_obs = min(w_min_obs, w_next)
            w_max_obs = max(w_max_obs, w_next)
            limit_t = float(np.interp(w_mid, emap.speed, emap.limit))
            max_load_frac = max(max_load_frac, pt2.torque_nm / limit_t)
            if pt2.unserved_nm > 1e-6:
                torque_limited_s += h
            rpm_mid = w_mid * 30.0 / math.pi
            max_disp_cc_rev = max(max_disp_cc_rev, q_m * 1000.0 / rpm_mid / n_pumps)
            peak_pump_shaft_kw = max(peak_pump_shaft_kw, pt2.pump_w / 1000.0)
            peak_brake_kw = max(peak_brake_kw, pt2.brake_w / 1000.0)

            w = w_next
            e_int = e_int + de
        if speed_boundary_hit:
            break

    duration_s = float((stopped_at_s if stopped_at_s is not None else t[-1]) - t[0])
    ke_delta_j = 0.5 * J * (w * w - w_init * w_init)
    shaft_res_j = brake_j - pump_j - aux_j - ke_delta_j
    brake_kwh = brake_j / 3.6e6
    fuel_g = fuel_kg * 1000.0
    fuel_l = fuel_kg / DIESEL_DENSITY_KG_L
    lhv_kj = fuel_kg * DIESEL_LHV_KJ_KG
    hyd_kj = hyd_j / 1000.0
    brake_kj = brake_j / 1000.0
    pump_kj = pump_j / 1000.0
    aux_kj = aux_j / 1000.0
    w_min_rpm = w_min_obs * 30.0 / math.pi
    w_max_rpm = w_max_obs * 30.0 / math.pi
    droop_rpm = bracket.target_rpm - w_min_rpm

    return dict(
        bracket=bracket.name,
        evidence="PROVISIONAL_SURROGATE_NOT_OEM",
        duration_s=duration_s,
        payload_kg=float(payload_kg),
        pump_efficiency=eta,
        aux_kw=bracket.aux_kw,
        target_rpm=bracket.target_rpm,
        min_rpm=w_min_rpm,
        max_rpm=w_max_rpm,
        max_droop_rpm=droop_rpm,
        max_droop_pct=100.0 * droop_rpm / bracket.target_rpm,
        speed_boundary_hit=speed_boundary_hit,
        infeasible_overload=infeasible_overload,
        stopped_at_s=stopped_at_s,
        boundary_clamp_J=boundary_clamp_j,
        max_load_fraction=max_load_frac,
        torque_limited_s=torque_limited_s,
        max_disp_per_pump_cc_rev=max_disp_cc_rev,
        peak_pump_shaft_kw=peak_pump_shaft_kw,
        peak_brake_kw=peak_brake_kw,
        hyd_kJ=hyd_kj,
        pump_shaft_kJ=pump_kj,
        pump_loss_kJ=pump_kj - hyd_kj,
        aux_kJ=aux_kj,
        brake_kJ=brake_kj,
        kinetic_delta_J=ke_delta_j,
        shaft_residual_J=shaft_res_j,
        fuel_g=fuel_g,
        fuel_L=fuel_l,
        fuel_L_per_h=(fuel_l * 3600.0 / duration_s) if duration_s > 0 else 0.0,
        effective_bsfc_g_kwh=(fuel_g / brake_kwh) if brake_kwh > 1e-9 else float("nan"),
        fuel_g_per_tonne=(fuel_g / (payload_kg / 1000.0)) if payload_kg > 0 else float("nan"),
        lhv_kJ=lhv_kj,
        thermal_loss_kJ=lhv_kj - brake_kj,
        engine_thermal_eff_pct=(100.0 * brake_kj / lhv_kj) if lhv_kj > 0 else 0.0,
        overall_hyd_eff_pct=(100.0 * hyd_kj / lhv_kj) if lhv_kj > 0 else 0.0,
    )


def main():
    from dx300sim.j1_cycle_env import CycleEnv
    from tools.j1_protocol import config
    from tools.j1_retime import RetimedReference, simulate_cycle
    from tools.j1_screen import NET_KW

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("dig", "uniform"), default="dig")
    parser.add_argument("--factor", type=float, default=1.35)
    parser.add_argument("--cartesian", action="store_true")
    parser.add_argument("--power-channel", choices=("ind_kw", "bank_kw", "common_kw"), default="bank_kw")
    parser.add_argument("--strict", action="store_true")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()

    cfg = config()
    base_ref = CycleEnv(cfg).ref
    segs = ("dig",) if args.mode == "dig" else None
    ref = RetimedReference(base_ref, factor=args.factor, segments=segs)
    supply = dict(shaft_kw=NET_KW, efficiency=1.0, reject_shortfall=True) if args.strict else None
    summary, trace = simulate_cycle(cfg, ref, cartesian=args.cartesian, supply=supply, record_trace=True)
    results = []
    for name in ("optimistic", "nominal", "conservative"):
        res = simulate_shaft(
            trace["t_s"],
            trace[args.power_channel],
            trace["total_lpm"],
            BRACKETS[name],
            payload_kg=summary["payload_kg"],
        )
        res.update(
            mode=args.mode,
            factor=args.factor,
            cartesian=args.cartesian,
            power_channel=args.power_channel,
            cycle_strict_feasible=summary["strict_feasible"],
            cycle_gross_kJ=summary["gross_kJ"],
        )
        results.append(res)
        print(json.dumps(res, allow_nan=True), flush=True)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text("\n".join(json.dumps(r) for r in results) + "\n")


if __name__ == "__main__":
    main()
