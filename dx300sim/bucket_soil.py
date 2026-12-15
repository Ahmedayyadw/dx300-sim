"""Lab L22 part 2: bucket-soil force model along the dig phase of the Lab 21 cycle.

Five force components act on the bucket while it digs (component list after Hemami 1994 and
Luengo, Singh & Cannon 1998; each term written here in its simplest physical form):
  1 cutting   : FEE cutting force of the cutting edge (dx300sim/soil.fee_force), at depth d and rake
                angle alpha; on the bucket it opposes the travel (H) and pulls the edge down (V)
  2 weight    : m_s g of the soil already in the bucket (in the joint gravity torque G(q, payload))
  3 inertia   : -m_s a_tip, the soil in the bucket accelerates with the tip
  4 friction  : soil sliding into the bucket over its floor, tan(delta) * m_s g, opposing the travel
  5 penetration: teeth pushed into the soil, sigma_pen * A_teeth, opposing the travel (only while d > 0)
Fill: the bucket takes the soil it sweeps, V += w d |v| dt, capped at the heaped capacity.

Geometry: the ground surface is the horizontal line through the tip at the start of the dig (the tip
touches the surface there); d = depth of the tip below it. Blade = bucket floor line from the tip
towards the bucket pivot; alpha = angle between that line and the reversed travel direction,
clipped to [10, 90] deg (the FEE is not defined outside).
Quasi-static check: the joint torques the soil asks for, tau = G(q, m_s) + J^T F (F = components 1,3,4,5),
are compared with the relief torque limits of each joint (flex8dof.relief_limits).
"""
import math

import numpy as np

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import soil as S

BUCKET_CAPACITY_M3 = 1.27   # heaped, OFFICIAL (DX300LCA)
TEETH_AREA_M2 = 0.0075      # 5 teeth x 50 mm x 30 mm tip, ESTIMATED
SIGMA_PEN_PA = {"sand": 1.0e6, "clay": 1.5e6, "gravel": 3.0e6}   # penetration resistance, ESTIMATED (cone-index order)


def kin(q, p):
    """Tip and bucket-pivot positions (radius, height) and the planar tip Jacobian d(tip)/d(q2, q3, q4)."""
    ph = np.cumsum(q[1:4]); L = p['L']
    tip = np.array([p['r0'] + np.sum(L*np.cos(ph)), p['z0'] + np.sum(L*np.sin(ph))])
    piv = tip - L[2]*np.array([math.cos(ph[2]), math.sin(ph[2])])
    J = np.zeros((2, 3))
    for k in range(3):
        J[:, k] = [-np.sum(L[k:]*np.sin(ph[k:])), np.sum(L[k:]*np.cos(ph[k:]))]
    return tip, piv, J


def dig_forces(ref, p, soil_key, width=S.BUCKET_WIDTH_M, dt=0.01, seg_name="dig"):
    """Force profile along the reference dig segment of a Lab 21 cycle.Reference."""
    soil = S.SOILS[soil_key]
    seg = next(s for s in ref.segments if s['name'] == seg_name)
    ts = np.arange(seg['t_start'], seg['t_move'] + 1e-9, dt)
    q0, _ = ref(ts[0]); z_surf = kin(q0, p)[0][1]
    tmin_all, tmax_all = [], []
    out = {k: [] for k in ("t", "x", "z", "d", "alpha", "V_m3", "m_s", "F_cut", "F_w", "F_in", "F_fr",
                           "F_pen", "F_tot", "tau_boom", "tau_arm", "tau_bkt", "use_boom", "use_arm", "use_bkt")}
    V = 0.0; v_prev = None
    for t in ts:
        q, qd = ref(t)
        tip, piv, J = kin(q, p)
        v = J @ qd[1:4]; sp = float(np.linalg.norm(v))
        a = (v - v_prev)/dt if v_prev is not None else np.zeros(2); v_prev = v
        d = max(z_surf - tip[1], 0.0)
        u = v/sp if sp > 1e-6 else np.array([-1.0, 0.0])          # travel direction
        b = (piv - tip)/np.linalg.norm(piv - tip)                  # blade, from the edge up the floor
        alpha = math.degrees(math.acos(float(np.clip(b @ -u, -1, 1))))
        alpha_c = min(max(alpha, 10.0), 90.0)
        V = min(V + width*d*sp*dt, BUCKET_CAPACITY_M3); m_s = soil.rho*V
        r = S.fee_force(d, alpha_c, soil, width)
        n_down = np.array([0.0, -1.0])
        F_cut = -r['H']*u + r['V']*n_down
        F_w = m_s*S.G*n_down                                       # reported; enters through G(q, m_s)
        F_in = -m_s*a
        F_fr = -math.tan(math.radians(soil.delta_deg))*m_s*S.G*u if d > 0 else np.zeros(2)
        F_pen = -SIGMA_PEN_PA[soil_key]*TEETH_AREA_M2*u if d > 0 else np.zeros(2)
        F_ext = F_cut + F_in + F_fr + F_pen
        pp = C.with_payload(p, m_s)
        tau = F.fd.G(q, pp['P'])[1:4] + J.T @ F_ext
        tmin, tmax = F.relief_limits(q, p)
        use = [tau[i]/tmax[i+1] if tau[i] >= 0 else tau[i]/tmin[i+1] for i in range(3)]   # 1.0 = relief
        for k, val in zip(out, (t, tip[0], tip[1], d, alpha, V, m_s, np.linalg.norm(F_cut), np.linalg.norm(F_w),
                                np.linalg.norm(F_in), np.linalg.norm(F_fr), np.linalg.norm(F_pen),
                                np.linalg.norm(F_ext + F_w), tau[0], tau[1], tau[2], *use)):
            out[k].append(float(val))
    return {k: np.array(v) for k, v in out.items()}
