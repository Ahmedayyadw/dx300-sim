"""Lab L22 part 2: bucket-soil force model along the dig phase of the Lab 21 cycle.

Five force components act on the bucket while it digs (component list after Hemami 1994 and
Luengo, Singh & Cannon 1998; each term written here in its simplest physical form):
  1 cutting   : FEE cutting force of the cutting edge (dx300sim/soil.fee_force), at depth d and rake
                angle alpha; on the bucket it opposes the travel (H) and pulls the edge down (V)
  2 weight    : m_s g of the soil already in the bucket (in the joint gravity torque G(q, payload))
  3 inertia   : -m_s a_tip, the soil in the bucket accelerates with the tip
  4 friction  : soil sliding into the bucket over its floor, tan(delta) * m_s g, opposing the travel
  5 penetration: teeth pushed into the soil, sigma_pen * A_teeth, opposing the travel (only while d > 0)
Fill: estimated forward sweep with no collection on exit, capped at the heaped capacity.

Geometry: the ground surface is the horizontal line through the tip at the start of the dig (the tip
touches the surface there); d = depth of the tip below it. Blade = bucket floor line from the tip
towards the bucket pivot; alpha = angle between that line and the reversed travel direction,
clipped to [10, 90] deg (the FEE is not defined outside).
Quasi-static check: the joint torques the soil asks for, tau = G(q, m_s) - J^T F (F = components 1,3,4,5),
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


def cutting_vector(u, drag, normal):
    """Local travel basis. Rotate inward travel CCW to point down on a level cut."""
    return -drag*u + normal*np.array([-u[1],u[0]])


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
        V = min(V + width*d*(sp if v[1] <= 0 else 0.)*dt, BUCKET_CAPACITY_M3); m_s = soil.rho*V
        r = S.fee_force(d, alpha_c, soil, width)
        n_down = np.array([0.0, -1.0])
        F_cut = cutting_vector(u, r['H'], r['V'])
        F_w = m_s*S.G*n_down                                       # reported; enters through G(q, m_s)
        F_in = -m_s*a
        F_fr = -math.tan(math.radians(soil.delta_deg))*m_s*S.G*u if d > 0 else np.zeros(2)
        F_pen = -SIGMA_PEN_PA[soil_key]*TEETH_AREA_M2*u if d > 0 else np.zeros(2)
        F_ext = F_cut + F_in + F_fr + F_pen
        pp = C.with_payload(p, m_s)
        tau = F.fd.G(q, pp['P'])[1:4] - J.T @ F_ext
        tmin, tmax = F.relief_limits(q, p)
        use = [tau[i]/tmax[i+1] if tau[i] >= 0 else tau[i]/tmin[i+1] for i in range(3)]   # 1.0 = relief
        for k, val in zip(out, (t, tip[0], tip[1], d, alpha, V, m_s, np.linalg.norm(F_cut), np.linalg.norm(F_w),
                                np.linalg.norm(F_in), np.linalg.norm(F_fr), np.linalg.norm(F_pen),
                                np.linalg.norm(F_ext + F_w), tau[0], tau[1], tau[2], *use)):
            out[k].append(float(val))
    return {k: np.array(v) for k, v in out.items()}


def fee_table(soil, width, alphas_deg=np.arange(10.0, 90.01, 1.0), depths=np.arange(0.0, 1.001, 0.01)):
    """Vectorised FEE (same equations as soil.fee_force, critical beta per (alpha, d)): P[alpha, d] [N]."""
    ph, de = math.radians(soil.phi_deg), math.radians(soil.delta_deg)
    a = np.radians(alphas_deg)[:, None, None]; d = depths[None, :, None]
    b = np.radians(np.linspace(5.0, 85.0, 400))[None, None, :]
    den = np.cos(a + de) + np.sin(a + de)/np.tan(b + ph)
    cot_a, cot_b, cot_bp = 1/np.tan(a), 1/np.tan(b), 1/np.tan(b + ph)
    Ng = (cot_a + cot_b)/2/den; Nc = (1 + cot_b*cot_bp)/den; Na = (1 - cot_a*cot_bp)/den
    P = (soil.rho*S.G*d**2*Ng + soil.c*d*Nc + soil.ca*d*Na)*width
    P = np.where((den > 0) & (b + ph < math.pi/2 + math.radians(40)), P, np.inf)
    return alphas_deg, depths, P.min(axis=2)


class SoilContact:
    """Soil on the bucket inside the closed-loop cycle (Lab 25), same five components as dig_forces().
    Held over each control step (cutting, floor friction, teeth penetration); the soil weight and inertia act
    through the payload mass, which run_cycle sets to m_s each step. At the start of the step the state gives
    depth, travel direction and rake angle; the fill volume and the soil mass are integrated from the actual tip motion. Travel direction
    falls back to the reference tip velocity when the bucket is stalled, so the resistance never pushes the
    bucket backwards (it only opposes the commanded digging motion)."""

    def __init__(self, soil_key, width=S.BUCKET_WIDTH_M, *, soil=None, penetration_pa=None, fill_mode="vertical_gate"):
        if fill_mode not in ("vertical_gate", "mouth_sweep", "projected"):
            raise ValueError("fill_mode must be 'vertical_gate', 'mouth_sweep', or 'projected'")
        self.fill_mode = fill_mode
        self.penetration_pa = SIGMA_PEN_PA.get(soil_key, penetration_pa) if penetration_pa is None else penetration_pa
        if self.penetration_pa is None or not np.isfinite(self.penetration_pa) or self.penetration_pa<0:
            raise ValueError("Specify penetration_pa for a custom soil")
        if soil is None and soil_key not in S.SOILS:
            raise ValueError("Unknown soil")
        self.key, self.soil, self.width = soil_key, soil or S.SOILS[soil_key], width
        S.fee_force(0,45,self.soil,width)
        self.al, self.dp, self.P = fee_table(self.soil, width)
        self.z_surf = None; self.V = 0.0; self.v_prev = None; self.log = []

    @property
    def m_s(self):
        return self.soil.rho*self.V

    def fee(self, d, alpha):
        if not np.isfinite([d,alpha]).all() or not self.al[0]<=alpha<=self.al[-1] or d<0:
            raise ValueError("Invalid depth or rake")
        if d>self.dp[-1]:
            return S.fee_force(d,alpha,self.soil,self.width)["P"]
        i = int(round(alpha-self.al[0]))
        value = np.interp(d,self.dp,self.P[i])
        if not np.isfinite(value):
            raise ValueError("Inadmissible wedge")
        if value < 0:
            H, _ = S.blade_components(value, math.radians(alpha), math.radians(self.soil.delta_deg), d, self.width, self.soil.ca)
            if H < 0:
                raise ValueError("Inadmissible wedge")
        return value

    def fee_linear(self, d, alpha):
        """FEE force [N] from the same table as fee(), linear in alpha between the 1-deg rows.

        fee() takes the nearest row, so it steps at every half degree (clay: +12 % at 10.5 deg, d = 0.3 m).
        Inside the ODE (resist_smooth) that step stalls the stiff solver: the closed loop holds alpha on
        it (clay post-stop, 20 Dec 2026). Equal to fee() at whole-degree alpha and beyond the table depth."""
        if not np.isfinite([d, alpha]).all() or not self.al[0] <= alpha <= self.al[-1] or d < 0:
            raise ValueError("Invalid depth or rake")
        if d > self.dp[-1]:
            return S.fee_force(d, alpha, self.soil, self.width)["P"]
        f = alpha - self.al[0]
        i = min(int(math.floor(f)), len(self.al) - 2)
        w = f - i
        value = (1.0 - w) * np.interp(d, self.dp, self.P[i]) + w * np.interp(d, self.dp, self.P[i + 1])
        if not np.isfinite(value) or value < 0:
            raise ValueError("Inadmissible wedge")
        return value

    def resist_smooth(self, x, p, v_eps):
        """Post-stop resistance as a continuous function of state (fix A, opt-in). Pure: no state change.

        Same force terms as step(), with the tip direction u = v/|v| scaled by |v|/sqrt(|v|^2+v_eps^2).
        The force vanishes continuously at zero tip speed (viscous-like inside |v| < v_eps) and keeps its
        full magnitude above it, so no sign flip occurs inside the ODE. Used on the frozen post-stop path only.
        The FEE table is read with fee_linear (continuous in alpha); step() keeps the nearest row."""
        q, qd = x[:4], x[4:8]
        tip, piv, J = kin(q, p)
        v = J @ qd[1:4]
        vn = float(np.linalg.norm(v))
        s_v = vn / math.sqrt(vn * vn + v_eps * v_eps) if vn > 0 else 0.0
        u = v / vn if vn > 1e-12 else np.array([-1.0, 0.0])
        d = max(self.z_surf - tip[1], 0.0)
        if d <= 0:
            return np.zeros(2)
        bl = (piv - tip) / np.linalg.norm(piv - tip)
        alpha = math.degrees(math.acos(float(np.clip(bl @ -u, -1, 1))))
        alpha_c = min(max(alpha, 10.0), 90.0)
        Pc = self.fee_linear(d, alpha_c)  # continuous in alpha: the solver steps through this force
        de = math.radians(self.soil.delta_deg); ar = math.radians(alpha_c)
        F_cut = cutting_vector(u, *S.blade_components(Pc, ar, de, d, self.width, self.soil.ca))
        F_fr = -math.tan(de) * self.m_s * S.G * u
        F_pen = -self.penetration_pa * TEETH_AREA_M2 * u
        return s_v * (F_cut + F_fr + F_pen)

    def step(self, x, qd_ref, p, dt, freeze_fill=False):
        if dt<=0 or not np.isfinite(np.r_[x,qd_ref,dt]).all():
            raise ValueError("Expected finite state and positive step")
        q, qd = x[:4], x[4:8]
        tip, piv, J = kin(q, p)
        if self.z_surf is None:
            self.z_surf = tip[1]
        v = J @ qd[1:4]; v_ref = J @ qd_ref[1:4]
        u = v if np.linalg.norm(v) > 1e-12 else v_ref
        u = u/np.linalg.norm(u) if np.linalg.norm(u) > 1e-12 else np.array([-1.0, 0.0])
        a = (v - self.v_prev)/dt if self.v_prev is not None else np.zeros(2); self.v_prev = v
        d = max(self.z_surf - tip[1], 0.0)
        # ESTIMATED swept volume. No fill at dwell or reverse.
        bl = (piv - tip)/np.linalg.norm(piv - tip)
        if self.fill_mode == "mouth_sweep":
            # Inward sweep across the cutting edge (-bl points forward out of the bucket mouth).
            forward = max(0., float(v @ (-bl))) if np.linalg.norm(v_ref) > 1e-9 else 0.
        else:
            speed = np.linalg.norm(v_ref)
            forward = max(0., float(v@v_ref)/speed) if speed>1e-9 else 0.
            if self.fill_mode == "vertical_gate" and (v[1] > 0 or v_ref[1] > 0):  # ESTIMATED exit criterion
                forward = 0.
        if not freeze_fill:  # opt-in: after the fill stop the collected soil mass is held fixed
            self.V = min(self.V + self.width*d*forward*dt, BUCKET_CAPACITY_M3)
        alpha = math.degrees(math.acos(float(np.clip(bl @ -u, -1, 1)))); alpha_c = min(max(alpha, 10.0), 90.0)
        Pc = self.fee(d, alpha_c) if d > 0 else 0.0
        de = math.radians(self.soil.delta_deg); ar = math.radians(alpha_c)
        F_cut = cutting_vector(u, *S.blade_components(Pc, ar, de, d, self.width, self.soil.ca))
        F_w = self.m_s*S.G*np.array([0.0, -1.0]); F_in = -self.m_s*a
        F_fr = -math.tan(de)*self.m_s*S.G*u if d > 0 else np.zeros(2)
        F_pen = -self.penetration_pa*TEETH_AREA_M2*u if d > 0 else np.zeros(2)
        # the soil weight and inertia enter the closed loop as bucket payload mass (run_cycle updates the
        # payload to m_s every control step); an explicit -m_s*a from the previous step's acceleration,
        # held over the next step, is an unstable algebraic loop (first Lab 25 stiff-dig run, 15 Dec 2026)
        Fx = F_cut + F_fr + F_pen
        self.F_tip = Fx.copy()             # last soil force on the tip (r, z) [N], for the pin loads
        self.log.append(dict(d=d, V=self.V, F_cut=np.linalg.norm(F_cut), F_w=np.linalg.norm(F_w),
                             F_in=np.linalg.norm(F_in), F_fr=np.linalg.norm(F_fr), F_pen=np.linalg.norm(F_pen),
                             F_tot=np.linalg.norm(Fx), Fr=float(Fx[0]), Fz=float(Fx[1]), tip_r=float(tip[0]), tip_z=float(tip[1]),
                             piv_r=float(piv[0]), piv_z=float(piv[1]), m_s=self.m_s))   # vector + points: 3D-4 soil cross-check
        return np.concatenate([[0.0], J.T @ Fx])
