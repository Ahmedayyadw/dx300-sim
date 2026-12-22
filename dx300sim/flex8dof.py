"""Fast Python model of the DX300 8-DOF flexible-joint upper body (swing, boom, arm, bucket).

Same equations and parameters as matlab/flex8dof (dx300_params.m, kvec.m, dyn_flex.m,
relief_limits.m, trapref.m), with the closed-form M, G, h of flex8dof_dyn.py.
Checked against the verified numerical port in tests/test_flex8dof_*.py.
State x = [q(4), qd(4), th(4), thd(4)]; q = link angles, th = actuator angles.
"""
import math

import numpy as np

from dx300sim import flex8dof_dyn as fd
from dx300sim import dx300_params as DP

_SPLINES = {}
_TABS = {}   # arm/bucket cylinder tables, built once per process (pins are constants)


def params(relief=True, foot=(0.120, 1.85), bucket_L=1.60):
    """Parameter dict, values and sources as matlab/flex8dof/dx300_params.m.
    foot = boom foot pin (r0, z0) [m]; (0.60, 2.00) reproduces the runs before 15 Dec 2026."""
    # boom foot pin r0 (from the swing axis), z0 (above ground): Shahna et al. 2026, Preprints.org 202610.1019,
    # DX300LC-5 (same 6.245 m boom / 3.1 m arm front), o = (0.120, 1.85) m; independently identified from the
    # official DX300LCA working range in Lab 23 as (0.101, 1.761) m. Until 15 Dec 2026: r0 0.60, z0 2.00 (PH).
    p = dict(g=9.81, r0=foot[0], z0=foot[1], I1=6.0e4, beta=1.5e9, Vh=0.003, Vh_swing=0.002, Vh_boom=None)
    # arm / bucket joint limits [deg] (relative angles), same preprint (theta_a, theta_k); used by the
    # working-range check (rl/23_working_range.py), not by the dynamics
    p['q3_lim_deg'] = (-160.0, -30.0); p['q4_lim_deg'] = (-145.0, 47.0)
    # bucket link (pivot -> cutting edge): 1.60 m placeholder (PH), used by Labs 15-20, B1 and P1;
    # 1.802 m IDENTIFIED from the ISO 6015 BOF in the Simscape model (3D-1, 16 Dec 2026), used by the J1 labs
    p['L'] = np.array([DP.BOOM_LENGTH_OFFICIAL_M, 3.10, bucket_L]); p['lc'] = np.array([2.90, 1.30, 0.70])
    p['m'] = np.array([2330., 1050., 1120.]); p['Ic'] = p['m']*p['L']**2/12
    p['cyl'] = np.array([[0.140*2**.5, 0.095*2**.5, DP.LCA_STROKE_M, 0.80],
                         [0.150, 0.105, 1.755, 0.70],
                         [0.140, 0.090, 1.150, 0.50]])
    k = np.zeros(4)
    for i in range(3):
        b, r, s, a = p['cyl'][i]; AA = math.pi/4*b**2; AB = AA - math.pi/4*r**2
        k[i+1] = p['beta']*(AA**2/(AA*s/2 + p['Vh']) + AB**2/(AB*s/2 + p['Vh']))*a**2
    p['Dm'] = 194.5e-6/(2*math.pi); p['ig'] = 1280/9.9
    k[0] = 2*p['beta']*p['Dm']**2/p['Vh_swing']*p['ig']**2
    p['k'] = k; p['K'] = np.diag(k)
    p['J'] = np.diag([0.05*p['ig']**2, 2*150*0.8**2, 150*0.7**2, 100*0.5**2])
    p['B'] = np.diag([2e3, 5e3, 3e3, 1e3])
    p['thref'] = math.atan2(-0.682, 6.208); p['Bpin'] = np.array([0.571, -0.695])
    p['Cref'] = np.array([2.629, 0.850]); p['Lclosed'] = 2.010
    # main relief 330 kgf/cm2 = 323.6 bar (DX300LCA brochure, "Working, Travel - 330 kg/cm2"); until
    # 14 Dec 2026 this was 330 bar (2 % high). Reproduce older runs with p['relief'] = 330e5.
    p['relief'] = 330*0.980665e5; p['relief_swing'] = 275e5; p['sat'] = relief
    # boom cylinder losses, as rl/boom_env_real.py (Lab 10a); off by default
    p['boom_losses'] = False
    p['Fc'] = 1900.0; p['cv'] = 2500.0          # Coulomb [N], viscous [N s/m], ESTIMATED (Li 2020 scaled)
    p['v_eps'] = 1e-3                           # m/s, smooth Coulomb (tanh), ASSUMED for the ODE
    p['Q'] = 494/60e3                           # m^3/s pump flow, OFFICIAL
    p['c_flow'] = 1e8                           # N m s/rad, stiffness of the flow-limit throttle, ASSUMED
    # arm / bucket cylinder geometry (step 5), off by default so Labs 15-17 stay reproducible.
    # Pins: Simscape model dx300_excavator, Design A (Excavator_Pin_Locations_global.xlsx): boom pins
    # A1, A2, B1, B3 are the DX300 values, the arm/bucket pins are the MathWorks defaults -> ESTIMATED
    # (Simscape arm 2.970 m vs official 3.10 m; bucket pivot -> cutting edge 1.972 m).
    p['arm_bucket_pins'] = True            # full geometry is the default model (Labs 15-17 ran with False)
    p['pins_ab'] = dict(
        B2=(1.80504051576855, 4.12687305508009), B3=(5.7103, 3.2293), C1=(5.66423534711258, 4.26413744604679),
        C2=(6.45282899816691, 3.64176675384092), C3=(7.23751289059799, 1.59793868517682),
        C4=(7.59575593435569, 0.933947442765286), E1=(8.02253937172816, 2.04405382045514),
        D1=(8.14673051743287, 1.33929256596639),
        q3_ref=math.radians(-74.49), q4_ref=math.radians(-16.92))   # relative angles in that pose
    # closed lengths unknown: the Design-A pose is taken as mid-stroke (as run_05), (PH)
    p['pins_ab']['L3_closed'] = arm_cyl(p['pins_ab']['q3_ref'], p)[0] - p['cyl'][1, 2]/2
    p['pins_ab']['L4_closed'] = bucket_cyl(p['pins_ab']['q4_ref'], p)[0] - p['cyl'][2, 2]/2
    # lookup tables of length and moment arm over the reachable range (0.05 deg steps, built once), cubic
    # interpolation at run time: same numbers to < 1e-6 relative, ~10x faster than solving the
    # four-bar linkage at every solver step (tests/test_flex8dof_forces.py)
    g = p['pins_ab']
    if not _TABS:
        for key, fn, ref in (('tab3', arm_cyl, g['q3_ref']), ('tab4', bucket_cyl, g['q4_ref'])):
            qq = ref + np.radians(np.arange(-100.0, 100.0001, 0.05))
            if key == "tab4":
                qq = qq[qq <= np.deg2rad(p["q4_lim_deg"][1])]  # beyond here the linkage can open
            vals = np.array([fn(v, p) for v in qq])
            from scipy.interpolate import CubicSpline
            _SPLINES[key] = CubicSpline(qq, vals[:,0], extrapolate=False)
            _TABS[key] = (qq, vals[:, 0].copy(), vals[:, 1].copy())
    g.update(_TABS)
    for table in _TABS.values():
        for axis in table:
            axis.flags.writeable = False
    g["tab_signature"] = _pin_signature(g)
    p['P'] = fd.params_vector(p)
    p['q0'] = np.deg2rad([0, 30, -80, -60.])
    p['tau0'] = fd.G(p['q0'], p['P'])
    p['th0'] = p['q0'] + np.linalg.solve(kvec(p['q0'], p), p['tau0'])
    M0 = fd.M(p['q0'], p['P'])
    p['D'] = np.diag(2*0.05*np.sqrt(k*np.diag(M0)))
    p['Kp'] = 0.5*p['K']
    p['Kd'] = np.diag(2*0.9*np.sqrt(np.diag(p['Kp'])*(np.diag(p['J']) + np.diag(M0))))
    p['ref'] = lambda t: np.zeros(4)
    return p


def boom_cyl(t, p):
    """Boom cylinder length L(q2) and moment arm dL/dq2 (closed form)."""
    a = t - p['thref']; c, s = math.cos(a), math.sin(a)
    cx, cy = p['Cref']; bx, by = p['Bpin']
    dx, dy = c*cx - s*cy - bx, s*cx + c*cy - by
    L = math.hypot(dx, dy)
    if not math.isfinite(L) or L <= 1e-12:
        raise ValueError("Degenerate boom cylinder length")
    dL = (dx*(-s*cx - c*cy) + dy*(c*cx - s*cy))/L
    return L, dL


def _rot(a, v):
    c, s = math.cos(a), math.sin(a)
    return np.array([c*v[0] - s*v[1], s*v[0] + c*v[1]])


def arm_cyl(q3, p, e=1e-6):
    """Arm cylinder length and moment arm dL/dq3 (only the arm-to-boom angle q3 matters)."""
    g = p['pins_ab']; B2, B3, C1 = (np.array(g[k]) for k in ('B2', 'B3', 'C1'))
    L = lambda d: float(np.linalg.norm(B3 + _rot(d, C1 - B3) - B2))
    d = q3 - g['q3_ref']
    return L(d), (L(d + e) - L(d - e))/(2*e)


def bucket_cyl(q4, p, e=1e-6):
    """Bucket cylinder length and effective moment arm dL/dq4 through the four-bar linkage
    (rocker C3-E1, link E1-D1, bucket pivot C4); only the bucket-to-arm angle q4 matters."""
    g = p['pins_ab']; C2, C3, C4, E1, D1 = (np.array(g[k]) for k in ('C2', 'C3', 'C4', 'E1', 'D1'))
    l1, l2 = np.linalg.norm(E1 - C3), np.linalg.norm(E1 - D1)

    def L(d):
        D = C4 + _rot(d, D1 - C4); v = D - C3; dd = float(np.linalg.norm(v))
        if not abs(l1-l2) < dd < l1+l2:
            raise ValueError("Bucket four-bar cannot close or is singular")
        a = (l1**2 - l2**2 + dd**2)/(2*dd); h = math.sqrt(max(l1**2 - a**2, 0.0))
        m = C3 + a*v/dd; n = np.array([-v[1], v[0]])/dd
        E = min((m + h*n, m - h*n), key=lambda c: float(np.linalg.norm(c - E1)))
        return float(np.linalg.norm(E - C2))
    d = q4 - g['q4_ref']
    return L(d), (L(d + e) - L(d - e))/(2*e)


def _pin_signature(g):
    return tuple(tuple(g[k]) for k in ("B2","B3","C1","C2","C3","C4","D1","E1")) + (
        g["q3_ref"], g["q4_ref"])


def cyl_tab(j, qj, p):
    """Tabulated (length, moment arm) of the arm (j = 1) or bucket (j = 2) cylinder."""
    qq, L, a = p['pins_ab']['tab3' if j == 1 else 'tab4']
    if j not in (1, 2) or not math.isfinite(qj):
        raise ValueError("Invalid cylinder coordinate")
    if _pin_signature(p["pins_ab"]) != p["pins_ab"]["tab_signature"]:
        length, lever = (arm_cyl if j == 1 else bucket_cyl)(qj, p)
    elif not p.get("legacy_table", False) and (qj < qq[0] or qj > qq[-1] or
            (j == 2 and qj > p["pins_ab"]["q4_ref"] + math.radians(40))):
        length, lever = (arm_cyl if j == 1 else bucket_cyl)(qj, p)
    elif not p.get("legacy_table"):
        # Use one C2 length interpolant and its derivative for virtual work.
        curve = _SPLINES["tab3" if j == 1 else "tab4"]
        length, lever = float(curve(qj)), float(curve(qj, 1))
    else:
        length, lever = float(np.interp(qj, qq, L)), float(np.interp(qj, qq, a))
    if p.get("strict_geometry"):
        lo, hi = p[f"q{j+2}_lim_deg"]
        x = length - p["pins_ab"][f"L{j+2}_closed"]
        if not (lo <= math.degrees(qj) <= hi and -1e-9 <= x <= p["cyl"][j, 2]+1e-9 and lever < -1e-8):
            raise ValueError("Outside connected stroke or singular lever")
    return length, lever


def cyl_arms(q, p):
    """Moment arms [m] of the boom, arm and bucket cylinders at pose q."""
    if p.get('arm_bucket_pins'):
        return np.array([boom_cyl(q[1], p)[1], cyl_tab(1, q[2], p)[1], cyl_tab(2, q[3], p)[1]])
    return np.array([boom_cyl(q[1], p)[1], p['cyl'][1, 3], p['cyl'][2, 3]])


def kvec(q, p):
    if not np.isfinite(p["beta"]) or p["beta"] <= 0:
        raise ValueError("Invalid bulk modulus")
    vh_s = p.get("Vh_swing", 0.002)
    vh_b = p["Vh_boom"] if p.get("Vh_boom") is not None else p["Vh"]
    if not np.isfinite([vh_s, vh_b, p["Dm"], p["ig"]]).all() or min(vh_s, vh_b, p["Dm"]) <= 0 or p["ig"] == 0:
        raise ValueError("Invalid swing/boom compliance or drivetrain parameters")
    k = p['k'].copy(); b, r, s, _ = p['cyl'][0]; AA = math.pi/4*b**2; AB = AA - math.pi/4*r**2
    k[0] = 2*p['beta']*p['Dm']**2/vh_s*p['ig']**2
    L, arm = boom_cyl(q[1], p)
    if p.get("strict_geometry") and not (-1e-9 <= L-p["Lclosed"] <= s+1e-9 and arm > 1e-8):
        raise ValueError("Boom outside connected stroke or singular")
    x = min(max(L - p['Lclosed'], 0.0), s)
    k[1] = p['beta']*(AA**2/(AA*x + vh_b) + AB**2/(AB*(s - x) + vh_b))*arm**2
    if p.get('arm_bucket_pins'):
        for j, key in ((1, 'L3_closed'), (2, 'L4_closed')):
            b2, r2, s2, _ = p['cyl'][j]; A2 = math.pi/4*b2**2; B2 = A2 - math.pi/4*r2**2
            Lj, aj = cyl_tab(j, q[j + 1], p)
            xj = min(max(Lj - p['pins_ab'][key], 0.0), s2)
            k[j + 1] = p['beta']*(A2**2/(A2*xj + p['Vh']) + B2**2/(B2*(s2 - xj) + p['Vh']))*aj**2
    return np.diag(k)


def relief_limits(q, p):
    arms = cyl_arms(q, p)          # signed: < 0 when extending the cylinder lowers the joint angle
    tmax = np.empty(4); tmin = np.empty(4)
    tmax[0] = p['relief_swing']*p['Dm']*p['ig']; tmin[0] = -tmax[0]
    for i in range(3):
        b, r, _, _ = p['cyl'][i]; AA = math.pi/4*b**2; AB = AA - math.pi/4*r**2
        push, pull = p['relief']*AA*abs(arms[i]), p['relief']*AB*abs(arms[i])   # head / rod side at relief
        tmax[i+1], tmin[i+1] = (push, -pull) if arms[i] >= 0 else (pull, -push)
    return tmin, tmax


def actuator_torque(t, x, p):
    """Default actuator position loop (dyn_flex.m); a controller can replace it via p['tau_fn']."""
    th, thd = x[8:12], x[12:16]
    if 'tau_fn' in p:
        tau = p['tau_fn'](t, x, p)
    else:
        tau = p['tau0'] + p['Kp'] @ (p['th0'] + p['ref'](t) - th) - p['Kd'] @ thd
    if p['sat']:
        tmin, tmax = relief_limits(x[:4], p); tau = np.clip(tau, tmin, tmax)
    if "supply" in p:
        from dx300sim.j1_hydraulics import supply_state
        tau = supply_state(x[:4], thd, tau, p)["torque"]
    return tau


def boom_losses(q, thd, p):
    """Torque lost on the boom actuator: cylinder friction (Coulomb + viscous) and the pump-flow
    limit -Q/A_rod <= v <= Q/A_head on the rod speed v = r thd2, as a stiff throttle."""
    b, rr, _, _ = p['cyl'][0]; AA = math.pi/4*b**2; AB = AA - math.pi/4*rr**2
    r = abs(boom_cyl(q[1], p)[1]); v = r*thd
    if not np.isfinite(p["v_eps"]) or p["v_eps"] <= 0:
        raise ValueError("Invalid friction regularization speed")
    tf = r*(p['Fc']*math.tanh(v/p['v_eps']) + p['cv']*v)
    if r <= np.finfo(float).eps:
        raise ValueError("Boom transmission singularity")
    if "supply" in p:
        return tf  # inlet allocation replaces the stiff single-axis throttle
    w_hi, w_lo = p['Q']/AA/r, -p['Q']/AB/r
    tl = p['c_flow']*(thd - w_hi) if thd > w_hi else (p['c_flow']*(thd - w_lo) if thd < w_lo else 0.0)
    return tf + tl


def flow_limited(p):
    """True for the opt-in supply mode that limits actuator speeds to the pump flow."""
    return p.get("supply", {}).get("shortfall") == "flow_prop"


def drive_power(t, x, p):
    """Signed gross actuator power and separate boom losses [W], before B and D."""
    w = x[12:16]
    loss = np.zeros(4)
    if p.get("boom_losses"):
        loss[1] = boom_losses(x[:4], w[1], p)*w[1]
    if flow_limited(p):
        from dx300sim.j1_hydraulics import throttle_torque
        loss += throttle_torque(t, x, p)*w
    return actuator_torque(t, x, p)*w, loss


def spring_torque(q, qd, th, thd, p):
    """Torque the oil column transmits to the links, K(th - q) + D(thd - qd). With p['relief_cap'] (opt-in,
    default off) apply a static torque bound. No valve state, discharge or dissipated
    relief energy is represented. Clipping breaks the conservative spring relation."""
    s = kvec(q, p) @ (th - q) + p['D'] @ (thd - qd)
    if p.get('relief_cap') and p.get('sat'):
        tmin, tmax = relief_limits(q, p); s = np.clip(s, tmin, tmax)
    return s


def stiffness_gradient(q, th, p, step=1e-6):
    """Pose contribution to dU/dq at fixed deflection. Each Kii depends on qi only."""
    delta = np.array([0., step, step, step])
    if not np.isfinite(step) or step <= 0:
        raise ValueError("Invalid gradient step")
    if p.get("strict_geometry"):
        center = np.diag(kvec(q, p))
        try:
            dk = np.diag(kvec(q+delta, p)-kvec(q-delta, p))/(2*step)
            return 0.5*dk*(th-q)**2
        except ValueError:
            # Probe each coordinate separately and stay on its admissible side.
            pass
        dk = np.zeros(4)
        for j in range(1, 4):
            h = np.eye(4)[j]*step
            try:
                plus = kvec(q+h, p)[j,j]
            except ValueError:
                dk[j] = (center[j]-kvec(q-h, p)[j,j])/step
                continue
            try:
                dk[j] = (plus-kvec(q-h, p)[j,j])/(2*step)
            except ValueError:
                dk[j] = (plus-center[j])/step
    else:
        dk = np.diag(kvec(q+delta, p)-kvec(q-delta, p))/(2*step)
    return 0.5*dk*(th-q)**2


def dyn(t, x, p):
    q, qd, th, thd = x[:4], x[4:8], x[8:12], x[12:16]
    s = spring_torque(q, qd, th, thd, p)
    tau = actuator_torque(t, x, p)
    if p.get('boom_losses'):
        tau = tau.copy(); tau[1] -= boom_losses(q, thd[1], p)
    if flow_limited(p):
        from dx300sim.j1_hydraulics import throttle_torque
        tau = tau - throttle_torque(t, x, p)
    rhs = s - fd.h(q, qd, p['P']) - fd.G(q, p['P'])
    if p.get("elastic_gradient"):
        if p.get("relief_cap") and p.get("sat"):
            raise ValueError("Conservative stiffness requires unclipped elastic torque")
        rhs -= stiffness_gradient(q, th, p)
    if p.get("cartesian_tip_force") and p.get("F_tip_ext") is not None:
        from dx300sim.flex8dof_pins import tip_jacobian
        rhs = rhs.copy()
        rhs[1:] = rhs[1:] + tip_jacobian(q, p).T @ np.asarray(p["F_tip_ext"], float)
    elif 'tau_ext' in p:                     # external link torques, e.g. soil on the bucket (Lab 25)
        rhs = rhs + p['tau_ext']
    qdd = np.linalg.solve(fd.M(q, p['P']), rhs)
    thdd = (tau - p['B'] @ thd - s)/np.diag(p['J'])
    return np.concatenate([qd, qdd, thd, thdd])


def trapref(t, t0, ang, vmax, amax):
    d = abs(ang); tau = t - t0; ta = vmax/amax
    if d < vmax*ta:
        ta = math.sqrt(d/amax); vmax = amax*ta; tc = 0.0
    else:
        tc = (d - vmax*ta)/vmax
    if tau <= 0: r = 0.0
    elif tau < ta: r = 0.5*amax*tau**2
    elif tau < ta + tc: r = 0.5*amax*ta**2 + vmax*(tau - ta)
    elif tau < 2*ta + tc: u = 2*ta + tc - tau; r = d - 0.5*amax*u**2
    else: r = d
    return math.copysign(r, ang)


def tip(q, p):
    """Bucket tip (radius, height) for link angles q."""
    ph = np.cumsum(q[1:4])
    return p['r0'] + float(np.sum(p['L']*np.cos(ph))), p['z0'] + float(np.sum(p['L']*np.sin(ph)))


def forces(t, x, p):
    """Port of forces.m: spring torques s, cylinder forces F, pressures pr (+ head / - rod),
    swing motor pressure dps, joint resultant forces R (rows boom foot, boom-arm, arm-bucket;
    columns radial, tangential, vertical)."""
    q, qd, th, thd = x[:4], x[4:8], x[8:12], x[12:16]
    qdd = dyn(t, x, p)[4:8]
    s = spring_torque(q, qd, th, thd, p)
    arms = cyl_arms(q, p)
    if np.any(np.abs(arms) <= 1e-8):
        raise ValueError("Cylinder force undefined at zero leverage")
    F = s[1:]/arms
    pr = np.empty(3)
    for i in range(3):
        b, r, _, _ = p['cyl'][i]; AA = math.pi/4*b**2; AB = AA - math.pi/4*r**2
        pr[i] = F[i]/AA if F[i] >= 0 else F[i]/AB
    dps = s[0]/p['ig']/p['Dm']
    w1, a1 = qd[0], qdd[0]; ph = np.cumsum(q[1:4]); phd = np.cumsum(qd[1:4]); phdd = np.cumsum(qdd[1:4])
    acc = []
    for i in range(3):            # COM acceleration of link i: sum over links j <= i of l_j terms
        r = p['r0']; rd = rdd = zdd = 0.0
        for j in range(i + 1):
            l = p['lc'][j] if j == i else p['L'][j]
            c, sn = math.cos(ph[j]), math.sin(ph[j])
            r += l*c; rd += -l*sn*phd[j]
            rdd += -l*(c*phd[j]**2 + sn*phdd[j]); zdd += l*(-sn*phd[j]**2 + c*phdd[j])
        acc.append(np.array([rdd - r*w1**2, r*a1 + 2*rd*w1, zdd]))
    R = np.zeros((3, 3))
    for j in range(3):
        for i in range(j, 3):
            R[j] += p['m'][i]*(acc[i] - np.array([0, 0, -p['g']]))
    if "F_tip_ext" in p or "tau_ext" in p:
        from dx300sim.flex8dof_pins import soil_tip_force
        R[:, [0, 2]] -= soil_tip_force(x, p)
    return s, F, pr, dps, R
