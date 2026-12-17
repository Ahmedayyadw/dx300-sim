"""Pin reaction forces of the full upper body (step 8): how the load at each joint splits between the
main pin and the cylinder pins.

Uses the full arm/bucket geometry (p['arm_bucket_pins']), the cylinder forces and the link accelerations
of dx300sim/flex8dof.forces(). In the vertical plane of the front (r forward, z up), per link
(Newton, outer to inner):
  bucket   m3 (a3 - g) = R_C4 + F_D1 + F_soil                F_D1 from the H-link (massless linkage)
  arm      m2 (a2 - g) = R_B3 - R_C4 + F_C1 + F_C2 + F_C3     arm cylinder, bucket cylinder base, rocker
  boom     m1 (a1 - g) = R_A  - R_B3 + F_B1 + F_B2            boom cylinders, arm cylinder base
The linkage node E1 (bucket cylinder rod, rocker C3-E1, link E1-D1) is in equilibrium (massless members).
Pins: Simscape model dx300_excavator, Design A (boom pins DX300, arm/bucket MathWorks defaults -> ESTIMATED).
The sideways (tangential) load from the swing is carried by the main pins A, B3, C4 (from forces()).
Checks (tests/test_flex8dof_pins.py): R_A + F_B1 = boom-foot resultant, R_B3 + F_C1 = boom-arm
resultant, R_C4 + F_D1 = arm-bucket resultant (forces()), to machine precision.
Soil (Lab 25): F_soil = external force on the bucket at the model tooth tip (r, z). Taken from p['F_tip_ext']
if given, else recovered exactly from p['tau_ext'] = [0, J^T F] (the generalised torques the dynamics use),
so the cycle history (run_cycle -> _history) includes it without changes there. Its moments are already in
the cylinder forces (spring torques of the dynamics); it adds to the main-pin forces C4 -> B3 -> A.
The support resultant excludes the external tooth load from the inertial demand.
"""
import math

import numpy as np

from dx300sim import flex8dof as F

# Design-A pins (global, design pose) and the absolute link angles in that pose
_P = dict(A1=(0.0, 0.7), A2=(0.571, 0.005), B1=(1.8461, 2.7558), B2=(1.80504051576855, 4.12687305508009),
          B3=(5.7103, 3.2293), C1=(5.66423534711258, 4.26413744604679), C2=(6.45282899816691, 3.64176675384092),
          C3=(7.23751289059799, 1.59793868517682), C4=(7.59575593435569, 0.933947442765286),
          E1=(8.02253937172816, 2.04405382045514), D1=(8.14673051743287, 1.33929256596639),
          D2=(8.35009873554896, -0.888539818092218))
_P = {k: np.array(v) for k, v in _P.items()}


def _ang(a, b):
    d = _P[b] - _P[a]; return math.atan2(d[1], d[0])


REF = dict(boom=_ang('A1', 'B3'), arm=_ang('B3', 'C4'), bucket=_ang('C4', 'D2'))


def _rot(a, v):
    c, s = math.cos(a), math.sin(a); return np.array([c*v[0] - s*v[1], s*v[0] + c*v[1]])


def _local(name, origin, link):
    return _rot(-REF[link], _P[name] - _P[origin])


LOC = dict(A2=_P['A2'] - _P['A1'],                                    # on the chassis (does not rotate)
           B1=_local('B1', 'A1', 'boom'), B2=_local('B2', 'A1', 'boom'), B3=_local('B3', 'A1', 'boom'),
           C1=_local('C1', 'B3', 'arm'), C2=_local('C2', 'B3', 'arm'), C3=_local('C3', 'B3', 'arm'),
           C4=_local('C4', 'B3', 'arm'), D1=_local('D1', 'C4', 'bucket'))
L_ROCKER = float(np.linalg.norm(_P['E1'] - _P['C3'])); L_LINK = float(np.linalg.norm(_P['E1'] - _P['D1']))


def pin_positions(q):
    """Pin positions in the vertical plane, boom foot A at the origin, for link angles q."""
    ph1 = q[1]; ph2 = ph1 + q[2]; ph3 = ph2 + q[3]
    pos = dict(A=np.zeros(2), A2=LOC['A2'])
    for k in ('B1', 'B2', 'B3'):
        pos[k] = _rot(ph1, LOC[k])
    for k in ('C1', 'C2', 'C3', 'C4'):
        pos[k] = pos['B3'] + _rot(ph2, LOC[k])
    pos['D1'] = pos['C4'] + _rot(ph3, LOC['D1'])
    v = pos['D1'] - pos['C3']; dd = float(np.linalg.norm(v))         # node E1: rocker / link circles
    a = (L_ROCKER**2 - L_LINK**2 + dd**2)/(2*dd); h = math.sqrt(max(L_ROCKER**2 - a**2, 0.0))
    m = pos['C3'] + a*v/dd; n = np.array([-v[1], v[0]])/dd
    e_ref = pos['B3'] + _rot(ph2, _local('E1', 'B3', 'arm'))          # pick the branch of the design pose
    pos['E1'] = min((m + h*n, m - h*n), key=lambda c: float(np.linalg.norm(c - e_ref)))
    return pos


def _u(a, b):
    d = b - a
    length = np.linalg.norm(d)
    if not np.isfinite(length) or length <= 1e-10:
        raise ValueError("Degenerate pin vector")
    return d/length


def tip_jacobian(q, p):
    """Planar Jacobian d(tip r, z)/d(q2, q3, q4) of the model tooth tip (bucket link length L[2])."""
    ph = np.cumsum(q[1:4]); L = p['L']
    J = np.zeros((2, 3))
    for k in range(3):
        J[:, k] = [-np.sum(L[k:]*np.sin(ph[k:])), np.sum(L[k:]*np.cos(ph[k:]))]
    return J


def soil_tip_force(x, p):
    """External (soil) force on the bucket at the tooth tip, (r, z) [N]; zero without soil."""
    if p.get('F_tip_ext') is not None:
        return np.asarray(p['F_tip_ext'], float)
    te = p.get('tau_ext')
    if te is None or not np.any(te[1:4]):
        return np.zeros(2)
    return np.linalg.lstsq(tip_jacobian(x[:4], p).T, np.asarray(te[1:4], float), rcond=None)[0]


def aligned_pins(q, p):
    """J1 plant-consistent linkage in the boom-foot frame."""
    b, a, k = np.cumsum(q[1:])
    B, A, _ = p["L"]
    g = p["pins_ab"]
    ref = REF["boom"]
    arm = ref + g["q3_ref"]
    r = _rot
    c = dict(A=np.zeros(2), A2=p["Bpin"], B1=r(b - p["thref"], p["Cref"]), B3=r(b, [B, 0]))
    c["C4"] = c["B3"] + r(a, [A, 0])
    c["B2"] = c["B3"] + r(b - ref, np.subtract(g["B2"], g["B3"]))
    c["C1"] = c["B3"] + r(a - arm, np.subtract(g["C1"], g["B3"]))
    for key in ("C2", "C3", "E1"):
        c[key] = c["C4"] + r(a - arm, np.subtract(g[key], g["C4"]))
    c["D1"] = c["C4"] + r(k - arm - g["q4_ref"], np.subtract(g["D1"], g["C4"]))
    v = c["D1"] - c["C3"]
    d = np.linalg.norm(v)
    rocker = np.linalg.norm(np.subtract(g["E1"],g["C3"]))
    link = np.linalg.norm(np.subtract(g["E1"],g["D1"]))
    if not abs(rocker-link) < d < rocker+link:
        raise ValueError("Four-bar closure lost")
    cosine = (rocker**2 + d*d - link**2)/(2*d*rocker)
    angle = np.arccos(np.clip(cosine,-1,1))
    candidates = [c["C3"] + rocker*r(s*angle,v/d) for s in (-1,1)]
    c["E1"] = min(candidates, key=lambda point: np.linalg.norm(point - c["E1"]))
    c["D2"] = c["C4"] + r(k, [p["L"][2], 0])
    return c


def pin_forces(t, x, p):
    """In-plane (r, z) force vectors [N] at every pin, ON the part named first:
    'A' chassis->boom, 'B3' boom->arm, 'C4' arm->bucket (main pins); 'boom_cyl', 'arm_cyl', 'bkt_cyl'
    (+ = pushing; vector = force of the cylinder on its rod-end part); 'rocker_C3', 'link_D1' (linkage
    on arm / bucket). Use pitch_couples(x, p) for separate gradient and external moments."""
    q = x[:4]
    s, Fc, pr, dps, R = F.forces(t, x, p)
    _, _, _, _, acc = _accels(t, x, p)
    pos = aligned_pins(q, p) if p.get("aligned_pins", True) else pin_positions(q)
    g = np.array([0.0, -p['g']])
    ma = [p['m'][i]*(acc[i][[0, 2]] - g) for i in range(3)]          # m (a - g) in (r, z)
    u_b = _u(pos['A2'], pos['B1']); F_B1 = Fc[0]*u_b                  # boom cylinders on the boom
    u_a = _u(pos['B2'], pos['C1']); F_C1 = Fc[1]*u_a; F_B2 = -F_C1     # arm cylinder on arm / on boom
    u_k = _u(pos['C2'], pos['E1'])                                      # bucket cylinder, rod at E1
    u_r = _u(pos['C3'], pos['E1']); u_l = _u(pos['D1'], pos['E1'])
    matrix = np.column_stack([u_r, u_l])
    if np.linalg.cond(matrix) >= 1e8:
        raise ValueError("Singular bucket force transmission")
    f = np.linalg.solve(matrix, -Fc[2]*u_k)        # node E1: f_r u_r + f_l u_l + F u_k = 0
    F_D1 = -f[1]*u_l; F_C3 = -f[0]*u_r; F_C2 = -Fc[2]*u_k
    F_s = soil_tip_force(x, p)
    R_C4 = ma[2] - F_D1 - F_s
    R_B3 = ma[1] + R_C4 - F_C1 - F_C2 - F_C3
    R_A = ma[0] + R_B3 - F_B1 - F_B2
    return dict(A=R_A, B3=R_B3, C4=R_C4, boom_cyl=F_B1, arm_cyl=F_C1, bkt_cyl=Fc[2]*u_k, soil_tip=F_s,
                rocker_C3=F_C3, link_D1=F_D1, tangential=R[:, 1].copy(), resultant=R[:, [0, 2]].copy(),
                cyl_force=Fc.copy(), pressure=pr.copy())


def _accels(t, x, p):
    """COM accelerations of the three links as in forces() (radial, tangential, vertical)."""
    q, qd = x[:4], x[4:8]
    qdd = F.dyn(t, x, p)[4:8]
    w1, a1 = qd[0], qdd[0]; ph = np.cumsum(q[1:4]); phd = np.cumsum(qd[1:4]); phdd = np.cumsum(qdd[1:4])
    acc = []
    for i in range(3):
        r = p['r0']; rd = rdd = zdd = 0.0
        for j in range(i + 1):
            l = p['lc'][j] if j == i else p['L'][j]
            c, sn = math.cos(ph[j]), math.sin(ph[j])
            r += l*c; rd += -l*sn*phd[j]
            rdd += -l*(c*phd[j]**2 + sn*phdd[j]); zdd += l*(-sn*phd[j]**2 + c*phdd[j])
        acc.append(np.array([rdd - r*w1**2, r*a1 + 2*rd*w1, zdd]))
    return None, None, None, None, acc


def pitch_couples(x, p):
    """Separate link couples [N m] for pin free-body diagrams in (r,z).

    q_i = phi_i - phi_parent implies virtual work tau_i (dphi_i - dphi_parent).
    The elastic correction acts as a joint couple independently of the oil force.
    The second vector quantifies any applied generalized load left after removing
    the tip force at this pose. With frozen soil torque it is a discretization
    discrepancy. Never apply either vector again to the equations of motion.
    """
    q = x[:4]
    correction = np.zeros(3)
    if p.get("elastic_gradient"):
        correction = -F.stiffness_gradient(q, x[8:12], p)[1:]
    if p.get("cartesian_tip_force") and p.get("F_tip_ext") is not None:
        mismatch = np.zeros(3)
    else:
        other = np.asarray(p.get("tau_ext", np.zeros(4)))[1:]
        mismatch = other - tip_jacobian(q, p).T @ soil_tip_force(x, p)

    def pair(torque):
        return torque - np.r_[torque[1:], 0.0]

    return pair(correction), pair(mismatch)
