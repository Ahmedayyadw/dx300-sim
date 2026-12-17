"""Lab L22: bucket-soil cutting force, Fundamental Earthmoving Equation (FEE, McKyes 1985).

2-D wedge model of a flat blade (the bucket's cutting edge and floor) cutting soil to depth d:
    P = (gamma*g*d^2*N_g + c*d*N_c + c_a*d*N_a + q*d*N_q) * w
with the N factors of the failure wedge (McKyes, Soil Cutting and Tillage, 1985, ch. 4):
    den = cos(alpha + delta) + sin(alpha + delta) * cot(beta + phi)
    N_g = (cot(alpha) + cot(beta)) / 2 / den
    N_c = (1 + cot(beta) * cot(beta + phi)) / den
    N_a = (1 - cot(alpha) * cot(beta + phi)) / den
    N_q = (cot(alpha) + cot(beta)) / den
alpha = rake angle of the blade from the horizontal, beta = angle of the failure plane, chosen as the
one that MINIMISES P (the soil fails along the easiest plane). P acts at delta (soil-tool friction)
from the blade normal. H and V include the additional tangential adhesion on the wetted blade.
Units: SI (m, kg/m3, Pa, N).
Sources: Reece 1964 (Proc. IMechE 179, "The fundamental equation of earth-moving mechanics");
McKyes 1985 (Soil Cutting and Tillage, Elsevier); N_c and N_a checked against Eqs. (3)-(4) of
arXiv:2506.22579, the wedge weight term 1/2 d^2 (cot alpha + cot beta) against the derivation in
arXiv:2505.19330 (Wagner 2025). Still to check against the book itself: equation numbers for the paper.
LIMIT: this is the CUTTING force of a flat blade only. A bucket also meets filling resistance, the
weight and inertia of the soil inside, side-wall friction and tooth penetration (Hemami 1994; Luengo,
Singh & Cannon, IROS 1998): those terms come in the bucket model built on top of this function.
"""
import math
from dataclasses import dataclass

import numpy as np

G = 9.81


@dataclass(frozen=True)
class Soil:
    name: str
    rho: float      # bulk density [kg/m3]
    c: float        # cohesion [Pa]
    phi_deg: float  # internal friction angle [deg]
    delta_deg: float  # soil-steel friction angle [deg]
    ca: float       # soil-steel adhesion [Pa]


# Typical textbook ranges, ESTIMATED (to be replaced by measured or cited values):
#   delta ~ 2/3 phi for steel on soil, adhesion ~ c/2 for clay.
SOILS = {
    "sand":   Soil("loose sand", 1600.0, 0.0, 32.0, 21.0, 0.0),
    "clay":   Soil("medium clay", 1800.0, 30e3, 20.0, 13.0, 15e3),
    "gravel": Soil("dense gravel", 1900.0, 0.0, 40.0, 27.0, 0.0),
}
BUCKET_WIDTH_M = 1.334   # DX300LCA 1.27 m3 backhoe bucket width, OFFICIAL (Dx300.pdf, SP002026 p.13)


def n_factors(alpha, beta, phi, delta):
    den = math.cos(alpha + delta) + math.sin(alpha + delta)/math.tan(beta + phi)
    cot_a, cot_b, cot_bp = 1/math.tan(alpha), 1/math.tan(beta), 1/math.tan(beta + phi)
    return ((cot_a + cot_b)/2/den, (1 + cot_b*cot_bp)/den, (1 - cot_a*cot_bp)/den, (cot_a + cot_b)/den)


def blade_components(P, a, de, depth, width, adhesion):
    """Drag and downward force [N]. Face length d/sin(a), tangential unit (cos(a),-sin(a))."""
    shear = adhesion * width * depth
    return P*math.sin(a + de) + shear/math.tan(a), P*math.cos(a + de) - shear


def fee_force(depth_m, alpha_deg, soil, width_m=BUCKET_WIDTH_M, surcharge_pa=0.0, n_beta=400):
    """Cutting force of the FEE. Returns dict P, H, V [N], beta_deg (critical failure angle) and the
    N factors at that angle. depth <= 0 gives zero force (bucket out of the soil)."""
    if not np.isfinite([depth_m, alpha_deg, width_m, surcharge_pa, soil.rho, soil.c,
                        soil.phi_deg, soil.delta_deg, soil.ca]).all() or not (
            0 < alpha_deg <= 90 and width_m >= 0 and soil.rho > 0 and
            min(soil.c, soil.ca, surcharge_pa) >= 0 and 0 <= soil.phi_deg < 90
            and 0 <= soil.delta_deg < 90 and isinstance(n_beta, (int,np.integer)) and n_beta>=2):
        raise ValueError("Invalid wedge inputs or beta grid")
    if depth_m <= 0.0 or width_m == 0:  # teeth-only isolation case
        return dict(P=0.0, H=0.0, V=0.0, beta_deg=float("nan"), N=(0.0, 0.0, 0.0, 0.0))
    a, ph, de = math.radians(alpha_deg), math.radians(soil.phi_deg), math.radians(soil.delta_deg)
    best = None
    for b in np.radians(np.linspace(5.0, 85.0, n_beta)):
        if b + ph >= math.pi/2 + math.radians(40):   # keep cot(beta + phi) well defined
            continue
        if math.cos(a + de) + math.sin(a + de)/math.tan(b + ph) <= 0:    # wedge cannot form
            continue
        Ng, Nc, Na, Nq = n_factors(a, b, ph, de)
        P = (soil.rho*G*depth_m**2*Ng + soil.c*depth_m*Nc + soil.ca*depth_m*Na + surcharge_pa*depth_m*Nq)*width_m
        if best is None or P < best[0]:
            best = (P, b, (Ng, Nc, Na, Nq))
    if best is None or not np.isfinite(best[0]):
        raise ValueError("No admissible nonnegative cutting force")
    P, b, N = best
    H, V = blade_components(P, a, de, depth_m, width_m, soil.ca)
    if P < 0 and H < 0:
        raise ValueError("No admissible nonnegative cutting force")
    return dict(P=P, H=H, V=V, beta_deg=math.degrees(b), N=N)
