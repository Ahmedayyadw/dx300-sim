"""CHK-1. Independent two-component static wedge equilibrium."""

import numpy as np
from scipy.optimize import minimize_scalar

from dx300sim import soil as S
from dx300sim.bucket_soil import SoilContact
from tools.j1_checks import CFG, start, write


def wedge(soil, d, rake, beta, q=0):
    a, b, delta, phi = np.radians([rake, beta, soil.delta_deg, soil.phi_deg])
    w = S.BUCKET_WIDTH_M
    length = d * (1 / np.tan(a) + 1 / np.tan(b))
    vertical = (soil.rho * S.G * d / 2 + q) * w * length
    cohesion = soil.c * w * d / np.sin(b)
    adhesion = soil.ca * w * d / np.sin(a)
    rhs = [
        cohesion * np.cos(b) - adhesion * np.cos(a),
        vertical + cohesion * np.sin(b) + adhesion * np.sin(a),
    ]
    return np.linalg.solve(
        [[np.sin(a + delta), -np.sin(b + phi)], [np.cos(a + delta), np.cos(b + phi)]], rhs
    )


def check(key, d, a, contact):
    soil = S.SOILS[key]
    result = S.fee_force(d, a, soil)
    b = result["beta_deg"]
    force, reaction = wedge(soil, d, a, b)
    upper = min(85, 180 - a - soil.delta_deg - soil.phi_deg - 1e-7, 130 - soil.phi_deg - 1e-7)

    def minimize(fn):
        optimum = minimize_scalar(fn, bounds=(5, upper), method="bounded")
        assert optimum.success
        return min([5, optimum.x, upper], key=fn)

    def total(angle):
        return wedge(soil, d, a, angle)[0]

    bp = minimize(total)
    bg = minimize(
        lambda angle: S.n_factors(*np.radians([a, angle, soil.phi_deg, soil.delta_deg]))[0]
    )
    return dict(
        soil=key,
        depth_m=d,
        rake_deg=a,
        grid_beta_deg=b,
        continuous_beta_deg=bp,
        gamma_beta_deg=bg,
        grid_N=result["P"],
        lookup_N=contact.fee(d, a),
        reaction_N=reaction,
        balance_error_N=force - result["P"],
        minimum_N=total(bp),
        gamma_choice_N=total(bg),
        delta_N=total(bg) - total(bp),
        grid_error_N=force - total(bp),
        Na=result["N"][2],
    )


if __name__ == "__main__":
    run = start("chk1")
    rows = []
    for key in CFG.soils:
        contact = SoilContact(key)
        rows.extend(check(key, d, a, contact) for d in CFG.depth_m for a in CFG.rake_deg)
    write("chk1", rows)
    run.finish({"cases": len(rows), "max_delta_N": float(max(r["delta_N"] for r in rows))})
