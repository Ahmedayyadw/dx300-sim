"""Separate displacement capacity and the ideal equal-pressure engine bound."""

import matplotlib.pyplot as plt
import numpy as np
from omegaconf import OmegaConf
from scipy.integrate import trapezoid

from tools.j1_checks import write


def power(bar, cc_rev, rpm):
    return bar * cc_rev * rpm / 600000


def envelope(bar, rpm, displacement, rated):
    if min(rpm, displacement, rated) <= 0 or np.any(bar < 0):
        raise ValueError("Use positive machine inputs and nonnegative pressure")
    cap = np.full_like(bar, rpm * displacement / 1000, dtype=float)
    return np.minimum(cap, np.divide(300 * rated, bar, out=cap.copy(), where=bar > 0))


def main():
    c = OmegaConf.load("configs/j1_pump.yaml")
    rated = c.rated_PS * 0.73549875
    test = np.array(c.test_kgf_cm2) * 0.980665
    fig, axes = plt.subplots(2, 1, figsize=(7.3, 6), layout="constrained")
    a, b = axes
    results = []
    bounds = []
    for name, color in (("displacement", "#005778"), ("rated", "#af4923")):
        x = np.genfromtxt(f"runs/j1_{name}.csv", delimiter=",", names=True)
        t = x["t_s"]
        shaft = x["shaft_kW"]
        rpm = x["left_rpm"][0]
        assert t[0] == 0 and np.all(np.diff(t) >= 0)
        if name == "rated":
            np.testing.assert_allclose(rpm, c.rated_rpm)
        predicted = np.zeros_like(t)
        outlet = np.zeros_like(t)
        for side in ("left", "right"):
            n = x[side + "_rpm"]
            np.testing.assert_allclose(n, rpm)
            d = x[side + "_cc_rev"]
            dp = x[side + "_bar"]
            flow = x[side + "_L_min"]
            predicted += power(dp, d, n)
            outlet += dp * flow / 600
        metrics = np.genfromtxt(f"rl/j1_{name}.csv", delimiter=",", names=True)
        np.testing.assert_allclose(trapezoid(shaft, t), metrics["net_kJ"])
        results.append(
            dict(
                rpm=rpm,
                peak_kW=shaft.max(),
                peak_ideal_difference_kW=max(abs(predicted - shaft)),
                shaft_kJ=trapezoid(shaft, t),
                dp_QB_kJ=trapezoid(outlet, t),
                above_reference_s=trapezoid((shaft > rated).astype(float), t),
                excess_kJ=trapezoid(np.maximum(shaft - rated, 0), t),
                shaft_peak_Nm=max(shaft) * 30000 / (np.pi * rpm),
            )
        )
        bound = envelope(test, rpm, c.maximum_cc_rev, rated)
        for bar, q in zip(test, bound):
            bounds.append(dict(rpm=rpm, bar=bar, ideal_per_pump_L_min=q))
        label = f"{rpm:.0f} rpm"
        grid = np.linspace(0, max(test), 500)
        a.plot(grid, envelope(grid, rpm, c.maximum_cc_rev, rated), color=color, label=label)
        a.scatter(test, bound, color=color, s=15)
        b.plot(t, shaft, color=color, label=label, lw=1)
    a.set(
        title="a   Ideal per-pump capacity at equal pressure",
        ylabel="Flow (L/min)",
        xlabel="Pressure rise (bar)",
    )
    b.axhline(rated, ls="--", color="#203141", label=f"Rated reference {rated:.1f} kW")
    b.set(
        title="b   Simulated shaft demand with displacement limited",
        ylabel="Two pumps (kW)",
        xlabel="Scenario time (s)",
    )
    for ax in axes:
        ax.legend(frameon=False, fontsize=8)
        ax.grid(alpha=0.2)
    fig.savefig("rl/j1_hydraulic.pdf", metadata={"CreationDate": None})
    write("hydraulic", results)
    write("ideal_envelope", bounds)


if __name__ == "__main__":
    main()
