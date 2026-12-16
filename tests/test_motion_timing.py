import numpy as np
import pytest

from tools.motion_timing import filter_response, timing_metrics


def test_filter_has_unit_dc_gain_and_known_step():
    t = np.arange(101) / 100
    np.testing.assert_allclose(filter_response(t, np.full_like(t, 3), 0.05), 3, atol=1e-12)
    # Unit ramp through two equal first-order filters, starting in equilibrium.
    tau = 0.05
    expected = t - 2 * tau + (t + 2 * tau) * np.exp(-t / tau)
    np.testing.assert_allclose(filter_response(t, t, tau), expected, atol=1e-10)


def test_unshifted_residual_never_removed():
    t = np.arange(101) / 100
    f = np.sin(4 * t)
    x = 100 * t
    y = filter_response(t, x, 0.05)
    metrics = timing_metrics(t, x, y, f, f, 0.05)
    assert metrics["travel_rmse_mm"] > 8
    assert metrics["filter_residual_mm"] < 1e-8
    assert not metrics["passed"]
    assert metrics["py_positive_kJ"] == pytest.approx(
        np.maximum(0, (f[1:] + f[:-1]) / 2).sum() / 1000
    )


def test_declared_hold_preserves_entire_window_and_exposes_off_grid_peaks():
    from tools.motion_timing import evaluate

    t = np.arange(101) / 100
    py = {"t": t}
    ss = {"t": np.arange(401) / 200, "boom_roll": [-28.89]}
    for axis, key in zip(("boom", "arm", "bucket"), ("boom", "stick", "bucket")):
        py[key + "_ext_mm"] = 1000 * t
        py["py_p_" + axis + "_bar"] = t
        ss[key + "_ext_m"] = ss["t"] - 1
        ss[key + "_F_N"] = 1000 * ss["t"]
        ss[key + "_F_N"][201] = -9000
    arm = list(evaluate("hold", py, ss))[1]
    assert arm["n"] == 101
    assert arm["travel_rmse_mm"] < 1e-10
    assert arm["ss_native_abs_peak_kN"] == 9
    assert arm["ss_grid_abs_peak_kN"] == 2
    with pytest.raises(ValueError, match="Incomplete"):
        list(evaluate("hold", py, dict(ss, t=ss["t"][:-1])))
    with pytest.raises(ValueError, match="assembly"):
        list(evaluate("hold", py, dict(ss, boom_roll=[-168])))
    with pytest.raises(ValueError, match="Non-finite"):
        list(
            evaluate(
                "hold",
                py,
                dict(ss, stick_F_N=np.where(ss["stick_F_N"] == -9000, np.nan, ss["stick_F_N"])),
            )
        )


def test_integrated_error_accounts_for_short_off_grid_pulse():
    from tools.motion_timing import integrated_error_pct

    # Unit triangular pulse of width 0.1 on a constant unit reference over 1 s.
    t = np.array([0.0, 0.25, 1.0])
    logged = np.array([-1, 0, 0.2, 0.25, 0.3, 1, 2])
    signal = np.array([90, 1, 1, 2, 1, 1, 90])
    assert integrated_error_pct(t, np.ones_like(t), logged, signal) == pytest.approx(
        100 * np.sqrt(0.1 / 3)
    )


def test_phase_diagnostic_resamples_both_signals_at_identical_times():
    from tools.motion_timing import phase_errors

    t = np.array([1, 1.01, 1.02])
    native = np.array([1, 1.005, 1.01, 1.015, 1.02])
    phases, errors = phase_errors(t, t, native, native)
    np.testing.assert_allclose(phases, np.arange(10), atol=1e-12)
    np.testing.assert_allclose(errors, 0, atol=1e-12)
    _, errors = phase_errors(t, np.ones(3), native, [1, 2, 1, 2, 1])
    np.testing.assert_allclose(errors[[0, 5]], [0, 100], atol=1e-10)


def test_sampling_figure_shows_peaks_on_every_axis(monkeypatch):
    from matplotlib.figure import Figure

    from tools.motion_timing import phase_plot

    limits = []
    monkeypatch.setattr(
        Figure, "savefig", lambda fig, *a, **kw: limits.append(fig.axes[0].get_ylim())
    )
    phase_plot(
        [
            dict(run="refined", axis=axis, phase_ms=0, force_nrmse_pct=value)
            for axis, value in zip(("boom", "arm", "bucket"), (3, 6, 5))
        ]
    )
    assert limits[0][1] > 6
