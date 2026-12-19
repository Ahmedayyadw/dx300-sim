import numpy as np
import pandas as pd


def test_plot_ground_chain_ends_at_saved_reach(monkeypatch, tmp_path):
    # Regression: the plot once read positional columns 4:7 (LCA_m, boom, arm) and took
    # the wrong row, so chains ended at the wrong reach. Each drawn chain must end at the
    # saved ground reach of its case.
    import matplotlib.pyplot as plt

    import tools.j1_calibrate as jc

    figs = []
    monkeypatch.setattr(plt, "close", lambda fig: figs.append(fig))
    rows = pd.read_csv("rl/j1_inverse.csv")
    cases = jc.saved_cases()
    jc.plot_cases(rows, cases, tmp_path / "j1_inverse.pdf")
    lines = figs[0].axes[1].lines
    expected = {
        "Stroke screen": "J1",
        "Sheet + old mounts": "sheet screen",
        "Rejected fit": "fit",
    }
    drawn = {ln.get_label(): ln for ln in lines if ln.get_label() in expected}
    assert set(drawn) == set(expected)
    for label, case in expected.items():
        x, y = drawn[label].get_xdata(), drawn[label].get_ydata()
        reach = rows[(rows.case == case) & (rows.dimension == "L")].model_m.item()
        np.testing.assert_allclose([x[-1], y[-1]], [reach, 0.0], atol=1e-8)
