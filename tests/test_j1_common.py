import pandas as pd
import pytest

from tools.j1_common import compare


def test_common_schedule():
    rows = pd.concat([pd.read_csv(f"rl/j1_{s}.csv") for s in ("ct", "l26")], ignore_index=True)
    common = compare(rows)
    assert len(common) == 12
    assert common.query("controller=='pd'").delta_drive_kJ.eq(0).all()
    for bad in (rows.iloc[1:], pd.concat([rows, rows.iloc[:1]])):
        with pytest.raises(ValueError):
            compare(bad)
    for key in ["payload_kg", "setting_bar", "peak_soil_kN", "error_pct"]:
        bad = rows.copy()
        bad.loc[0, key] += 10
        with pytest.raises(ValueError):
            compare(bad)
