import pytest

from tools.soil_figure import read_grid


def test_grid_rejects_missing_and_duplicate_cells(tmp_path):
    path = tmp_path / "results.csv"
    header = "case,c_kPa,phi_deg,dt_s\n"
    rows = "grid,0,20,0.05\ngrid,10,20,0.05\ngrid,0,20,0.025\n"
    for extra in ("", "grid,0,20,0.05\n"):
        path.write_text(header + rows + extra)
        with pytest.raises(ValueError):
            read_grid(path)
