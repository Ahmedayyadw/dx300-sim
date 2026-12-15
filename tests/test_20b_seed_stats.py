"""rl/20b_seed_stats.py: mean +- std over seeds per controller, on tiny fake csvs."""
import importlib.util
import math
import os

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_spec = importlib.util.spec_from_file_location("seed_stats", os.path.join(ROOT, "rl", "20b_seed_stats.py"))
S = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(S)


def write(path, text):
    path.write_text(text)
    return str(path)


def test_sac_seed_mean_std(tmp_path):
    csv = write(tmp_path / "sac.csv",
                "run,residual,seed,total_steps,n,err_mean_cm,err_p95_cm,miss20_pct,E_mean_kJ,E_pump_mean_kJ\n"
                "a,False,0,1,100,10.0,20,4.0,150.0,120.0\n"
                "b,False,1,1,100,12.0,22,6.0,152.0,122.0\n"
                "c,False,2,1,100,14.0,24,8.0,154.0,124.0\n"
                "d,True,0,1,100,5.0,9,1.0,140.0,110.0\n")
    out = S.stats(S.load_sac(csv))
    plain = out["sac_plain"]
    assert plain["n_seeds"] == 3
    assert math.isclose(plain["err_mean_cm_mean"], 12.0)
    assert math.isclose(plain["err_mean_cm_std"], 2.0)          # sample std of 10, 12, 14
    assert math.isclose(plain["E_pump_mean_kJ_mean"], 122.0)
    assert math.isclose(plain["E_pump_mean_kJ_std"], 2.0)
    res = out["sac_residual"]
    assert res["n_seeds"] == 1 and math.isnan(res["err_mean_cm_std"])


def test_moves_csv_aggregates_per_move(tmp_path):
    csv = write(tmp_path / "pd.csv",
                "variant,payload_kg,move,err_boomtip_cm,E_mech_kJ,E_pump_kJ\n"
                "baseline,2286.0,0,10.0,100.0,130.0\n"
                "baseline,2286.0,1,30.0,200.0,230.0\n"
                "dump,0.0,0,99.0,9.0,9.0\n")
    rows = S.load_moves(csv, controller="pd", variant="baseline")
    out = S.stats(rows)
    pd_ = out["pd"]
    assert pd_["n_seeds"] == 1
    assert math.isclose(pd_["err_mean_cm_mean"], 20.0)
    assert math.isclose(pd_["miss20_pct_mean"], 50.0)          # one of two moves above 20 cm
    assert math.isclose(pd_["E_mean_kJ_mean"], 150.0)
    assert math.isclose(pd_["E_pump_mean_kJ_mean"], 180.0)


def test_missing_pump_column_is_nan(tmp_path):
    csv = write(tmp_path / "old.csv",
                "run,residual,seed,total_steps,n,err_mean_cm,err_p95_cm,miss20_pct,E_mean_kJ\n"
                "a,True,0,1,100,5.0,9,1.0,140.0\n")
    out = S.stats(S.load_sac(csv))
    assert math.isnan(out["sac_residual"]["E_pump_mean_kJ_mean"])


def test_duplicate_seed_rows_are_averaged(tmp_path):
    csv = write(tmp_path / "dup.csv",
                "run,residual,seed,total_steps,n,err_mean_cm,err_p95_cm,miss20_pct,E_mean_kJ,E_pump_mean_kJ\n"
                "a,True,0,1,100,4.0,9,1.0,140.0,110.0\n"
                "b,True,0,1,100,6.0,9,1.0,140.0,110.0\n")
    out = S.stats(S.load_sac(csv))
    assert out["sac_residual"]["n_seeds"] == 1
    assert math.isclose(out["sac_residual"]["err_mean_cm_mean"], 5.0)


def test_main_writes_csv(tmp_path):
    sac = write(tmp_path / "sac.csv",
                "run,residual,seed,total_steps,n,err_mean_cm,err_p95_cm,miss20_pct,E_mean_kJ,E_pump_mean_kJ\n"
                "a,False,0,1,100,10.0,20,4.0,150.0,120.0\n")
    out = str(tmp_path / "stats.csv")
    S.main(["--sac", sac, "--pd", "", "--bc", "", "--out", out])
    text = open(out).read().splitlines()
    assert text[0].startswith("controller,n_seeds,err_mean_cm_mean,err_mean_cm_std")
    assert text[1].startswith("sac_plain,1,")
