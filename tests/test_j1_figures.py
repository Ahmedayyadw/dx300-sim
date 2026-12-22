"""Tests for tools/j1_figures.py. Tiny synthetic jsonl records, no simulation."""

import json

import pytest

from tools import j1_figures as F


def _rec(soil="clay", factor=1.0, **over):
    rec = {
        "soil": soil,
        "factor": factor,
        "mode": "dig",
        "contact_parts": 4,
        "cycle_s": 17.85,
        "payload_kg": 640.0,
        "gross_kJ": 320.0,
        "residual_J": -20.0,
        "feasible": False,
        "strict_feasible": False,
        "target_reached": True,
        "share": {"max_overshoot_pct": 40.84},
        "segments": {"dig": {"peak_lpm": 500.0}, "curl_exit": {"peak_lpm": 700.0}},
    }
    rec.update(over)
    return rec


def _dir(tmp_path, records, name="in", file="a.jsonl"):
    d = tmp_path / name
    d.mkdir(exist_ok=True)
    (d / file).write_text("".join(json.dumps(r) + "\n" for r in records))
    return d


def _is_pdf(path):
    return path.read_bytes().startswith(b"%PDF")


def test_table3x3_values_and_missing_cell(tmp_path):
    d = _dir(tmp_path, [_rec(), _rec("sand", 1.35, feasible=True, target_reached=False)])
    assert F.main(["table3x3", str(d), "--out", str(tmp_path / "out")]) == 0
    tex = (tmp_path / "out" / "table3x3.tex").read_text()
    body = [ln for ln in tex.splitlines() if ln.startswith(("clay &", "sand &"))]
    # 500 kJ/t = 320 kJ / 0.640 t
    assert len(body) == 4  # 2 soils x 2 factors, missing cells kept
    cells = body[0]
    for number in ("640.0", "17.85", "320.0", "500.0", "40.8"):
        assert rf"\num{{{number}}}" in cells
    assert "no" in cells  
    assert body[1].count("--") == 8
    assert r"$^{\dagger}$" in body[3] and "yes" in body[3]


def test_identical_duplicates_merge_but_conflicts_raise(tmp_path):
    a = _dir(tmp_path, [_rec()], "a")
    b = _dir(tmp_path, [_rec(wall_s=5.0)], "b")
    assert len(F.load_cells([a, b])) == 1
    c = _dir(tmp_path, [_rec(gross_kJ=321.0)], "c")
    with pytest.raises(SystemExit, match="conflict"):
        F.load_cells([a, c])


def test_error_row_never_replaces_a_good_row(tmp_path):
    bad = {"soil": "clay", "factor": 1.0, "error": "boom"}
    for order in ([bad, _rec()], [_rec(), bad]):
        d = _dir(tmp_path, order)
        assert F.load_cells([d])[("clay", 1.0)]["gross_kJ"] == 320.0


def test_flowcap(tmp_path):
    d = _dir(tmp_path, [_rec(), _rec("sand", 1.6)])
    assert F.main(["flowcap", str(d), "--out", str(tmp_path / "out")]) == 0
    assert _is_pdf(tmp_path / "out" / "flowcap.pdf")


def _veps(parts, veps, kj, **over):
    over = {"factor": 1.12, **over}
    return _rec("gravel", contact_parts=parts, post_stop_veps=veps, post_stop_soil_kJ=kj,
                rtol=1e-6, **over)


def test_veps_series_skip_ref_error_and_tight_rtol(tmp_path):
    recs = [_veps(1, 0.1, -21.3), _veps(1, 0.01, -21.4), _veps(4, 0.05, -21.0),
            _veps(4, 0.05, -99.0) | {"rtol": 5e-7},
            _rec("gravel"),  # ref run: no post_stop_veps
            {"soil": "gravel", "contact_parts": 1, "error": "step size"}]
    d = _dir(tmp_path, recs)
    series = F.veps_series([d], soil="gravel")
    assert series == {1: [(0.01, -21.4), (0.1, -21.3)], 4: [(0.05, -21.0)]}
    assert F.main(["veps", str(d), "--out", str(tmp_path / "out")]) == 0
    assert _is_pdf(tmp_path / "out" / "veps.pdf")


def test_veps_keeps_only_the_frozen_factor(tmp_path, monkeypatch):
    d = _dir(tmp_path, [_veps(4, 0.05, -23.6), _veps(4, 0.05, -99.0, factor=1.35),
                        _veps(4, 0.1, -23.5)])
    seen = []
    monkeypatch.setattr(F, "veps", lambda series, path, title: seen.append((series, title)))
    assert F.main(["veps", str(d), "--out", str(tmp_path / "out")]) == 0
    assert seen == [({4: [(0.05, -23.6), (0.1, -23.5)]}, "gravel, factor 1.12")]


def _residual_dirs(tmp_path):
    freeze = _dir(tmp_path, [_rec("gravel", 1.12, residual_J=-23.0)], "freeze",
                  "gravel_f1.12.jsonl")
    _dir(tmp_path, [_rec("gravel", 1.35, residual_J=-99.0)], "freeze", "gravel_f1.35.jsonl")
    fine = _dir(tmp_path, [_rec("gravel", 1.12, residual_J=-1.35)], "fine",
                "gravel_fine0.0005.jsonl")
    _dir(tmp_path, [_rec("gravel", 1.12, residual_J=-0.36)], "fine", "gravel_fine0.00025.jsonl")
    # the reproduction run at the default step is the same point as the freeze file
    _dir(tmp_path, [_rec("gravel", 1.12, residual_J=-23.0)], "fine",
         "proof_gravel_fine2.5ms.jsonl")
    return freeze, fine


def test_residual_series_reads_the_sampling_step_from_the_file_name(tmp_path):
    series = F.residual_series(_residual_dirs(tmp_path), factor=1.12)
    assert series == {"gravel": {0.25: -0.36, 0.5: -1.35, 2.5: -23.0}}


def test_residual_series_refuses_two_values_for_one_point(tmp_path):
    dirs = _residual_dirs(tmp_path)
    _dir(tmp_path, [_rec("gravel", 1.12, residual_J=-5.0)], "other", "gravel_f1.12.jsonl")
    with pytest.raises(SystemExit, match="conflict"):
        F.residual_series([*dirs, tmp_path / "other"], factor=1.12)


def test_residual_figure_states_the_factor_and_has_no_order_line(tmp_path, monkeypatch):
    labels = []
    monkeypatch.setattr(
        F, "_save",
        lambda fig, path: labels.extend(
            [fig.axes[0].get_title(loc="left"), *fig.axes[0].get_legend_handles_labels()[1]]
        ),
    )
    dirs = [str(d) for d in _residual_dirs(tmp_path)]
    assert F.main(["residual", *dirs, "--out", str(tmp_path / "out")]) == 0
    assert labels == ["factor 1.12", "gravel"]


def test_actuator_share_lists_missing_keys_and_skips(tmp_path, capsys):
    d = _dir(tmp_path, [_rec()])
    assert F.main(["actuator_share", str(d), "--out", str(tmp_path / "out")]) == 0
    err = capsys.readouterr().err
    for key in ("boom", "arm", "bucket", "swing"):
        assert f"actuator_work_kJ.{key}" in err
    assert not (tmp_path / "out" / "actuator_share.pdf").exists()


def test_actuator_share_plots_when_keys_exist(tmp_path):
    work = {"boom": 30.0, "arm": 20.0, "bucket": 10.0, "swing": 40.0}
    d = _dir(tmp_path, [_rec(actuator_work_kJ=work)])
    assert F.main(["actuator_share", str(d), "--out", str(tmp_path / "out")]) == 0
    assert _is_pdf(tmp_path / "out" / "actuator_share.pdf")


def test_table3x3_net_work_and_overshoot_segment(tmp_path):
    share = {"max_overshoot_pct": 5.0, "per_segment": {"dig": {"min_scale": 1.0},
                                                      "lift_swing": {"min_scale": 0.95}}}
    d = _dir(tmp_path, [_rec(negative_kJ=200.0, share=share)])
    assert F.main(["table3x3", str(d), "--out", str(tmp_path / "out")]) == 0
    tex = (tmp_path / "out" / "table3x3.tex").read_text()
    row = next(ln for ln in tex.splitlines() if ln.startswith("clay &"))
    assert r"\num{120.0}" in row and r"lift\_swing" in row


@pytest.mark.parametrize("cmd", ["flowcap", "actuator_share"])
def test_factor_option_keeps_only_that_factor(tmp_path, monkeypatch, cmd):
    work = {"boom": 30.0, "arm": 20.0, "bucket": 10.0, "swing": 40.0}
    d = _dir(tmp_path, [_rec(factor=f, actuator_work_kJ=work) for f in (1.0, 1.12)])
    seen = []
    monkeypatch.setattr(F, cmd, lambda cells, *a: seen.extend(cells))
    assert F.main([cmd, str(d), "--factor", "1.12", "--out", str(tmp_path / "out")]) == 0
    assert seen == [("clay", 1.12)]


def test_veps_axis_does_not_blow_up_a_tiny_spread(tmp_path, monkeypatch):
    spans = []
    monkeypatch.setattr(F, "_save", lambda fig, path: spans.append(fig.axes[0].get_ylim()))
    F.veps({4: [(0.01, -23.646), (0.1, -23.639)]}, tmp_path / "veps.pdf", "t")
    low, high = spans[0]
    assert high - low >= 0.01 * 23.6 and low < -23.646 and high > -23.639
