"""J1 figures and table from existing j1_retime .jsonl results. Read-only: nothing is simulated.

Every data subcommand takes the jsonl directories as arguments, so it can be rerun on frozen data:

    python -m tools.j1_figures table3x3 RUN_DIR [RUN_DIR ...] [--out DIR]
    python -m tools.j1_figures flowcap RUN_DIR [...] [--factor 1.12]
    python -m tools.j1_figures veps RUN_DIR [...] [--soil gravel] [--factor 1.12]
    python -m tools.j1_figures residual RUN_DIR [...] [--factor 1.12]
    python -m tools.j1_figures actuator_share RUN_DIR [...] [--factor 1.12]

veps and residual keep one factor (default: the frozen 1.12) and state it on the figure.
residual reads the output sampling step from the file name (``..._fine0.0005.jsonl`` is 0.5 ms);
a name without it was run at the default 2.5 ms.

Default output: figures/j1_prelim/ (preliminary data: do not commit these files).
"""

import argparse
import re
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from tools.j1_energy_report import (  # noqa: E402
    FLAG_RESIDUAL,
    load_records,
    soil_from_stem,
    summarize,
)
from tools.j1_freeze_summary import row as freeze_row  # noqa: E402

COLUMN_IN = 3.5  # IEEE single-column width
CAP_LPM = 494.0  # DX300LCA pooled pump cap, 2 x 247 L/min (dx300sim/j1_hydraulics.py)
COLORS = ["#33658a", "#00876c", "#c44f00", "#743885"]
MARKERS = ["o", "s", "^", "D"]
ACTUATORS = ["boom", "arm", "bucket", "swing"]

FROZEN_FACTOR = 1.12
DEFAULT_STEP_MS = 2.5  # j1_retime output sampling step when a run sets no fine_s


def read_files(dirs):
    """Yield (path, soil, record) from every *.jsonl in the given directories (or files)."""
    for d in map(Path, dirs):
        files = sorted(d.glob("*.jsonl")) if d.is_dir() else [d]
        if not files or not all(f.exists() for f in files):
            raise SystemExit(f"no .jsonl files in {d}")
        for f in files:
            for rec in load_records(f):
                yield f, rec.get("soil") or soil_from_stem(f.stem), rec


def read_dirs(dirs):
    """Yield (soil, record) from every *.jsonl in the given directories (or files)."""
    for _, soil, rec in read_files(dirs):
        yield soil, rec


def load_cells(dirs):
    """{(soil, factor): record}. Identical duplicates merge; differing results are an error."""
    cells = {}
    for soil, rec in read_dirs(dirs):
        key = (soil, rec.get("factor"))
        old = cells.get(key)
        if old is None or "error" in old:
            cells[key] = rec
        elif "error" not in rec:
            for name in ("gross_kJ", "payload_kg", "cycle_s"):
                if abs(rec[name] - old[name]) > 1e-6 * abs(old[name]):
                    raise SystemExit(f"conflict for soil={key[0]} factor={key[1]}: {name} differs")
    if not cells:
        raise SystemExit("no records")
    return cells


def _axes_of(cells):
    return sorted({s for s, _ in cells}), sorted({f for _, f in cells})


def _num(value, digits):
    return "--" if value is None else rf"\num{{{value:.{digits}f}}}"


def table3x3(cells, path):
    soils, factors = _axes_of(cells)
    lines = [
        r"% preliminary unless built from frozen data; needs booktabs, siunitx",
        r"% dagger: payload target not reached; ddagger: |residual| > 0.1 % of gross work",
        r"\footnotesize",
        r"\setlength{\tabcolsep}{3pt}",
        r"\begin{tabular}{l r r r r r r r l l}",
        r"\toprule",
        r"Soil & Factor & $m$ [\si{\kilogram}] & $t_\text{cyc}$ [\si{\second}] & "
        r"$W$ [\si{\kilo\joule}] & $W_\text{net}$ [\si{\kilo\joule}] & "
        r"$W/m$ [\si{\kilo\joule\per\tonne}] & Over. [\si{\percent}] & Segment & Feas. \\",
        r"\midrule",
    ]
    for soil in soils:
        for factor in factors:
            rec = cells.get((soil, factor))
            values = ["--"] * 8
            if rec is not None and "error" in rec:
                values[-1] = "error"
            elif rec is not None:
                row = summarize(rec, soil=soil, source="")
                marks = r"$^{\dagger}$" if rec.get("target_reached") is False else ""
                flag = r"$^{\ddagger}$" if FLAG_RESIDUAL in row["flags"] else ""
                feasible = rec.get("feasible")
                negative = rec.get("negative_kJ")
                net = None if negative is None else row["gross_kJ"] - negative
                # A record with strict_error gets no segment from the freeze summary.
                segment = freeze_row(soil, factor, rec)["overshoot_segment"]
                values = [
                    _num(row["payload_kg"], 1) + marks,
                    _num(row["cycle_s"], 2),
                    _num(row["kJ_per_cycle"], 1) + flag,
                    _num(net, 1),
                    _num(row["kJ_per_tonne"], 1),
                    _num(row["max_overshoot_pct"], 1),
                    "--" if segment is None else segment.replace("_", r"\_"),
                    "--" if feasible is None else ("yes" if feasible else "no"),
                ]
            lines.append(" & ".join([soil, _num(factor, 2), *values]) + r" \\")
    lines += [r"\bottomrule", r"\end{tabular}", ""]
    path.write_text("\n".join(lines))


def _style():
    plt.rcParams.update(
        {
            "font.size": 8,
            "pdf.fonttype": 42,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.edgecolor": "#58626c",
        }
    )


def _grid(ax):
    ax.grid(axis="y", lw=0.45, color="#dfe4e9")
    ax.set_axisbelow(True)


def _save(fig, path):
    fig.savefig(path, metadata={"CreationDate": None})
    plt.close(fig)


def _bars(ax, groups, series):
    """Grouped bars. series: [(label, values aligned with groups, None = no bar)]."""
    width = 0.8 / len(series)
    for i, (label, values) in enumerate(series):
        pos = [g + (i - (len(series) - 1) / 2) * width for g in range(len(groups))]
        ax.bar(pos, [v or 0 for v in values], width, color=COLORS[i % len(COLORS)], label=label)
    ax.set_xticks(range(len(groups)), [g.replace("_", "\n") for g in groups])
    _grid(ax)


def flowcap(cells, path, cap=CAP_LPM):
    """One panel per soil: peak pump demand per segment, one bar per retiming factor."""
    good = {k: r for k, r in cells.items() if "error" not in r}
    if not good:
        raise SystemExit("no successful records")
    soils, factors = _axes_of(good)
    segments = list(dict.fromkeys(s for r in good.values() for s in r["segments"]))
    _style()
    fig, axs = plt.subplots(
        len(soils), 1, figsize=(COLUMN_IN, 0.4 + 1.35 * len(soils)), sharex=True, squeeze=False
    )
    for ax, soil in zip(axs.flat, soils, strict=True):
        series = []
        for factor in factors:
            segs = good.get((soil, factor), {}).get("segments", {})
            peaks = [segs.get(s, {}).get("peak_lpm") for s in segments]
            series.append((f"factor {factor:g}", peaks))
        _bars(ax, segments, series)
        ax.axhline(cap, color="#303840", ls="--", lw=0.8, label=f"cap {cap:g} L/min")
        ax.set_title(soil, loc="left", fontsize=8.5)
    handles, labels = axs.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, ncol=2, loc="upper center", frameon=False)
    fig.supylabel("Peak demand (L/min)", fontsize=8)
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.4 / fig.get_figheight()))
    _save(fig, path)


def veps_series(dirs, soil, factor=None):
    """{parts: [(v_eps, post_stop_soil_kJ)]} at the loosest rtol present (the sweep tolerance)."""
    rows = [
        r for s, r in read_dirs(dirs)
        if s == soil and "error" not in r and r.get("post_stop_veps") is not None
        and (factor is None or r.get("factor") == factor)
    ]
    if not rows:
        raise SystemExit(f"no post-stop v_eps records for soil={soil}")
    rtol = max(r.get("rtol") or 0 for r in rows)
    series = {}
    for r in rows:
        if (r.get("rtol") or 0) == rtol:
            series.setdefault(r["contact_parts"], set()).add(
                (r["post_stop_veps"], r["post_stop_soil_kJ"])
            )
    return {parts: sorted(points) for parts, points in sorted(series.items())}


def veps(series, path, title):
    _style()
    fig, ax = plt.subplots(figsize=(COLUMN_IN, 2.3))
    for (parts, points), color, marker in zip(series.items(), COLORS, MARKERS, strict=False):
        x, y = zip(*points, strict=True)
        ax.semilogx(x, y, "-", color=color, marker=marker, mfc="white", ms=4, lw=1.1,
                    label=f"parts {parts}")
    ax.set_xlabel(r"Regularisation speed $v_\epsilon$ (m/s)")
    ax.set_ylabel("Post-stop soil work (kJ)")
    ax.set_title(title, loc="left", fontsize=8.5)
    ax.ticklabel_format(axis="y", useOffset=False)
    ax.margins(y=0.2)
    low, high = ax.get_ylim()
    mid = (low + high) / 2
    half = max((high - low) / 2, 0.01 * abs(mid))  # at least +-1 % of the value
    ax.set_ylim(mid - half, mid + half)
    _grid(ax)
    ax.legend(frameon=False)
    fig.tight_layout()
    _save(fig, path)


def residual_series(dirs, factor):
    """{soil: {sampling step [ms]: residual_J}} at one factor."""
    series = {}
    for f, soil, rec in read_files(dirs):
        if "error" in rec or rec.get("factor") != factor:
            continue
        found = re.search(r"_fine([0-9.]+?)(ms)?$", f.stem)
        if found is None:
            step = DEFAULT_STEP_MS
        else:
            step = float(found[1]) * (1 if found[2] else 1000)  # bare numbers are seconds
        old = series.setdefault(soil, {}).setdefault(step, rec["residual_J"])
        if abs(old - rec["residual_J"]) > 1e-6 * abs(old):
            raise SystemExit(f"conflict for soil={soil} step={step:g} ms: residual_J differs")
    if not series:
        raise SystemExit(f"no records at factor {factor:g}")
    return {soil: dict(sorted(points.items())) for soil, points in sorted(series.items())}


def residual(series, path, title):
    _style()
    fig, ax = plt.subplots(figsize=(COLUMN_IN, 2.5))
    for (name, data), color, marker in zip(series.items(), COLORS, MARKERS, strict=False):
        ax.loglog(list(data), [abs(v) for v in data.values()], "-", color=color, marker=marker,
                  mfc="white", ms=4, lw=1.1, label=name)
    steps = sorted({step for data in series.values() for step in data})
    ax.set_xticks(steps, [f"{step:g}" for step in steps])
    ax.minorticks_off()
    ax.set_title(title, loc="left", fontsize=8.5)
    ax.set_xlabel("Output sampling step (ms)")
    ax.set_ylabel("|Energy residual| (J)")
    _grid(ax)
    ax.legend(frameon=False)
    fig.tight_layout()
    _save(fig, path)


def missing_actuator_keys(cells):
    good = [r for r in cells.values() if "error" not in r]
    return [
        f"actuator_work_kJ.{a}"
        for a in ACTUATORS
        if not good or any(a not in (r.get("actuator_work_kJ") or {}) for r in good)
    ]


def actuator_share(cells, path):
    """Stacked share of hydraulic work per actuator, one bar per soil and factor."""
    good = sorted((k, r) for k, r in cells.items() if "error" not in r)
    _style()
    fig, ax = plt.subplots(figsize=(COLUMN_IN, 2.6))
    bottom = [0.0] * len(good)
    for actuator, color in zip(ACTUATORS, COLORS, strict=True):
        share = [
            100 * r["actuator_work_kJ"][actuator] / sum(r["actuator_work_kJ"][a] for a in ACTUATORS)
            for _, r in good
        ]
        ax.bar(range(len(good)), share, bottom=bottom, color=color, label=actuator)
        bottom = [b + s for b, s in zip(bottom, share, strict=True)]
    ax.set_xticks(range(len(good)), [f"{s} {f:g}" for (s, f), _ in good], rotation=60, ha="right")
    ax.set_ylabel("Share of hydraulic work (%)")
    ax.legend(ncol=4, frameon=False, loc="lower center", bbox_to_anchor=(0.5, 1.0))
    fig.tight_layout()
    _save(fig, path)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = parser.add_subparsers(dest="cmd", required=True)
    for name in ("table3x3", "flowcap", "veps", "residual", "actuator_share"):
        p = sub.add_parser(name)
        p.add_argument("--out", type=Path, default=Path("figures/j1_prelim"))
        p.add_argument("dirs", nargs="+", type=Path, help="directories of j1_retime .jsonl")
        if name in ("veps", "residual"):
            p.add_argument("--factor", type=float, default=FROZEN_FACTOR)
        if name in ("flowcap", "actuator_share"):
            p.add_argument("--factor", type=float, help="keep only this retiming factor")
        if name == "veps":
            p.add_argument("--soil", default="gravel")
        if name == "flowcap":
            p.add_argument("--cap", type=float, default=CAP_LPM, help="pump cap, L/min")
    args = parser.parse_args(argv)
    path = args.out / (args.cmd + (".tex" if args.cmd == "table3x3" else ".pdf"))

    if args.cmd == "veps":
        series = veps_series(args.dirs, args.soil, args.factor)
    elif args.cmd == "residual":
        series = residual_series(args.dirs, args.factor)
    else:
        cells = load_cells(args.dirs)
        if getattr(args, "factor", None) is not None:
            cells = {k: r for k, r in cells.items() if k[1] == args.factor}
            if not cells:
                raise SystemExit(f"no records at factor {args.factor:g}")
    if args.cmd == "actuator_share" and (missing := missing_actuator_keys(cells)):
        print(f"skipped actuator_share, missing keys: {', '.join(missing)}", file=sys.stderr)
        return 0

    args.out.mkdir(parents=True, exist_ok=True)
    if args.cmd == "table3x3":
        table3x3(cells, path)
    elif args.cmd == "flowcap":
        flowcap(cells, path, args.cap)
    elif args.cmd == "veps":
        veps(series, path, f"{args.soil}, factor {args.factor:g}")
    elif args.cmd == "residual":
        residual(series, path, f"factor {args.factor:g}")
    else:
        actuator_share(cells, path)
    print(f"wrote {path}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
