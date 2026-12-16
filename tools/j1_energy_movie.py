"""Cumulative signed mechanical channels for the L25 clay replay."""

import numpy as np
from scipy.integrate import cumulative_trapezoid


def ledger(t, power):
    if not np.all(np.diff(t) > 0) or not np.isfinite(power).all():
        raise ValueError("Invalid series")
    supply = np.maximum(power, 0).sum(axis=1)
    returned = np.maximum(-power, 0).sum(axis=1)
    return cumulative_trapezoid(
        np.column_stack((supply, returned, np.minimum(supply, returned))), t, axis=0, initial=0
    )


def frames(updated=False):
    from PIL import Image, ImageDraw

    from dx300sim import flex8dof as F
    from tools.j1_checks import setup
    from tools.j1_movie import GREY, INK, ORANGE, TEAL, aligned, font, positions, render

    p, *_ = setup("24_flex8dof_cycle_fast", 275)
    z = np.load("runs/j1_clay.npz")
    t = z["t"]
    power = np.array([F.spring_torque(*x.reshape(4, 4), p) * x[4:8] / 1000 for x in z["X"]])
    work = ledger(t, power)
    check = np.genfromtxt(
        "rl/j1_link_work.csv", delimiter=",", names=True, dtype=None, encoding="utf8"
    )[-1]
    np.testing.assert_allclose(
        work[-1], [check[k] for k in ("positive_kJ", "negative_kJ", "simultaneous_kJ")]
    )
    r = np.genfromtxt("rl/j1_virtual.csv", delimiter=",", names=True, dtype=None, encoding="utf8")[
        1::2
    ]
    indexes = np.searchsorted(t, r["t_s"] - 1e-9)
    np.testing.assert_allclose(t[indexes], r["t_s"])
    np.testing.assert_allclose(
        np.degrees(z["X"][indexes, :4]),
        np.column_stack([r[k + "_deg"] for k in ("swing", "boom", "arm", "bucket")]),
        atol=1e-8,
    )
    base = Image.new("RGB", (1180, 900), "#f5f8fa")
    draw = ImageDraw.Draw(base)
    xs = 32 + 690 * t / t[-1]
    net = power.sum(axis=1)
    scale = np.ceil(abs(net).max() / 10) * 10
    for level in [-scale, 0, scale]:
        y = 792 - level / scale * 61
        draw.line((32, y, 722, y), fill="#b9cbd4")
        draw.text((727, y - 9), f"{level:+.0f}", font=font(13, False), fill=GREY)
    draw.text((32, 693), "Signed link power   /   kW", font=font(17, True), fill=INK)
    for series, color in [(np.maximum(net, 0), TEAL), (np.minimum(net, 0), ORANGE)]:
        draw.line(list(zip(xs, 792 - 61 * series / scale)), fill=color, width=2)
    draw.line((32, 792, 722, 792), fill=GREY)
    for sec in range(0, int(t[-1]) + 1, 3):
        draw.text(
            (32 + 690 * sec / t[-1], 872), f"{sec} s", anchor="mm", font=font(14, False), fill=INK
        )
    for j, (frame, k) in enumerate(
        zip(
            render(save_preview=False, geometry=aligned if updated else positions),
            indexes,
            strict=True,
        )
    ):
        img = base.copy()
        img.paste(frame.convert("RGB"), (0, 0))
        d = ImageDraw.Draw(img)
        d.line((xs[k], 724, xs[k], 856), fill=INK, width=2)
        d.rectangle((770, 516, 1154, 602), fill="white")
        d.text((785, 522), "Positive link work", font=font(17, False), fill=INK)
        d.text((997, 522), f"{work[k,0]:.1f} kJ", font=font(18, True), fill=TEAL)
        d.text(
            (785, 570),
            "2.5 ms integration   /   travel from start",
            font=font(15, False),
            fill=GREY,
        )
        for i, (name, value, color) in enumerate(
            zip(["Positive", "Negative magnitude", "Ideal overlap"], work[k], [TEAL, ORANGE, INK])
        ):
            y = 697 + 49 * i
            d.text((790, y), name, font=font(16, False), fill=color)
            d.text((1140, y), f"{value:.1f} kJ", anchor="ra", font=font(17, True), fill=color)
            d.rectangle((790, y + 25, 1140, y + 32), fill="#d9e5ea")
            d.rectangle((790, y + 25, 790 + 350 * value / work[-1, 0], y + 32), fill=color)
        d.text(
            (790, 853), "Overlap assumes lossless immediate reuse.", font=font(15, False), fill=GREY
        )
        if j == len(indexes) // 2:
            img.save("rl/j1_aligned.png" if updated else "rl/j1_energy_frame.png")
        yield img.quantize(colors=128)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--aligned", action="store_true")
    updated = parser.parse_args().aligned
    movie = frames(updated)
    next(movie).save(
        "runs/j1_aligned.gif" if updated else "runs/j1_energy.gif",
        save_all=True,
        append_images=movie,
        duration=100,
        loop=0,
        optimize=False,
    )
