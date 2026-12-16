"""Refine the minimum ground radius at L23 grid candidates without fitting L."""

import numpy as np
from omegaconf import OmegaConf

from dx300sim import flex8dof as F
from dx300sim import runlog
from tools.j1_checks import CFG, write
from tools.j1_range import limits, minimum

if __name__ == "__main__":
    cfg = OmegaConf.load("configs/j1_range.yaml")
    cfg.bucket_m = [float(F.params()["L"][2]), CFG.bucket_m]
    runlog.set_global_seed(cfg.seed)
    run = runlog.start_run("j1_minimum", cfg, cfg.seed)
    rows = []
    for bucket in cfg.bucket_m:
        p = F.params(bucket_L=bucket)
        for closed in cfg.closed_m:
            for n in cfg.counts:
                pose, r = minimum(p, limits(p, closed), n)
                boom, arm, tip = np.degrees(pose)
                rows.append(
                    dict(
                        bucket_m=bucket,
                        closed_m=closed,
                        n=n,
                        L_m=r,
                        boom_deg=boom,
                        arm_deg=arm,
                        bucket_deg=tip,
                    )
                )
    write("minimum", rows)
    run.finish({"rows": len(rows)})
