"""Run Lab 16 SAC on Google Colab in resumable parts (same as the 5-part chain used for plain SAC seed 2).

Paste this whole file into ONE Colab cell and run it. Everything is kept in Google Drive
(MyDrive/dx300-sim), so if Colab disconnects, run the cell again: it continues from the last
finished part (the part that was running when it disconnected is lost, at most ~40 min).

Private repo: add a Colab secret (key icon, left bar) named GITHUB_TOKEN with a GitHub token that can
read the repo, and switch on "Notebook access". Public repo: no secret needed.

At the end it prints the new runs/runs.csv rows: send them to Claude, who adds them to the repo.
"""
import glob
import json
import os
import subprocess
import sys
import time

# ---- settings -------------------------------------------------------------------------------
SEED = 0
RESIDUAL = True            # residual SAC on the balanced PD (False = plain SAC)
TOTAL_STEPS = 100_000
PART_STEPS = 20_000
BRANCH = "feat/flex8dof-official-params"
REPO = "github.com/Ahmedayyadw/dx300-sim.git"
DRIVE_DIR = "/content/drive/MyDrive/dx300-sim"
# ----------------------------------------------------------------------------------------------


def sh(cmd, cwd=None):
    print("$", cmd.replace(os.environ.get("GH_TOKEN", "@@none@@"), "***"))
    subprocess.run(cmd, shell=True, check=True, cwd=cwd)


def setup():
    from google.colab import drive  # noqa: available on Colab only
    drive.mount("/content/drive")
    token = ""
    try:
        from google.colab import userdata
        token = userdata.get("GITHUB_TOKEN") or ""
    except Exception:
        pass
    os.environ["GH_TOKEN"] = token or "@@none@@"
    url = f"https://{token}@{REPO}" if token else f"https://{REPO}"
    if not os.path.isdir(os.path.join(DRIVE_DIR, ".git")):
        sh(f"git clone -b {BRANCH} {url} {DRIVE_DIR}")
    else:
        sh(f"git pull --rebase --autostash {url} {BRANCH}", cwd=DRIVE_DIR)
    # Colab already has torch; the other packages are installed unpinned (repo pins are for Python 3.13)
    sh(f"{sys.executable} -m pip install -q stable_baselines3 gymnasium hydra-core omegaconf scipy matplotlib")


def finished_parts():
    """Run dirs of this seed/mode that finished (have model.zip and metrics.json), oldest first."""
    out = []
    for d in sorted(glob.glob(os.path.join(DRIVE_DIR, "runs", f"*_16_flex8dof_sac_s{SEED}"))):
        try:
            cfg = json.load(open(os.path.join(d, "config.json")))
            met = json.load(open(os.path.join(d, "metrics.json")))
        except (OSError, ValueError):
            continue
        if cfg["env"]["residual"] == RESIDUAL and cfg["env"]["arm_bucket_pins"] \
                and os.path.isfile(os.path.join(d, "model.zip")):
            out.append((d, int(met.get("total_steps", PART_STEPS)), met))
    return out


def main():
    setup()
    rows_before = sum(1 for _ in open(os.path.join(DRIVE_DIR, "runs", "runs.csv")))
    while True:
        parts = finished_parts()
        done = max((s for _, s, _ in parts), default=0)
        for d, s, m in parts:
            print(f"  {os.path.basename(d)}: {s} steps, miss {m['miss20_pct']:.0f} %, "
                  f"err {m['err_mean_cm']:.2f} cm, E {m['E_mean_kJ']:.1f} kJ")
        if done >= TOTAL_STEPS:
            break
        cmd = (f"{sys.executable} -u rl/16_flex8dof_sac.py seed={SEED} train.steps={PART_STEPS} "
               f"env.residual={str(RESIDUAL).lower()}")
        if done:
            last = [d for d, s, _ in parts if s == done][-1]
            cmd += f" train.resume={os.path.relpath(last, DRIVE_DIR)}/model.zip"
        log = f"/content/part_{done + PART_STEPS}.log"
        print(f"\n== part {done // PART_STEPS + 1}: steps {done} -> {done + PART_STEPS}  (log {log})")
        t0 = time.time()
        with open(log, "w") as fh:
            p = subprocess.Popen(cmd, shell=True, cwd=DRIVE_DIR, stdout=fh, stderr=subprocess.STDOUT)
            while p.poll() is None:          # short progress line every 5 min (keeps the output small)
                time.sleep(300)
                steps = [l for l in open(log) if "total_timesteps" in l]
                print(f"   {(time.time() - t0) / 60:5.1f} min  {steps[-1].strip() if steps else ''}")
        if p.returncode != 0:
            print(open(log).read()[-3000:])
            raise SystemExit(f"part failed (exit {p.returncode}); see {log}")
    rows = open(os.path.join(DRIVE_DIR, "runs", "runs.csv")).read().splitlines()
    print(f"\nALL DONE ({TOTAL_STEPS} steps). New runs.csv rows, send these to Claude:\n")
    print("\n".join(rows[rows_before:]) or "(none new in this session; see the run dirs above)")


main()
