#!/usr/bin/env python3
# 汇总最终场景矩阵：flat / track / fric08 / fric12 / payload
import csv, os, glob
import numpy as np

ROOT = "/root/work/deep_s10_bounty/evidence/01_motion"
RUNS = [
    ("flat", "20261206_050000"),
    ("track", "20261206_030500"),
    ("fric08", "20261206_033500"),
    ("fric12", "20261206_034000"),
    ("payload", "20261206_034500"),
    ("payload", "20261206_035500"),
]
rows = []
for scene, run in RUNS:
    p = f"{ROOT}/{run}/summary.csv"
    if not os.path.exists(p):
        print("MISSING", p)
        continue
    for r in csv.DictReader(open(p)):
        if int(float(r["valid"])) != 1:
            continue
        inp = eval(r["inp"])
        vals = [float(x) for x in inp]
        axis = ["X", "Y", "YAW"][int(np.argmax(np.abs(vals)))]
        val = vals[["X", "Y", "YAW"].index(axis)]
        r["scene"] = scene
        r["axis"] = axis
        r["val"] = val
        r["run"] = run
        rows.append(r)

cols = ["scene", "axis", "val", "n", "dx", "dy", "dyaw", "vx", "vy", "vyaw",
        "max_roll", "max_pitch", "tau_rms", "tau_peak", "tau_ss", "run"]
with open(f"{ROOT}/20261206_050000/all_trials.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
    w.writeheader()
    for r in rows:
        w.writerow({c: (f"{float(r[c]):.6f}" if c in ("dx", "dy", "dyaw", "vx", "vy", "vyaw",
                    "max_roll", "max_pitch", "tau_rms", "tau_peak", "tau_ss") else r[c])
                    for c in cols})

# 按 scene/axis/val 聚合
groups = {}
for r in rows:
    key = (r["scene"], r["axis"], round(float(r["val"]), 4))
    groups.setdefault(key, []).append(r)

out = []
for (scene, axis, val), rs in sorted(groups.items()):
    def stat(k):
        a = np.array([float(x[k]) for x in rs])
        return float(a.mean()), float(a.std(ddof=0))
    vx, vx_s = stat("vx")
    vy, vy_s = stat("vy")
    vyaw, vyaw_s = stat("vyaw")
    dx, dx_s = stat("dx")
    dy, dy_s = stat("dy")
    dyaw, dyaw_s = stat("dyaw")
    tr, tr_s = stat("tau_rms")
    tp, tp_s = stat("tau_peak")
    mr, _ = stat("max_roll")
    mp, _ = stat("max_pitch")
    out.append(dict(scene=scene, axis=axis, val=val, n=len(rs),
                    vx=vx, vx_std=vx_s, vy=vy, vy_std=vy_s, vyaw=vyaw, vyaw_std=vyaw_s,
                    dx=dx, dx_std=dx_s, dy=dy, dy_std=dy_s, dyaw=dyaw, dyaw_std=dyaw_s,
                    tau_rms=tr, tau_peak=tp, max_roll=mr, max_pitch=mp,
                    runs=";".join(sorted(set(x["run"] for x in rs)))))

cols2 = ["scene", "axis", "val", "n", "vx", "vx_std", "vy", "vy_std", "vyaw", "vyaw_std",
         "dx", "dx_std", "dy", "dy_std", "dyaw", "dyaw_std",
         "tau_rms", "tau_peak", "max_roll", "max_pitch", "runs"]
with open(f"{ROOT}/20261206_050000/summary_by_condition.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=cols2, extrasaction="ignore")
    w.writeheader()
    for r in out:
        w.writerow({c: (f"{r[c]:.6f}" if isinstance(r[c], float) else r[c]) for c in cols2})

for r in out:
    print(f'{r["scene"]:8s} {r["axis"]:3s} {r["val"]:+.3f} n={r["n"]} '
          f'v=({r["vx"]:+.4f},{r["vy"]:+.4f},{r["vyaw"]:+.4f}) '
          f'd=({r["dx"]:+.3f},{r["dy"]:+.3f},{r["dyaw"]:+.3f}) '
          f'roll={r["max_roll"]:.3f} tau={r["tau_rms"]:.2f}/{r["tau_peak"]:.2f}')
