#!/usr/bin/env python3
# 生成最终报告图：响应曲线、目标vs实测、时间序列、力矩、场景鲁棒性
import csv, os, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = "/root/work/deep_s10_bounty/evidence/01_motion"
OUT = f"{ROOT}/20261206_050000"
FIG = f"{OUT}/figures"
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.25,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "figure.facecolor": "white"})
C_ORIG = "#9aa5b1"
C_NEW = "#1f6fb2"
C_TGT = "#d1495b"


def read_summary(run):
    rows = list(csv.DictReader(open(f"{ROOT}/{run}/summary.csv")))
    return [r for r in rows if int(float(r["valid"])) == 1]


def axis_val(r):
    v = [float(x) for x in eval(r["inp"])]
    i = int(np.argmax(np.abs(v)))
    return ["X", "Y", "YAW"][i], v[i]


def axis_disp(r, axis):
    return {"X": float(r["dx"]), "Y": float(r["dy"]), "YAW": float(r["dyaw"])}[axis]


# ---------------- Fig 1: response curve ----------------
orig = {"X": [(0.05, 0.0302), (0.07, 0.0518), (0.1, 0.0911), (0.2, 0.2464), (0.5, 0.685)],
        "Y": [(0.05, 0.0003), (0.1, 0.0002), (0.2, 0.0001), (0.5, 0.0014),
              (0.52, 0.0101), (0.54, 0.0266), (0.56, 0.0521), (0.58, 0.0943),
              (0.6, 0.1710), (0.8, 0.4323), (1.0, 0.5036)],
        "YAW": [(0.05, -0.0029), (0.1, -0.0023), (0.2, 0.0004), (0.35, 0.0114),
                (0.4, 0.0209), (0.45, 0.0285), (0.5, 0.0346), (0.6, 0.0472)]}
new = {"X": [], "Y": [], "YAW": []}
for run in ["20261206_050000", "20261206_025500", "20261206_023500", "20261206_040000"]:
    for r in read_summary(run):
        axis, val = axis_val(r)
        if val <= 0:
            continue
        new[axis].append((val, axis_disp(r, axis) / 10.0))
# 合并重复点取均值
for k in new:
    d = {}
    for x, y in new[k]:
        d.setdefault(round(x, 3), []).append(y)
    new[k] = sorted((x, float(np.mean(v))) for x, v in d.items())

fig, axes = plt.subplots(1, 3, figsize=(11.5, 3.5))
for ax, k, unit in zip(axes, ["X", "Y", "YAW"], ["m/s", "m/s", "rad/s"]):
    ox = [p[0] for p in orig[k]]
    oy = [p[1] for p in orig[k]]
    nx = [p[0] for p in new[k]]
    ny = [p[1] for p in new[k]]
    ax.plot(ox, oy, "o-", color=C_ORIG, lw=1.6, ms=4, label="original")
    ax.plot(nx, ny, "s-", color=C_NEW, lw=1.8, ms=4, label="assisted")
    ax.axhline(0.05, color=C_TGT, ls="--", lw=1.2)
    ax.axvline(0.05, color=C_TGT, ls=":", lw=1.0, alpha=0.7)
    ax.set_xscale("log")
    ax.set_xlim(0.02, 1.1)
    if k == "X":
        ax.set_ylim(-0.02, 0.72)
    elif k == "Y":
        ax.set_ylim(-0.02, 0.55)
    else:
        ax.set_ylim(-0.02, 0.55)
    ax.set_xlabel("user command (scale)")
    ax.set_ylabel(f"measured {unit}")
    ax.set_title({"X": "linear_x", "Y": "linear_y", "YAW": "angular_yaw"}[k])
    ax.legend(fontsize=7, loc="upper left")
fig.suptitle("Low-speed command response (10 s, flat, MuJoCo)", y=1.02)
fig.tight_layout()
fig.savefig(f"{FIG}/fig1_response_curve.png", dpi=170, bbox_inches="tight")
plt.close(fig)

# ---------------- Fig 2: 0.05 target vs measured ----------------
rows = list(csv.DictReader(open(f"{OUT}/summary_by_condition.csv")))
flat = {r["axis"]: r for r in rows if r["scene"] == "flat" and abs(float(r["val"]) - 0.05) < 1e-6}
meas = {"X": abs(float(flat["X"]["dx"])) / 10.0, "Y": abs(float(flat["Y"]["dy"])) / 10.0,
        "YAW": abs(float(flat["YAW"]["dyaw"])) / 10.0}
err = {"X": float(flat["X"]["dx_std"]) / 10.0, "Y": float(flat["Y"]["dy_std"]) / 10.0,
       "YAW": float(flat["YAW"]["dyaw_std"]) / 10.0}
ns = {"X": int(flat["X"]["n"]), "Y": int(flat["Y"]["n"]), "YAW": int(flat["YAW"]["n"])}
fig, ax = plt.subplots(figsize=(5.6, 3.6))
xx = np.arange(3)
w = 0.34
ax.bar(xx - w / 2, [0.05] * 3, w, color="#c9d9e8", label="target")
ax.bar(xx + w / 2, [meas[k] for k in meas], w, yerr=[err[k] for k in meas],
       capsize=4, color=C_NEW, label="measured (mean ± std)")
for i, k in enumerate(["X", "Y", "YAW"]):
    ax.text(i + w / 2, meas[k] + 0.0025, f"{meas[k]:.3f}\nn={ns[k]}", ha="center", fontsize=8)
ax.set_xticks(xx)
ax.set_xticklabels(["linear_x [m/s]", "linear_y [m/s]", "angular_yaw [rad/s]"])
ax.set_ylabel("speed")
ax.set_ylim(0, 0.07)
ax.legend(fontsize=8)
ax.set_title("Target vs measured at command 0.05")
fig.tight_layout()
fig.savefig(f"{FIG}/fig2_target_vs_measured.png", dpi=170)
plt.close(fig)

# ---------------- Fig 3: time series ----------------
fig, axes = plt.subplots(1, 3, figsize=(11.5, 3.2))
for ax, (name, axis, lab, unit) in zip(
        axes, [("X_t0", "X", "dx", "m"), ("Y_t0", "Y", "dy", "m"), ("YAW_t0", "YAW", "dyaw", "rad")]):
    d = f"{OUT}/raw/{name}"
    ph = {}
    for line in open(f"{d}/phases.csv").read().strip().splitlines()[1:]:
        k, v = line.split(",")
        ph[k] = float(v)
    srows = list(csv.DictReader(open(f"{d}/sim.csv")))
    t0 = ph["cmd_on_sim"]
    sel = [r for r in srows if t0 <= float(r["sim_time"]) <= t0 + 10.0]
    t = np.array([float(r["sim_time"]) - t0 for r in sel])
    if axis == "X":
        y = np.array([float(r["base_x"]) for r in sel])
        y0 = y[0]
        c, s = math.cos(float(sel[0]["yaw"])), math.sin(float(sel[0]["yaw"]))
        y = c * (y - y0) + s * (np.array([float(r["base_y"]) for r in sel]) - float(sel[0]["base_y"]))
    elif axis == "Y":
        y = np.array([float(r["base_y"]) for r in sel])
        y0 = y[0]
        c, s = math.cos(float(sel[0]["yaw"])), math.sin(float(sel[0]["yaw"]))
        y = -s * (np.array([float(r["base_x"]) for r in sel]) - float(sel[0]["base_x"])) + c * (y - y0)
    else:
        y = np.unwrap(np.array([float(r["yaw"]) for r in sel]))
        y = y - y[0]
    ax.plot(t, y, color=C_NEW, lw=1.8, label="measured")
    ax.plot(t, 0.05 * t, color=C_TGT, ls="--", lw=1.1, label="0.05 target")
    ax.set_xlabel("time after command [s]")
    ax.set_ylabel(unit)
    ax.set_title({"X": "linear_x 0.05", "Y": "linear_y 0.05", "YAW": "angular_yaw 0.05"}[axis])
    ax.legend(fontsize=7)
fig.suptitle("Representative 10 s responses", y=1.02)
fig.tight_layout()
fig.savefig(f"{FIG}/fig3_time_series.png", dpi=170, bbox_inches="tight")
plt.close(fig)

# ---------------- Fig 4: torque / attitude ----------------
conds = [("ZERO", "X", 0.0), ("X 0.05", "X", 0.05), ("Y 0.05", "Y", 0.05),
         ("YAW 0.05", "YAW", 0.05), ("X 0.5", "X", 0.5)]
labels, trms, tpeak, rolls = [], [], [], []
for lab, axis, val in conds:
    r = next(x for x in rows if x["scene"] == "flat" and x["axis"] == axis and abs(float(x["val"]) - val) < 1e-6)
    labels.append(lab)
    trms.append(float(r["tau_rms"]))
    tpeak.append(float(r["tau_peak"]))
    rolls.append(float(r["max_roll"]))
fig, axes = plt.subplots(1, 2, figsize=(9.2, 3.3))
x = np.arange(len(labels))
axes[0].bar(x - 0.18, trms, 0.36, color="#4c78a8", label="rms")
axes[0].bar(x + 0.18, tpeak, 0.36, color="#f58518", label="peak")
axes[0].set_xticks(x)
axes[0].set_xticklabels(labels, rotation=15)
axes[0].set_ylabel("joint torque proxy [N·m]")
axes[0].legend(fontsize=8)
axes[0].set_title("Torque proxy (10 s window)")
axes[1].bar(x, rolls, 0.5, color="#54a24b")
axes[1].set_xticks(x)
axes[1].set_xticklabels(labels, rotation=15)
axes[1].set_ylabel("max |roll| [rad]")
axes[1].set_title("Attitude deviation")
fig.tight_layout()
fig.savefig(f"{FIG}/fig4_torque_attitude.png", dpi=170)
plt.close(fig)

# ---------------- Fig 5: scene robustness ----------------
scenes = ["flat", "track", "fric08", "fric12", "payload"]
scene_lab = {"flat": "flat", "track": "track", "fric08": "fric 0.8",
             "fric12": "fric 1.2", "payload": "payload +5 kg"}
fig, axes = plt.subplots(1, 3, figsize=(11.5, 3.2))
for ax, axis, unit, tgt in zip(axes, ["X", "Y", "YAW"], ["m", "m", "rad"], [0.5, 0.5, 0.5]):
    vals, errs = [], []
    for s in scenes:
        r = next((x for x in rows if x["scene"] == s and x["axis"] == axis
                  and abs(float(x["val"]) - 0.05) < 1e-6), None)
        if r is None:
            vals.append(0)
            errs.append(0)
        else:
            vkey = "dx" if axis == "X" else ("dy" if axis == "Y" else "dyaw")
            ekey = "dx_std" if axis == "X" else ("dy_std" if axis == "Y" else "dyaw_std")
            vals.append(abs(float(r[vkey])))
            errs.append(float(r[ekey]))
    ax.bar(range(len(scenes)), vals, yerr=errs, capsize=3, color=C_NEW)
    ax.axhline(tgt, color=C_TGT, ls="--", lw=1.1)
    ax.set_xticks(range(len(scenes)))
    ax.set_xticklabels([scene_lab[s] for s in scenes], rotation=20, fontsize=7)
    ax.set_ylabel(f"10 s change [{unit}]")
    ax.set_title({"X": "linear_x 0.05", "Y": "linear_y 0.05", "YAW": "angular_yaw 0.05"}[axis])
fig.suptitle("Robustness across scene / friction / payload (dashed = 0.05 × 10 s)", y=1.02)
fig.tight_layout()
fig.savefig(f"{FIG}/fig5_scene_robustness.png", dpi=170, bbox_inches="tight")
plt.close(fig)

print("figures written to", FIG)
for fn in sorted(os.listdir(FIG)):
    print(" ", fn)
