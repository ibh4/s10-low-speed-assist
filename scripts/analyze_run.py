#!/usr/bin/env python3
# 通用 trial 分析：读取一个 run 目录下所有 raw/*，输出 summary.csv
import os, csv, math, sys, glob
import numpy as np

D = sys.argv[1]
R = f"{D}/raw"


def process(p):
    try:
        ph = {}
        for line in open(f"{p}/phases.csv").read().strip().splitlines()[1:]:
            k, v = line.split(",")
            ph[k] = float(v)
        rows = list(csv.DictReader(open(f"{p}/sim.csv")))
    except Exception:
        return None
    t0 = ph.get("cmd_on_sim")
    if t0 is None:
        return None
    start = next((i for i, r in enumerate(rows) if float(r["sim_time"]) >= t0 - 1e-6), None)
    if start is None:
        return None
    t0 = float(rows[start]["sim_time"])
    sel = []
    for r in rows[start:]:
        if float(r["sim_time"]) - t0 > 10.0 + 1e-9:
            break
        sel.append(r)
    if len(sel) < 100:
        return None
    x0, y0, yaw0 = float(sel[0]["base_x"]), float(sel[0]["base_y"]), float(sel[0]["yaw"])
    xs = np.array([float(r["base_x"]) for r in sel])
    ys = np.array([float(r["base_y"]) for r in sel])
    yaws = np.unwrap(np.array([float(r["yaw"]) for r in sel]))
    roll = np.array([abs(float(r["roll"])) for r in sel])
    pitch = np.array([abs(float(r["pitch"])) for r in sel])
    c, s = math.cos(yaw0), math.sin(yaw0)
    dxw, dyw = xs - x0, ys - y0
    dxb, dyb = c * dxw + s * dyw, -s * dxw + c * dyw
    dur = float(sel[-1]["sim_time"]) - t0
    taus = np.array([[float(r[f"tau{i}"]) for i in range(16)] for r in sel])
    tau_rms = float(np.sqrt(np.mean(taus ** 2)))
    tau_peak = float(np.max(np.abs(taus)))
    tau_ss = float(np.mean(taus ** 2))
    # 最后 4 s 平均速度（近似稳态）
    tail = [r for r in sel if float(r["sim_time"]) >= t0 + 6.0]
    if len(tail) > 50:
        x1, y1, yaw1 = float(tail[0]["base_x"]), float(tail[0]["base_y"]), float(tail[0]["yaw"])
        x2, y2, yaw2 = float(tail[-1]["base_x"]), float(tail[-1]["base_y"]), float(tail[-1]["yaw"])
        dt = float(tail[-1]["sim_time"]) - float(tail[0]["sim_time"])
        c, s = math.cos(yaw1), math.sin(yaw1)
        vx = (c * (x2 - x1) + s * (y2 - y1)) / dt
        vy = (-s * (x2 - x1) + c * (y2 - y1)) / dt
        vyaw = (yaw2 - yaw1) / dt
        if vyaw > math.pi:
            vyaw -= 2 * math.pi
        elif vyaw < -math.pi:
            vyaw += 2 * math.pi
    else:
        vx = vy = vyaw = float("nan")
    # policy command: 最后 5 条的中位数
    pc = [0.0, 0.0, 0.0]
    pboost = [float("nan")] * 6
    plog = f"{p}/policy_cmd.log"
    if os.path.exists(plog):
        lines = open(plog).read().strip().splitlines()
        vals = []
        for line in lines[-20:]:
            parts = line.split()
            if len(parts) >= 4:
                vals.append([float(x) for x in parts[1:4]])
        if vals:
            pc = list(np.median(np.array(vals), axis=0))
        if lines:
            parts = lines[-1].split()
            if len(parts) >= 10:
                pboost = [float(x) for x in parts[4:10]]
    return dict(dx=float(dxb[-1]), dy=float(dyb[-1]), dyaw=float(yaws[-1] - yaws[0]),
                vx=vx, vy=vy, vyaw=vyaw, dur=dur,
                max_roll=float(roll.max()), max_pitch=float(pitch.max()),
                tau_rms=tau_rms, tau_peak=tau_peak, tau_ss=tau_ss,
                valid=1 if roll.max() < 0.5 else 0, n=len(sel),
                pc0=pc[0], pc1=pc[1], pc2=pc[2],
                b0=pboost[0], b1=pboost[1], rms=pboost[2], wrms=pboost[3],
                g0=pboost[4], g1=pboost[5])


rows = []
for p in sorted(glob.glob(f"{R}/*")):
    name = os.path.basename(p)
    if not os.path.isdir(p):
        continue
    r = process(p)
    if r is None:
        print("SKIP", name)
        continue
    cmd = {}
    for line in open(f"{p}/cmd_applied.txt"):
        if "=" in line:
            k, v = line.strip().split("=", 1)
            cmd[k] = v
    r["name"] = name
    r["cond"] = cmd.get("condition", "?")
    r["inp"] = (cmd.get("input_scale_fwd", "0"), cmd.get("input_scale_side", "0"),
                cmd.get("input_scale_yaw", "0"))
    r["attn"] = os.environ.get("S10_ATTEN_Y", "")
    rows.append(r)

cols = ["name", "cond", "inp", "valid", "dx", "dy", "dyaw", "vx", "vy", "vyaw",
        "max_roll", "max_pitch", "tau_rms", "tau_peak", "tau_ss",
        "pc0", "pc1", "pc2", "b0", "b1", "rms", "wrms", "g0", "g1", "n"]
with open(f"{D}/summary.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(cols)
    for r in rows:
        w.writerow([r[c] if not isinstance(r[c], float) else f"{r[c]:.6f}" for c in cols])
print(open(f"{D}/summary.csv").read())
