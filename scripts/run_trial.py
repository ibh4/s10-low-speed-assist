#!/usr/bin/env python3
# 单次 MuJoCo 评测：启动仿真 + 原版 rl_deploy，按 z -> c 进入 RL，
# 静止 2 s 后把输入层命令写入文件并保持 10 s 仿真时间。
import os
import sys
import time
import subprocess
import pexpect

ROOT = os.path.expanduser("~/work/deep_s10_bounty")
WT = f"{ROOT}/repos/sdk_deploy_motion_baseline"
SIM = f"{WT}/src/S10_sdk_deploy/interface/robot/simulation/mujoco_simulation_ros2.py"
BIN = f"{ROOT}/workspaces/motion_baseline/install/s10_sdk_deploy/lib/s10_sdk_deploy/rl_deploy"
FLAT = f"{WT}/src/S10_sdk_deploy/S10_description/s10_mjcf/mjcf/S10_flat_eval.xml"


def write_cmd(path, fwd, side, yaw):
    with open(path, "w") as fh:
        fh.write(f"{fwd} {side} {yaw}\n")


def last_sim_time(path):
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 8192))
            lines = f.read().decode(errors="ignore").strip().splitlines()
        if len(lines) < 2:
            return None
        return float(lines[-1].split(",")[1])
    except Exception:
        return None


def main():
    cond, trial, run_id, val = sys.argv[1], int(sys.argv[2]), sys.argv[3], float(sys.argv[4])
    outdir = f"{ROOT}/evidence/01_motion/{run_id}/raw/{cond}_t{trial}"
    os.makedirs(outdir, exist_ok=True)
    cmd_file = f"{outdir}/cmd.txt"
    sim_csv = f"{outdir}/sim.csv"
    write_cmd(cmd_file, 0, 0, 0)

    env = os.environ.copy()
    domain = {"ZERO": 60, "X": 70, "Y": 80, "YAW": 90}.get(cond, 110) + trial
    env.update({
        "ROS_DOMAIN_ID": str(domain),
        "S10_SIM_HEADLESS": "1",
        "S10_SIM_LOG": sim_csv,
        "S10_SIM_CMD_FILE": cmd_file,
        "S10_MUJOCO_XML": os.environ.get("S10_MUJOCO_XML", FLAT),
        "S10_SIM_POLICY_LOG": f"{outdir}/policy_cmd.log",
    })

    sim_out = open(f"{outdir}/sim_stdout.log", "w")
    sim = subprocess.Popen([sys.executable, SIM], env=env, cwd=WT,
                           stdout=sim_out, stderr=subprocess.STDOUT)
    phases = []
    child = None
    rl_log = None
    try:
        time.sleep(1.0)
        child = pexpect.spawn(BIN, env=env, cwd=WT, encoding="utf-8",
                              timeout=60, dimensions=(40, 160))
        rl_log = open(f"{outdir}/rl_deploy.log", "w")
        child.logfile = rl_log
        time.sleep(2.0)
        child.send("z")
        child.expect("standup_state", timeout=20)
        time.sleep(float(os.environ.get("S10_WAIT_STAND", "0.5")))
        child.send("c")
        child.expect("rl_control", timeout=30)
        phases.append(("rl_enter", time.time()))

        time.sleep(float(os.environ.get("S10_WAIT_RAMP", "3.0")))   # RL 增益斜坡 150 步 @50 Hz
        time.sleep(float(os.environ.get("S10_WAIT_SETTLE", "2.0")))  # 指令前静止

        t_on = time.time()
        t_on_sim = last_sim_time(sim_csv)
        phases.append(("cmd_on", t_on))
        if t_on_sim is not None:
            phases.append(("cmd_on_sim", t_on_sim))
        if cond == "X":
            write_cmd(cmd_file, val, 0, 0)
        elif cond == "Y":
            write_cmd(cmd_file, 0, val, 0)
        elif cond == "YAW":
            write_cmd(cmd_file, 0, 0, val)
        else:
            write_cmd(cmd_file, 0, 0, 0)
        with open(f"{outdir}/cmd_applied.txt", "w") as f:
            f.write(f"condition={cond}\ninput_scale_fwd={val if cond == 'X' else 0.0}\n")
            f.write(f"input_scale_side={val if cond == 'Y' else 0.0}\n")
            f.write(f"input_scale_yaw={val if cond == 'YAW' else 0.0}\n")
            f.write("injection_point=user_command_layer_before_policy_scaling\n")
            f.write("policy_scaling=x*1.5, y*0.5, yaw*0.6 (s10_policy_runner.hpp L207)\n")

        # 等到仿真时间满 10 s（不用墙钟代替仿真时钟）
        deadline = time.time() + 45.0
        while time.time() < deadline:
            time.sleep(0.2)
            t = last_sim_time(sim_csv)
            if t is not None and t_on_sim is not None and (t - t_on_sim) >= 10.0:
                break

        phases.append(("cmd_off", time.time()))
        write_cmd(cmd_file, 0, 0, 0)
        time.sleep(0.5)
    finally:
        if child is not None:
            try:
                child.sendcontrol("c")
            except Exception:
                pass
            try:
                child.close(force=True)
            except Exception:
                pass
        if rl_log is not None:
            rl_log.close()
        sim.terminate()
        try:
            sim.wait(timeout=5)
        except Exception:
            sim.kill()
        sim_out.close()
        with open(f"{outdir}/phases.csv", "w") as f:
            f.write("phase,wall_time\n")
            for k, v in phases:
                f.write(f"{k},{v:.6f}\n")


if __name__ == "__main__":
    main()
