# 山猫 S10 低速运动指令响应优化（开源悬赏 1）

在**不修改策略权重、PD 参数、控制周期和动作输出**的前提下，通过部署层一个正向低速死区补偿函数，让山猫 S10 的三个正方向 0.05 低速指令（其余两轴置零）都产生方向正确、速度接近 0.05 的实际运动。

- 上游基线：[DeepRoboticsLab/sdk_deploy](https://github.com/DeepRoboticsLab/sdk_deploy) @ [`aebe93a`](https://github.com/DeepRoboticsLab/sdk_deploy/commit/aebe93a7db39ecfec01af40ba269b8456b733d94)
- 策略：官方 `policy.onnx`，未改权重
  （SHA256 `92db62c118c4ebad3da8bfedb89691f8caae8803966b472b4ce541e1a32f2d0d`）
- 代码改动：`src/S10_sdk_deploy/run_policy/s10_policy_runner.hpp`，**1 个文件，+19 / −1**
- 补丁：[`patch/solution_low_speed_assist_v2.diff`](patch/solution_low_speed_assist_v2.diff)，已在基线 SHA 上 `git apply --check` 通过，干净 worktree 编译通过（35 s）

## 结果

平台：MuJoCo 3.17.0，WSL2 Ubuntu 22.04，ROS 2 Humble，x86 Release，指令持续 10 s。

| 指令（其余两轴置零） | 10 s 位移 / 偏航（均值 ± 标准差） | 平均速度 | 目标 | 最大 \|roll\| |
| --- | --- | --- | --- | --- |
| `linear_x 0.05` | **0.5187 ± 0.0005 m** | 0.0519 m/s | 0.05 m/s | 0.0030 rad |
| `linear_y 0.05` | **0.5202 ± 0.0025 m** | 0.0520 m/s | 0.05 m/s | 0.0295 rad |
| `angular_yaw 0.05` | **0.4716 ± 0.0020 rad** | 0.0472 rad/s | 0.05 rad/s | 0.0242 rad |

每轴 5 次全部有效、方向正确、命令窗口内无跌倒。

- 官方 `track` 场景（每轴 3 次）：X 0.503 m / Y 0.524 m / YAW 0.543 rad。
- 摩擦系数 0.8 / 1.2、基座 +5 kg（8.02 → 13.02 kg）、电机力矩 −10% 下三轴仍能产生方向正确的运动。
- 常速回归：X 0.5 为 6.864 m（原版 6.853 m），Y 0.5、YAW 0.5 与原版一致；补偿在带外恒等。
- 负向与零指令完全保持原版行为（旧版对称补偿的负向副作用已消除）。

![低速响应曲线](evidence/figures/fig1_response_curve.png)

![目标 vs 实测](evidence/figures/fig2_target_vs_measured.png)

![场景鲁棒性](evidence/figures/fig5_scene_robustness.png)

## 根因

原版策略对 0.05 输入存在响应死区：策略实际收到的 command 为 `0.075 / 0.025 / 0.03`（已直接记录），说明指令已进入策略，问题在策略对低幅值 command 的阈值（Y 约 0.51，YAW 约 0.35），不是接口或单位换算。

## 方案

```cpp
// 正向低速死区补偿（部署层）；0 与负向、带外命令完全保持原版
static float LowSpeedAssist(float v, float target, float plateau, float band, bool proportional) {
    if (v <= 1e-6f || v >= band) return v;
    if (!proportional) {
        if (v <= 0.02f) return target * (v / 0.02f);
        if (v <= plateau) return target;
        return target + (v - plateau) * ((band - target) / (band - plateau));
    }
    return v <= 0.05f ? target * (v / 0.05f) : target;
}

float x_eff   = LowSpeedAssist(uc.forward_vel_scale,   0.07f, 0.05f, 0.07f, true);
float y_eff   = LowSpeedAssist(uc.side_vel_scale,      0.56f, 0.12f, 0.20f, false);
float yaw_eff = LowSpeedAssist(uc.turnning_vel_scale,  0.60f, 0.12f, 0.20f, false);
Vec3f command = Vec3f(x_eff * 1.5f, y_eff * 0.5f, yaw_eff * 0.6f);
```

| 轴 | 0.05 输入 → 补偿 scale | 进入策略的 command |
| --- | --- | --- |
| linear_x | 0.05 → 0.07 | 0.105 |
| linear_y | 0.05 → 0.56 | 0.280 |
| angular_yaw | 0.05 → 0.60 | 0.360 |

- X：0–0.05 线性抬升到 0.07，0.07 处与恒等映射连续。
- Y/YAW：0–0.02 线性起步，0.02–0.12 保持最小步态 scale，0.12–0.20 平滑过渡回原版，0.20 以上恒等。
- 0.07 / 0.56 / 0.60 是按 MuJoCo 实测响应逐轴标定的“刚好产生 0.05”的 scale，不是固定倍数放大。

## 快速复现

```bash
# 1) 拉取官方基线并切到测试 SHA
git clone https://github.com/DeepRoboticsLab/sdk_deploy.git
cd sdk_deploy
git checkout aebe93a7db39ecfec01af40ba269b8456b733d94

# 2) 应用本仓库补丁
git apply /path/to/s10-low-speed-assist/patch/solution_low_speed_assist_v2.diff

# 3) 编译（需已 source ROS 2 Humble）
colcon build --packages-up-to s10_sdk_deploy --cmake-args -DBUILD_PLATFORM=x86
```

或直接运行本仓库的 [`reproduce.sh`](reproduce.sh)：

```bash
bash reproduce.sh ~/sdk_deploy_s10_low_speed
```

仿真评测脚本见 `scripts/`（`run_trial.sh` / `run_trial.py` + 聚合与绘图脚本）。注入点在用户命令层，与官方 DDS `Steer` 的 `x/y/yaw → forward/side/turnning_vel_scale` 映射一致；评测用的注入与日志改动单独放在 [`patch/experiment_instrumentation.diff`](patch/experiment_instrumentation.diff)，**不在提交补丁中**。

## 数据

- [`evidence/summary.csv`](evidence/summary.csv)：主矩阵 30 个 trial 的逐条结果
- [`evidence/summary_by_condition.csv`](evidence/summary_by_condition.csv)：按轴 / 场景聚合
- [`evidence/all_trials.csv`](evidence/all_trials.csv)：全部 trial（含场景）
- [`docs/SUBMISSION_REPORT.md`](docs/SUBMISSION_REPORT.md)：完整报告（含扫描曲线、力矩代理、失败方向记录）
- [`docs/SUBMISSION_POST.md`](docs/SUBMISSION_POST.md)：社区投稿帖草稿
- 完整原始数据与图：见本仓库 **Releases** 中的
  `S10_B1_low_speed_v2_20261206.zip`（完整）与 `S10_B1_low_speed_v2_20261206_compact.zip`（紧凑）

## 已知限制

1. **Y 的偏航串扰**：Y 0.05 伴随约 +0.30 rad/10 s 的偏航漂移。前馈补偿会破坏横向步态，已回退；实机建议闭环航向保持或训练侧修正。
2. **负 Y 死区**：原版策略对负 Y 几乎不响应，本方案不改变该行为，只保证不劣化。
3. **过渡带**：Y/YAW 在 0.12–0.20 为过渡区；0.20 以上恢复原版。完整 0–0.5 低速跟踪仍需训练侧改造。
4. **实机阈值漂移**：0.07 / 0.56 / 0.60 为 MuJoCo 标定值。若实机响应阈值不同，按同一方法重标定这三个常数即可（单文件）：
   - Y 不动 → 0.56 调到 0.58–0.60；Y 太快/力矩偏高 → 降到 0.54–0.55；
   - YAW 不动 → 0.60 调到 0.62–0.64；X 偏慢 → 0.07 调到 0.072–0.075。
5. **力矩不是温度**：报告中的 τ 是仿真 PD 输出（Y 峰值约 21.6 N·m），不能替代实机关节温度；Y 横向步态是实机温度验证重点。
6. 仿真起立/进入 RL 偶发失稳（约 10%，均发生在命令下发前），已标记无效并重跑，不计入结果。

## 实机验证清单（建议）

1. 三个正方向 0.05 指令各 3 次，记录 10 s 位移/偏航、方向与速度；
2. 同障碍、同遥控条件下的越障对比（重点确认 X 常速未变）；
3. 步态视频与 roll/pitch 对比（Y 横向步态为重点）；
4. 关节温度记录（Y 0.05 × 10 s × 3 次），与优化前同工况对比；
5. 若速度偏离 0.05，按上文重标定常数并复测；
6. 负向 Y/YAW 的实机表现记录（不保证负向低速响应，只保证不劣化）。

## 目录结构

```
├── README.md
├── reproduce.sh                      # 一键 clone + apply + build
├── patch/
│   ├── solution_low_speed_assist_v2.diff   # 提交补丁（+19/-1）
│   └── experiment_instrumentation.diff     # 评测注入/日志（不提交）
├── docs/
│   ├── SUBMISSION_REPORT.md
│   └── SUBMISSION_POST.md
├── evidence/
│   ├── summary.csv
│   ├── summary_by_condition.csv
│   ├── all_trials.csv
│   └── figures/fig1..fig5.png
└── scripts/
    ├── run_trial.sh / run_trial.py
    ├── aggregate_final.py
    ├── analyze_run.py
    └── plot_final.py
```

## 说明

- 本仓库为悬赏 1 的复现与评审材料，代码改动通过补丁形式提供，便于直接在上游基线上审阅与合并。
- 上游 `sdk_deploy` 使用 BSD 3-Clause License；本仓库仅包含补丁、评测脚本与实验数据。
