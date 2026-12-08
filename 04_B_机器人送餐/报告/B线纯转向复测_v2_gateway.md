# B 线纯转向复测记录 v2（gateway 通道 / /go2/training/cmd_vel）

- 日期：2026-12-07
- session_id：08b5e70277624513bcda1e46946b593c，generation=4
- 控制器：experimental_analytic_go2_ik_pd（含相位修正相位元组 RR=0.5 / RL=0、wz_gain=3.0）
- 发布方式：10 Hz Twist 至 /go2/training/cmd_vel；采样 5 Hz 写 jsonl（230 行）
- 位姿来源：/go2/simulation/render_state 的 position / quaternion 解算
- 数据：temp\b_line_yaw_gateway_v2.jsonl

## 三段对比

| 段 | 时长 s | 命令 wz | 起 yaw° | 止 yaw° | Δyaw° | 平均偏航速率 rad/s | 净位移 m | applied wz 非零占比 | applied wz 范围 | applied vx 非零占比 / 均值 | foot_contact | base_height m | rejected Δ |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A 零速基线 | 9.81 | 0 | 0.13 | 0.63 | +0.50 | 0.00090 | 0.059 | 28.0% (14/50) | -0.200 ~ +0.200 | 60.0% / 0.046 | 1–4 | 0.2876–0.3153 | 0 |
| 隔离1 | 1.80 | 0 | 0.31 | 0.40 | +0.10 | 0.00094 | 0.030 | 60.0% (6/10) | -0.172 ~ +0.200 | 40.0% / 0.034 | 2–4 | 0.2879–0.3122 | 0 |
| B 正转 | 14.81 | +0.2 | -1.76 | 0.26 | +2.02 | 0.00238 | 0.020 | 30.7% (23/75) | -0.200 ~ +0.200 | 53.3% / 0.036 | 1–4 | 0.2865–0.3139 | 0 |
| 隔离2 | 1.81 | 0 | -0.40 | 0.40 | +0.79 | 0.00765 | 0.021 | 20.0% (2/10) | -0.139 ~ +0.200 | 70.0% / 0.049 | 2–4 | 0.2895–0.3122 | 0 |
| C 反转 | 14.80 | -0.2 | 0.07 | 0.19 | +0.12 | 0.00014 | 0.078 | 26.7% (20/75) | -0.200 ~ +0.200 | 60.0% / 0.043 | 2–4 | 0.2860–0.3124 | 0 |
| 隔离3 | 1.80 | 0 | 1.90 | -1.18 | -3.08 | -0.02982 | 0.008 | 30.0% (3/10) | -0.200 ~ 0.000 | 50.0% / 0.042 | 2–4 | 0.2868–0.3103 | 0 |

全程：nonfoot_contact_count 恒为 0；command_timed_out 全程 false；control_ready 占比 98.7%~100%；
last_rejection 仍为历史值 command identity mismatch or disabled（3904，无新增）。

## 三条判据结论

1. 平均偏航速率 ≥0.1 rad/s：B=0.00238、C=0.00014，均 <0.05 → **不合格**。
2. B/C 的 Δyaw 符号必须相反：B=+2.02°、C=+0.12°，同为正 → **不满足**。
3. 命令段至少为 A 零速基线的 5 倍：B/A=2.6 倍、C/A=0.16 倍 → **不满足**。

## 数据有效性判定（关键）

本次数据不能作为「步态相位/增益修正无效」的结论证据，原因是命令通道被自动配送任务占用：

- A 段命令 wz=0，但 applied_velocity_command 出现 ±0.2、±0.13~0.17 的非零 wz（28% 帧），命令与施加值不同步。
- B 段命令 +0.2，applied wz 同时出现 -0.200 与 +0.141（符号混杂）。
- 全程 applied vx 非零占比 50%~60%、均值 0.036~0.046，而所有段 linear.x 命令恒为 0。
- 测试结束时 render_state.applied_velocity_command = [0.0721, 0, 0]（vx 非零、wz=0）。
- navigation_status.request_id = 08b5e702...g4.mission-4.22.delivery，说明自动 mission-4 处于 delivery 阶段并在持续下发命令。
- 话题拓扑：/go2/training/cmd_vel 唯一订阅者为 restaurant_dashboard（BEST_EFFORT），motion 不直接订阅；探针与 mission 控制器共用该通道，命令互相覆盖。

## 下一步建议

1. 先中止/暂停自动下单（停止 mission-4 级联下发），确认 navigation_status 无 active request_id。
2. 在无 mission 干扰窗口重跑同一 A/B/C 序列，复测以 applied_wz 与 cmd_wz 一致率作为数据有效性前置检查（一致帧占比 <90% 即判数据无效）。
3. 若干净窗口下转速仍 <0.05 rad/s，再回查 analytic.py 相位与 wz_gain 是否被 motion 容器实际加载。