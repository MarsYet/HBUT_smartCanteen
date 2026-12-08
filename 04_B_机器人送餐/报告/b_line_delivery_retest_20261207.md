# B 线配送复测记录（步态参数改造验证）

- 采集时间：2026-12-07，时长 170.2 s，采样 4 Hz，有效帧 681
- 会话：`aabfc95f09a74e9788dbcf7497ccc854`，generation 5 → 6（采集内发生一次重派）
- 控制器：`experimental_analytic_go2_ik_pd`（已应用新步态参数镜像 `hbut-ros2-motion:student-v1`）
- 原始数据：`temp\b_line_delivery_retest.jsonl`，容器内 `/tmp/b_line_retest.jsonl`

## 1. motion_status 就绪核查

| 项目 | 采集中取值 |
|---|---|
| world_bound | true（全程） |
| physics_valid | true（681/681） |
| standing | true 仅 145/681 帧（21%） |
| control_ready | true 仅 145/681 帧（21%） |
| readiness_reason | `settling_or_airborne`（多数帧） |
| controller_qualified | false（editable lab 预期） |
| fault_latched / error | false / 空 |
| base_height | 0.2802 ~ 0.3031 m（在限界内） |
| nonfoot_contact_count | 0（全程无非法触地） |
| contact_count | 6 或 8 |
| sequence | 4130 → 4756 |

## 2. 任务时间线

| 时刻(采集内 s) | 事件 |
|---|---|
| 0 | mission-5（`...g5.mission-5`）已在 delivery，marker_id=2，elapsed 205.4 s |
| 21.0 | 首帧 `applied_velocity_command=[0,0,-0.2]` |
| 41.1 | mission-5 置 `failed`，elapsed 止于 243.8 s |
| 41.3 | mission-6（`...g6.mission-6`，generation 6）接管，机器人在 (0.00, 8.83) 重新就位 |
| 41.8 | mission-6 pickup 完成，elapsed 1.52 s（marker 49） |
| 42 ~ 170.3 | delivery 持续 active，marker 2，结束时 elapsed 125.9 s，仍 active |

## 3. 关键指标

| 指标 | 实测 | 期望/昨日对照 |
|---|---|---|
| delivery 阶段累计时长 | mission-5 采集内 41.1 s（整段 243.8 s 后 failed）；mission-6 采集内 128.5 s 未完成 | 昨日 7 单约 243 s 失败 |
| wz 非零帧 / 总帧 | 126 / 681（18.5%） | — |
| applied wz 非零帧 | 64 帧，取值 ±0.2 | 命令已进入 applied 层 |
| applied vx 非零帧 | 0 | 全程无前进分量 |
| 平均偏航速率（wz≠0 帧段） | **+2.5e-4 rad/s** | 命令 0.2 rad/s，达成率约 0.1% |
| 平均偏航速率（gen5 全段） | -1.3e-4 rad/s | 昨日 1.03e-2 rad/s |
| yaw 变化范围 | -3.84° ~ +3.25°（跨度 7.09°） | — |
| 净位移 | mission-6 段 y 8.827→8.498 ≈ 0.33 m（被动漂移，非行走） | 昨日 0.24~0.47 m |
| rejected_messages 增量 | 84 → 105（+21 / 170 s） | 昨日约 4%/窗口 |
| last_rejection | 恒定 `command identity mismatch or disabled` | — |
| 进入 unloading / completed | 否 | 未进入 |
| 碰撞 / 非足接触 | nonfoot_contact=0，fault_latched=false | 无碰撞 |
| 结束可用内存 | 容器 MemAvailable 6196.5 MB；宿主 Unity 启动后余量约 969 MB | 阈值 400 MB，未触发中止 |

## 4. 结论

新步态参数（period 0.9 / duty 0.60 / lift 0.05 / kp 45 / kd 7 / stride ±0.20）**未恢复移动能力**，且比昨天更差：

1. applied 层 `vx` 恒为 0，配送从未下发前进速度；`wz=±0.2` 虽已进入 applied，实际偏航速率仅 2.5e-4 rad/s，约为命令值的 0.1%（昨日约 5%）。
2. `control_ready` / `standing` 仅 21% 帧为 true，`readiness_reason=settling_or_airborne` 持续，说明机器人大部分时间处于失稳或腾空判定，支撑相未建立——与 kp 由 80 降到 45 后支撑力矩不足（维持 5 N·m 需位置误差 0.111 rad）一致。
3. `rejected_messages` 仍以每秒约 0.12 次累加，`last_rejection` 固定为 `command identity mismatch or disabled`，会话侧命令身份校验仍未通过。
4. mission-5 在 243.8 s 后 failed、mission-6 再次 pickup 后 delivery 停滞，配送闭环仍未跑通。

## 5. 建议（未执行，仅记录）

1. 优先回退 kp/kd 至 80/3 单独验证，确认失稳是否由 kp=45 引入；duty 0.60 与 lift 在支撑不足时会放大腾空判定。
2. 单独排查 `command identity mismatch or disabled`（gateway 与 motion 的 session/generation/sequence 三元组），在 applied vx 能出现非零值前，任何步态参数对比都不成立。
3. 交付前需重跑 `scripts/qualify_analytic.py` 恢复 `controller_qualified`。
