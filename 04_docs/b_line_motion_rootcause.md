# B 线机器人无法移动：根因诊断报告

诊断时间：2026-12-06 13:1x（本地）
范围：只读诊断，未执行任何容器重启或配置修改

## 一、结论摘要

1. **身份链当前已一致，不是运动失败的主因。** node / gateway / motion 三方当前身份均为 `session_id=b41a325a3c124997a139cd84a70f5526`、`robot_id=go2-ros`、`generation=15`。实测 12 秒内 239 条 `/go2/simulation/command` 消息与 motion 侧 `SessionGate.tag` **逐条比对 MISMATCH=0**，`rejected_messages` 冻结在 17637 不再增长，最后一条 `Rejected simulation input` 出现于 2026-12-06T12:22:44。
2. **17637 次拒绝是历史累积噪声。** 任务记录窗口内（3410 帧 render_state）拒绝计数 17427→17573，仅 +146（约 4%），集中在 Unity 会话 generation 逐个递增（记录期为 5→6→…→12，当前 15）的切换瞬间抛出；每次切换瞬间旧 tag 与新命令不匹配即被拒。
3. **真正根因：`experimental_analytic_go2_ik_pd` 控制器对原地偏航的实际执行效率仅约 5%。** 命令已被接受并真实下发给 MuJoCo（`applied_velocity_command` 绝大多数为 `(0.0, ±0.2)`，wz=+0.2 共 1293 帧、-0.2 共 1006 帧），但物理上几乎不转：累计纯转向命令 1081 s，机身累计偏转仅 640.8°（正负相消后净 368.6° / 1707.5 s 全窗口），平均 0.0103 rad/s，为命令 0.2 rad/s 的 **5%**；最长单段 18 s 只转 4.26°（理论应约 206°）。
4. **gateway 的"先转后走"策略放大了该缺陷。** `simulation_gateway.command()` 在 `|wz|>0.01` 时强制 `linear=0`（配置 `allow_combined_motion=false`），因此机器人只被允许原地转；转向执行率仅 5% → 永远停在转向阶段，航向不收敛，路点索引反复跳变（wp=3→4→5→3），delivery 腿 240 s 必然 `leg_timeout`。净位移 0.24~0.47 m 来自 5% 转向下绕过贴边的偶然滑移。
5. **旧 generation 1 会话未残留。** motion 当前绑定 gen15，gen1 已释放，无遗留绑定。

## 二、逐项证据

### 1) 三方身份字段比对

| 组件 | session_id | generation | robot_id | 其他 |
|---|---|---|---|---|
| node 启动日志 | b41a325a…5526 | 2（启动时） | go2-ros | 后由会话事件重新绑定 |
| gateway `/go2/simulation/command` | b41a325a…5526 | 15（239/239 条） | go2-ros | sequence 34576→34814，20 Hz |
| motion `/go2/simulation/motion_status` | b41a325a…5526 | 15 | go2-ros | sequence 8455 |

- 话题端点：publisher `/go2_simulation_gateway` → subscriber `/go2_mujoco_motion`，QoS 双方 RELIABLE/VOLATILE。
- 校验逻辑（`/opt/motion/motion/protocol.py`）：`identity(message)=(session_id, generation, robot_id)`，`not enabled or identity != tag` 时抛 `command identity mismatch or disabled`；同 session 内要求 generation 递增、robot_id 不变。
- 判定：当前三元组完全一致 → 拒绝原因不是当前命令，而是 generation 切换窗口。

### 2) motion 运行状态（`/go2/simulation/render_state` 实测）

| 字段 | 值 |
|---|---|
| session_id / generation / robot_id | b41a325a…5526 / 15 / go2-ros |
| enabled | True |
| control_ready | True |
| world_bound / dynamic_world_bound | True / True |
| command_timed_out | False |
| rejected_messages | 17637（不再增长） |
| last_rejection | command identity mismatch or disabled |
| standing / physics_valid | True / True |
| fault_latched / error | False / 空 |
| controller / controller_qualified | experimental_analytic_go2_ik_pd / True |
| applied_velocity_command（空转时） | [0.0, 0.0, 0.0] |

### 3) 命令下发与接受的落差（b_line_mission_record.jsonl，1707.5 s）

| 指标 | 实测 |
|---|---|
| `/go2/training/cmd_vel` 总数 | 17095（其中 |wz|>0.05 共 12836 条） |
| |wz| 峰值 / vx 峰值 | 0.200 rad/s / 0.09997 m/s |
| applied_velocity_command 主分布 | (0.0, +0.2) 1293 帧；(0.0, -0.2) 1006 帧；(0.0,0.0) 171 帧 |
| 纯转向段（≥1 s）合计 | 1081.0 s，累计 dYaw 640.8° |
| 平均实际转向速率 | **0.0103 rad/s ≈ 命令值的 5%** |
| 机身高度 base_height | 0.294~0.380（min_base_height=0.28，正常） |
| 着地足数量分布 | 4 足 2411 帧、3 足 931 帧、2 足 65 帧 → 支撑正常 |
| 碰撞 | collision_frames/contacts 全为 0 |

结论：命令被 motion 接受（`applied_velocity_command` 非零），机器人支撑正常、无故障锁存，却几乎不产生偏航 → 问题在步态/控制器执行环节，不在身份校验、不在通信、不在物理崩溃。

### 4) 控制器实现要点（`/opt/motion/motion/analytic.py` + `physics.py`）

- 参数：`height=0.30, period=1.2, duty=0.80, lift=0.04`；`kp=80, kd=3, action_scale=1, decimation=5`；`effort_limit=23.5 N·m`；`command_limits=[0.1,0,0.2]`；`allow_combined_motion=false`；`command_timeout_seconds=0.5`。
- 原地偏航由 `targets()` 按刚体速度合成 `velocity=[vx-wz*(hy+d), vy+wz*hx]` 生成足端轨迹，`stride=velocity*period*duty` 并 `clip(±0.16)`；wz=0.2 时 stride 仅约 0.037 m，摆动相时长 `(1-duty)*period=0.24 s`，需足端 0.15 m/s 才能兑现。
- PD 力矩 `tau=kp*(target-q)-kd*dq`，`kd=3` 偏小、`kp=80` 偏大，配合 duty=0.8（摆动相仅 20% 时间）极易在原地形成"踏步/打滑抖动"而非机身偏转，与观测到的 yaw ±4.3° 抖动、位移近零完全吻合。
- 合格性文件 `analytic_qualification.json` 的 turn 验证来自离线脚本 `analytic_motion.py`，与实际 MuJoCo 场景（动态 world、摩擦 0.8、contact condim=6、外部 body 质量计入）叠加后执行力明显下降，故 `controller_qualified=true` 不代表在线可用。

### 5) 拒绝时序与 generation 抖动

- motion stdout 最后一条 `Rejected simulation input` 时间戳 1796559764（2026-12-06T12:22:44Z），此后 45 分钟无新增拒绝。
- 记录期 render_state 的 generation 序列 5,6,7,8,9,10,11,12，每代约 490 帧（约 100 s 一轮），与交接瞬间 4% 拒单率、rejected_messages 阶梯式增长对应。
- 判定：Unity 侧会话反复重建导致 generation 持续自增，是拒绝告警与计数增长的来源，但它只丢掉切换瞬间的命令（<5%），不足以造成机器人整体不动。

## 三、修复方案（按优先级，未执行）

### P0 恢复可用运动：修正站姿/步态参数使原地偏航可达

1. 在 `/opt/motion/config/go2.json` 中提高偏航轨迹幅度与摆动相占比，建议组合：
   - `duty: 0.80 → 0.60`（延长摆动相，使 stride 能在 0.48 s 内兑现）；
   - `period: 1.2 → 0.9`（提高步频，弥补单步幅度）；
   - `lift: 0.04 → 0.05`（减少摆动期拖地打滑）。
2. 调整 PD：`kp: 80 → 40~50`、`kd: 3 → 6~8`，抑制高频抖动导致的足端滑移，让力矩转化为机身偏转。
3. 放宽 stride 上限 `clip(±0.16) → ±0.20`，使 wz=0.2 时的 stride（0.037 m）不被周期/占空比双重衰减。
4. 修改后必须重新跑 `scripts/analytic_motion.py` 与在线单命令验证（下发纯 wz=0.2 持续 5 s，要求实测 yaw 速率 ≥0.1 rad/s，即命中率 ≥50%）。

### P1 解除"只能原地转"的锁死结构

1. `simulation_gateway.command()` 的 `if rotation_only or abs(angular) > .01: linear = 0` 会无限期停留在转向阶段。建议增加转向达成判据：当 `|实测 yaw_rate| < 0.3*|命令 wz|` 持续 >1.5 s，则降级为"允许小线速度伴随转向"（`allow_combined_motion=false → true`，`linear` 限幅 0.03 m/s），避免航向永不收敛。
2. 或在 node 侧把 `angular_rps` 命令分档（0.05 / 0.10 / 0.15 / 0.20），逐档试探最大可执行值，用可达角速度代替 0.2 rad/s 的固定上限。

### P2 消除 generation 抖动带来的 4% 掉命令

1. 记录并复用 Unity 会话：会话未失效时不要重建，避免 generation 每约 100 s 自增一次。
2. motion/gateway 侧在检测到 `motion_status.generation` 变化时暂停发命令 200 ms 再恢复，可把交接期拒绝降为 0。

### P3 观测与验收

1. 修复后跑单腿 delivery，验收指标：delivery 腿内实测 yaw 速率 ≥0.1 rad/s、净位移 ≥2 m、`rejected_messages` 增量 ≤10、mission 阶段能进入 `unloading`。
2. 保留 `b_line_mission_record.jsonl` 作为对照基线（本次已含 1707.5 s、3410 帧 render_state 与 17095 条 cmd_vel）。

## 四、未决与限制

- 尚未在 mission 期间做"命令—机身响应"毫秒级联采集（现有数据为 5 Hz render_state + 20 Hz 命令），若需定位到关节级失效，需要在 motion 容器内以 50 Hz 记录 `joint_torque/joint_position/foot_normal_force` 与命令的对齐曲线。
- 未修改任何配置，`rejected_messages=17637` 与 `fault_latched=False` 均为实测原值。