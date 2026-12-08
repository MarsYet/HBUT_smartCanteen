# 智慧餐厅机器人 B 线实验记录

记录日期：2026-12-07
实验对象：HBUT-RESTAURANT 智慧餐厅配送闭环（B 线）
控制器：experimental_analytic_go2_ik_pd（课程授权可编辑实验控制器）

---

## 一、实验目标与验收标准

### 1.1 目标
在限定的学生接口与仿真环境下，完成配送闭环：pickup → loading → delivery → unloading → return → completed。

### 1.2 验收标准（仿真侧判定）
| 项目 | 标准 |
| --- | --- |
| 到达判定 | Unity 水平距离 ≤ 0.85 m |
| 碰撞 | 全程零碰撞（collision_frames = 0） |
| 完成判定 | completed 由注册状态机产生，非自报 |
| 禁用信息 | Unity 世界坐标、NavMesh、碰撞体、root 位姿/yaw、IMU 本体、关节状态、深度图、仿真里程计、TF 真值 |

### 1.3 控制契约
- 接口周期 tick_period_s = 0.1
- 线速度限幅 vx ∈ [0, 0.1] m/s
- 角速度限幅 wz ∈ [-0.2, 0.2] rad/s
- 互斥约束：|wz| > 0.01 时强制 vx = 0（不允许边走边转）

---

## 二、系统架构与环境配置

### 2.1 运行环境
| 组件 | 配置 |
| --- | --- |
| 操作系统 | Windows 11 |
| 仿真前端 | Unity 6000.3.28f1，工程 HBUT-RESTAURANT，场景 Restaurant-Operations |
| 物理/运动层 | MuJoCo（容器 hbut-student-motion，工作目录 /opt/motion） |
| ROS 中间件 | ROS 2 Jazzy，ROS_DOMAIN_ID = 45 |
| ROS-TCP 端口 | 12100 |
| Dashboard 端口 | 18190 |

### 2.2 五容器部署
| 容器 | 职责 |
| --- | --- |
| hbut-student-motion | MuJoCo 物理与 Go2 运动控制 |
| hbut-student-node | 学生四模块（sensing / localization / planning / control）运行节点 |
| hbut-student-gateway | Unity ↔ ROS2 网关 |
| hbut-student-bridge | ROS-TCP 桥接 |
| hbut-student-dashboard | 状态面板 |

### 2.3 关键话题
| 话题 | 类型 | 用途 |
| --- | --- | --- |
| /go2/training/cmd_vel | geometry_msgs/msg/Twist | 控制指令下行（约 10 Hz） |
| /go2/training/mission/status | std_msgs/msg/String | 任务阶段状态 |
| /go2/training/status | std_msgs/msg/String | 训练侧状态（含 fault_latched / physics_valid） |
| /go2/training/lidar/attitude | std_msgs/msg/String | 姿态与 session 元数据（JSON） |
| /go2/simulation/render_state | 自定义 JSON | 物理时间、位置、四元数（20 Hz） |

---

## 三、四模块实现与自测

源码目录：`TeachingKit\student\ros2\src\restaurant_delivery_student\restaurant_delivery_student\`

| 模块 | 职责 |
| --- | --- |
| sensing.py | 激光/栅格感知，障碍提取 |
| localization.py | 基于先验地图的位姿估计（不依赖真值） |
| planning.py | 走廊路径规划与航点生成 |
| control.py | 速度指令生成（含转向门槛、方向迟滞、限幅） |

自测结果：`test/module_selftest.py` **37/37 通过**。

---

## 四、运动层调参实验（关键主线）

### 4.1 背景
早期基线（yaw_gain = 0.1）下，7 单 pickup 全部成功（arrival_distance_m = 0.015，collision_frames = 0），但 delivery 全部 leg_timeout（约 243 s）失败。
定位：纯 wz 累计 1081 s 仅偏转 640.8°，平均偏航速率 0.0103 rad/s，机器人几乎原地不动。

### 4.2 参数演进与实测结果

| 版本 | 关键参数 | 平均偏航速率 | 指令达成率 | 稳定性 | 结论 |
| --- | --- | --- | --- | --- | --- |
| v1 | yaw_gain = 0.1 | 0.0047 rad/s | 低 | 稳定 | 落足点偏移 0.0047 m，clip ±0.02 从未触发 |
| v2 | yaw_gain = 0.2 | 0.0067~0.0087 rad/s | 低 | 稳定 | 提升有限 |
| v3 | yaw_gain = 0.1 + wz_gain = 1.0 | 0.00468 rad/s | 2.6% | 稳定 | 前向效率由 13% 提升到 84%，但偏航仍不足；符号一致率 52.3% |
| v4 | 新增 yaw_diff_gain = 0.15（差速） | 0.00469 rad/s | 低 | 稳定 | 差速项被证伪：diag trot 下左右腿前后位移互相抵消，仅产生侧偏 |
| v5 | yaw_gain = 1.2 | 未测（倒地） | — | 失稳 | 落足点偏移 0.0562 m，base_height 跌至 0.079 m，fault_latched = fallen_or_body_collision，motion_ready = false，generation 由 7 跳到 180 |
| v6 | yaw_gain = 0.5，clip ±0.08 | 0.1844 rad/s | 93.65% | 部分失稳 | 达成率大幅提升，但 101/2199 帧 fault、physics_valid = false，base_height 最低 0.0772 m |
| v7 | yaw_gain = 0.5，clip 收窄至 ±0.025 | 0.1044 rad/s | 52.9% | 稳定 | 倒地消除（generation 恒 1，base_z_min 0.2851），但净转向仅 1.05°/115 s |
| v8 | v7 + 转向方向时间锁 TURN_FLIP_HOLD_TICKS = 12 | — | — | 稳定至 65 s | 符号翻转 108 次，净偏航 -0.01°/115 s，delivery 运行约 65 s 后出现 101 帧 fault，mission-6 cancelled |
| v9 | v8 + 脉冲转向 TURN_PULSE_TICKS = 3 / PULSE_PERIOD_TICKS = 8 | 指令 0.1926 rad/s | — | 稳定 | 符号翻转由 108 次降至 11 次，偏航跨度由 12.75° 收敛至 3.45°，零 fault、z_min 0.2868 m；但净偏航仍仅 0.18°/49.2 s |

### 4.3 落足点偏移核算（关键约束）
代码中 `tangential = [-(hy+d), hx]`，模长约 0.2399 m（非单位向量），偏移量 = yaw_gain × yaw_err × 0.2399：

| yaw_gain | yaw_err = 0.195 时偏移 | 实测结果 |
| --- | --- | --- |
| 0.1 | 0.00468 m | 稳定，净偏航极小 |
| 0.5 | 0.02339 m | 稳定，达成率 52.9% |
| 1.2 | 0.05614 m | 倒地（历史倒地包络 0.056 m） |

clip ±0.025 的设计依据：只在 yaw_err > 0.208 时介入，不触碰已验证干净的 0.0234 m 工作点，可阻止饱和指令（yaw_err = 0.5 时 0.060 m）越过倒地包络。

### 4.4 摩擦核算
go2.xml 足端 `friction="0.4 0.02 0.01"`，`condim="6"`，`priority="1"`，地面 priority 较低，实际等效 μ = 0.4。
手算表明摩擦不是偏航失效的主因。

---

## 五、v8 实验的关键新发现

### 5.1 观测方法
部署 turn_obs.py，同时订阅 render_state（四元数解算 yaw）、cmd_vel（wz）、mission/status（阶段），输出帧级 trace 与统计。第四轮观测 115 s，采样 2299 帧（约 33 Hz，平均帧间隔 0.0305 s）。

### 5.2 数据
| 指标 | 数值 |
| --- | --- |
| 偏航指令符号翻转 | 108 次 / 115 s |
| 单次持续（中位） | 0.03 s |
| 最长持续 | 13.07 s |
| 净偏航 | -0.01° |
| 偏航跨度 | 12.75° |
| 实测偏航速率为正帧 | 906 |
| 实测偏航速率为负帧 | 974 |
| 实测偏航速率为零帧 | 398 |
| 偏航速率绝对中位数 | 0.0848 rad/s |
| yaw 帧间抖动（中位） | 0.126° |
| yaw 帧间抖动（P90） | 0.611° |
| 故障帧 | 101（集中于 65.0 ~ 70.0 s） |
| 任务结果 | mission-6 delivery cancelled；mission-7 delivery failed |

### 5.3 机理结论
1. **姿态估计不是噪声源**：yaw 帧间抖动中位仅 0.126°、P90 0.611°，相对指令幅度（约 0.15 rad ≈ 8.6°）可忽略。
2. **物理层真实地左右摆动**：实测偏航速率正负帧数几乎各半（906 : 974），说明机器人并非"转不动"，而是"来回摆"。
3. **净偏航为零的原因**：diag trot 步态左右腿相位对称，落足点偏移产生的 yaw 力矩在半个步态周期内被反向抵消，只留下身体摆动，无法积累成净偏航。
4. **因此调整 yaw_gain / clip / 方向锁均无法根治**：v1~v8 全部实验一致指向同一机理，参数层面已到现有步态的物理上限（稳定偏移 0.0234 m 对应的偏航速率约 0.10 rad/s，且实际净转向接近零）。
5. **65 s 后 fault 的原因**：delivery 持续 65 s 后出现 101 帧 fault（z 由 0.295 m 跌至 0.0772 m），属长时间原地摆动导致的失稳/碰撞，而非指令越界。

---

## 六、v9 脉冲转向对照实验（机理验证）

### 6.1 设计思路
若"净偏航为零"源于连续指令下步态左右摆动在一个步态周期内自我抵消，那么把转向指令切成短脉冲、中间插入静默 tick，让摆动衰减，理论上可以留下残余净转角。
实现：在 control.py 的转向分支加入脉冲门控，`TURN_PULSE_TICKS = 3`（发出转向指令的 tick 数）、`PULSE_PERIOD_TICKS = 8`（周期），即每 8 个 tick 中 3 个 tick 转向、5 个 tick 静默，静默期间保持已提交方向但输出零速度。

### 6.2 实测结果（49.2 s，1945 帧）
| 指标 | v8（连续转向） | v9（脉冲转向） | 变化 |
| --- | --- | --- | --- |
| 指令符号翻转 | 108 次 / 115 s | 11 次 / 49.2 s | 大幅收敛 |
| 偏航跨度 | 12.75° | 3.45° | 摆动显著减小 |
| 净偏航 | -0.01° | 0.18° | 仍接近零 |
| 故障帧 | 101 | 0 | 完全消除 |
| 最低 base_z | 0.0772 m | 0.2868 m | 姿态完全稳定 |
| 转向指令帧占比 | 约 76% | 13.8% | 按脉冲设计 |
| 转向时平均指令 | — | 0.1926 rad/s | 接近饱和 |

### 6.3 结论
脉冲策略把姿态稳定性做到最好（零故障、摆动跨度仅 3.45°），但**净偏航依旧只有 0.18°**。这说明摆动并非"指令振荡未衰减"造成，而是**步态本身在偏航方向无法产生净力矩**：无论连续还是脉冲，给定 wz 后身体只是原地小幅摆头，不积累朝向变化。
至此 v1~v9 九个版本一致收敛到同一结论，运动层参数级调优已到边界。

---
## 七、B 线完成度

| 阶段 | 状态 | 证据 |
| --- | --- | --- |
| 环境与四模块自测 | 完成 | 37/37 通过 |
| pickup | 达成 | arrival_distance_m = 0.015，collision_frames = 0 |
| pickup → loading | 达成 | mission-3、mission-6 均正常进入 loading |
| loading → delivery 阶段启动 | 达成 | mission-6.8.delivery 正常下发 |
| delivery 到达 | **未达成** | 全部 cancelled / failed / leg_timeout |
| unloading | 未达成 | 依赖 delivery 到达 |
| return | 未达成 | 依赖 unloading |
| completed | 未达成 | 0 次 |

---

## 八、结论与下一步建议

### 8.1 结论
B 线配送闭环未能在本次实验窗口内跑通，阻塞点唯一且明确：**MuJoCo 侧 Go2 diag trot 步态无法将落足点偏航偏移转化为净偏航**。控制层与规划层已排除（37/37 自测通过，pickup 稳定达成）。

### 8.2 下一步建议（按优先级）
1. **改变步态本身**：引入非对称 duty（左右腿占空比差）或 turn-in-place 专用步态，使 yaw 力矩在步态周期内不再自我抵消。这是唯一可能根治的方向。
2. **身体姿态偏置**：在转向时叠加侧倾/俯仰偏置，改变支撑多边形中心，提升单周期净 yaw 积累。
3. **平台侧确认**：核实课程提供的 motion 镜像是否暴露 turn-in-place 步态参数（当前仅暴露 yaw_gain / wz_gain / 步态周期等）。
4. **契约层面**：若允许在 |wz| 略大于 0.01 时仍保留少量 vx，可改用圆弧行走策略绕过原地转向瓶颈，但当前契约明确禁止。

### 8.3 已回退的无效方向（避免重复投入）
- 单纯增大 yaw_gain（>0.5 必失稳）
- 差速项 yaw_diff_gain（被物理机理证伪）
- 转向方向时间锁（物理层摆动不因指令锁定而改变）
- 营业倍速提速（只加速 Unity 业务层，MuJoCo 按墙钟推进，且会加剧订单堆积）

---

## 九、附录：关键文件与命令

### 9.1 关键文件
| 文件 | 路径 |
| --- | --- |
| 运动控制器 | `...\TeachingKit\student\ros2\motion\motion\analytic.py` |
| 控制模块 | `...\student\ros2\src\restaurant_delivery_student\restaurant_delivery_student\control.py` |
| 规划模块 | 同目录 planning.py |
| 定位模块 | 同目录 localization.py |
| 感知模块 | 同目录 sensing.py |
| compose 配置 | `...\student\ros2\compose.yaml` |

### 9.2 常用命令
- 重建 motion 镜像（须先关闭 Unity）：`docker compose build motion`
- 重建并重启 motion 容器：`docker compose up -d --no-deps --force-recreate motion`
- 控制模块重编译（需 root 权限）：`docker exec -u 0 hbut-student-node bash -lc "cd /opt/restaurant_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select restaurant_delivery_student"`
- 重启学生节点：`docker compose restart student`
- 观测转向：`docker exec hbut-student-node python3 /tmp/turn_obs.py 115 /tmp/out.jsonl`

### 9.3 源码备份清单（temp 目录）
analytic.py.orig、analytic.py.pre_revert、analytic.py.pre_phase、analytic.py.pre_feedback、analytic.py.pre_signfix、analytic.py.pre_diffdrive、analytic.py.pre_strongloop、analytic.py.pre_gain12、analytic.py.pre_revert05_194111、analytic.py.clip025_*、control.py.pre_fliplock_201145
