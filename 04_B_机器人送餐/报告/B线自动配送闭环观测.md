# B 线自动配送闭环观测（10 分钟只读）

观测时间：2026-12-07 10:48–10:58（容器内相对 0–608 s）
观测方式：仅订阅，不发布任何 cmd_vel；2 s 采样一次，共 305 帧
数据：`temp\b_line_mission_observe.jsonl`
控制器：`experimental_analytic_go2_ik_pd`，motion 镜像 `hbut-ros2-motion:student-v1`

## 核心结论

**没有任何一次 mission 达到 completed 状态。**

10 分钟内自动下单连续下发 3 个 mission（generation 6→7→8），全部止步于 `delivery` 腿：

| mission | 观测内阶段序列 | 结束状态 | delivery 实际时长 | 失败原因 |
|---|---|---|---|---|
| g6.mission-6 | delivery → failed | failed | 观测开始即已在 delivery，至 failed 累计 elapsed 245.0 s | `leg_timeout` |
| g7.mission-7 | pickup → loading → delivery → failed | failed | 126 s → 366 s，约 240 s | `leg_timeout` |
| g8.mission-8 | loading → delivery（观测结束仍在跑） | 未结束 | 372 s → 608 s，已 236 s，elapsed 239.9 s | 尚未判失败 |

`unloading`、`return`、`completed` 三个阶段在整段观测中一次都没有出现。

## 1. 各 mission 关键指标

| 指标 | mission-6 | mission-7 | mission-8 |
|---|---|---|---|
| pickup 耗时 | 1.63 s（观测前完成） | 1.63 s | 1.57 s |
| loading 耗时 | 观测前完成 | 约 2 s（采样分辨率内） | 约 2 s |
| delivery 耗时 | ≥118 s（观测内）／elapsed 245.0 s | 约 240 s | 236 s+ 仍在跑 |
| return 耗时 | 无 | 无 | 无 |
| leg_timeout | 是（delivery） | 是（delivery） | 未触发（已到 239.9 s，接近阈值） |
| 净位移 | 0.557 m | 0.000 m | 0.370 m |
| 路径长度 | 2.081 m | 3.660 m | 3.115 m |
| 净偏航累计 | +0.08° | 0.00° | -0.36° |
| 偏航绝对值累计 | 44.7° | 106.1° | 116.5° |
| 到达判定距离 | 话题未暴露 | 话题未暴露 | 话题未暴露 |
| collision_frames | 话题未暴露 | 同 | 同 |
| collision_contacts | 话题未暴露 | 同 | 同 |
| dynamic_collision_contacts | 话题未暴露 | 同 | 同 |

说明：`/go2/training/evaluation`、`/go2/training/task` 在观测期间 `ros2 topic echo --once` 均无输出（只能确认存在订阅者，取不到报文），`navigation_status`/`mission.status`/`render_state` 三个结构里也没有碰撞接触与目标距离字段。因此 collision 三项与到达判定距离本轮**没有真实数据**，不做推断。

mission-7 是唯一完整走出 `pickup → loading → delivery` 的样本：净位移 0、路径 3.66 m，即绕了一圈回到原点，随后 `leg_timeout`。

## 2. 运动状态

| 指标 | g6 | g7 | g8 |
|---|---|---|---|
| control_ready 为 true 帧占比 | 0.738（稳态 0.750） | 0.863（稳态 0.866） | 0.883（稳态 0.881） |
| standing 为 true 帧占比 | 与 control_ready 完全一致 | 同 | 同 |
| base_height 范围 | 0.2836–0.3159 m | 0.2816–0.3141 m | 0.2832–0.3144 m |
| fault_latched | false | false | false |
| error | 空 | 空 | 空 |
| command_timed_out | false | false | false |

约 12%–26% 的采样帧 `control_ready=false`，且散布在整个交付过程（如 g7 出现于 120/128/132/144/148/156 s…），不是集中在 generation 切换瞬间。`standing` 与 `control_ready` 逐帧完全同真同假，说明站立判定与就绪判定同源。

## 3. applied_velocity_command 与实际偏转

| 指标 | g6 | g7 | g8 |
|---|---|---|---|
| vx 非零帧占比 | 0.361／稳态 0.393 | 0.444／0.462 | 0.425／0.432 |
| wz 非零帧占比 | 0.377／0.357 | 0.290／0.294 | 0.300／0.297 |
| vx 峰值 | 0.100 m/s | 0.100 m/s | 0.098 m/s |
| wz 峰值 | 0.200 rad/s | 0.200 rad/s | 0.200 rad/s |
| \|wz\| 均值（含零帧） | 0.0656 | 0.0539 | 0.0530 |
| \|wz\| 均值（仅非零帧） | 0.1838 | 0.1834 | 0.1788 |
| 实际平均偏航速率（\|Δyaw\|/时长） | 0.0067 rad/s | 0.0076 rad/s | 0.0087 rad/s |
| 执行效率（实际 / 命令\|wz\|均值） | 10.2% | 14.1% | 16.4% |

自动任务下发的 wz 峰值正好是 0.2 rad/s，与上一轮复测口径一致；实际偏航速率 0.0067–0.0087 rad/s，仍只相当于命令的 10%–16%。这是 delivery 腿跑不出距离的直接对应现象：三个 mission 都在约 240 s 的 delivery 腿时限内只产生 0–0.56 m 净位移。

## 4. rejected_messages 增量

| 指标 | g6 | g7 | g8 |
|---|---|---|---|
| 起始 → 结束 | 3944 → 3964 | 3964 → 3984 | 3984 → 3984 |
| 增量 | +20 | +20 | 0 |
| last_rejection | command identity mismatch or disabled | 同 | 同 |

每换一次 generation 恰好多出 20 条 rejected，同一 generation 内部不再增长；`last_rejection` 始终是 `command identity mismatch or disabled`，属切换沿的旧身份命令被拒，不构成运行期故障。

## 5. dashboard 18190 暂停/停止自动下单的能力边界（只查未执行）

只读排查结果：

- 18190 → 容器 8088，服务为 `ros2 run restaurant_sim_bridge sim_dashboard`，在 compose 里明确标注 **Read-only Dashboard**。
- 实际 HTTP 路由只有 GET 只读族：`/`、`/api/state`、`/api/interfaces`、`/api/raw`、`/api/lidar`、`/api/raw/lidar`、`/api/raw/image`、`/api/frame.jpg`、`/stream.mjpg`。
- 代码中不存在 `do_POST` / `do_PUT` / `do_DELETE`，`/docs`、`/openapi.json`、`/api/missions`、`/api/orders` 等一律 404。

**结论： dashboard 的 18190 没有暂停或停止自动下单的接口，无论参数如何都无法通过它停单。** 自动下单的发布方不在 dashboard 进程内（`/go2/training/mission` 的发布者节点名为 `_NODE_NAME_UNKNOWN_`，即 Unity 侧经 ros_tcp_endpoint 下发）。

现有可用的相关通道只有一条 ROS 话题（本轮未执行）：

- 话题：`/go2/training/navigation/cancel`，类型 `std_msgs/msg/String`
- 发布者：`restaurant_delivery_student`（student 节点自身发出，`contract.py` 中 `CANCEL_TOPIC`）
- 订阅者：`go2_simulation_gateway`
- 网关处理：`simulation_gateway.py` 中 `cancel(text)` 解析传入参数，若 request_id 对应的请求已存在或参数为空则返回 False（不生效），否则把 `request / navigation / nav_at` 清空并推进 request_serial，返回 True。

即该通道是"取消当前这一个导航请求"（且需要新的、未被处理过的 request_id），不是"停止自动下单"的开关。要真正停掉自动下单流，只能从 Unity 端（停止 Play 或教学套件里的自动下单开关）处理，容器侧没有对应接口。

## 6. 对后续干净转向测试的影响

- 本轮全程只读，未发布任何 cmd_vel，数据未被探针污染：applied vx 非零占比 36%–46% 来自自动 delivery 指令本身，与探针无关。
- 只要自动下单仍在跑（当前 mission-8 仍在 delivery，且失败后会立刻起 mission-9），`/go2/training/cmd_vel` 就会被 mission 控制器占用，纯转向测试仍会被覆盖。
- 因此干净转向测试的前置条件仍是必须先停掉自动下单，而这一步只能在 Unity 端完成，dashboard 18190 无法代劳。