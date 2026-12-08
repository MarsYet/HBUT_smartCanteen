# 智慧餐厅 B 线进度快照（2026-12-08）

## 一、这份快照是什么

B 线「机器人送餐」在 2026-12-07 全天攻坚后的**分支存档点**。

存档意图：**在此分支。先按自行实现的方向推进；约两周后（2026-12-22 前后）拿到教师对步态训练/策略迁移的具体要求后，回到这个点重做一遍。**

状态定性：**配送闭环未完成**。四个模块功能齐备、自测通过，但没有任何 mission 到达 `completed`，delivery 全部 `failed / cancelled / leg_timeout`。根因已定位到步态层，不是导航层。

## 二、本地 git 存档位置

| 项目 | 值 |
|---|---|
| 仓库 | `C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam` |
| 分支 | `b-line-snapshot-2026-12-08` |
| commit | `44c696c` |
| tag | `b-line-snapshot-2026-12-08`（指向 44c696c） |
| 基线 | `main` @ `bf0b23d`（保持原样，未被覆盖） |

取回命令：

```bash
cd <edam 仓库>
git checkout b-line-snapshot-2026-12-08
```

回到课程原始基线：

```bash
git checkout main
```

## 三、代码改动清单（相对 main）

```
student/ros2/motion/motion/analytic.py                          |  80 ++-
student/ros2/src/restaurant_delivery_student/control.py         | 208 +++++-
student/ros2/src/restaurant_delivery_student/localization.py    | 636 ++++++
student/ros2/src/restaurant_delivery_student/planning.py        | 396 ++++++
student/ros2/src/restaurant_delivery_student/sensing.py         | 271 +++++
student/ros2/src/restaurant_delivery_student/test/module_selftest.py | 272 +++
7 files changed, 2083 insertions(+), 50 deletions(-)
```

对应本快照 `07_patch/b_line_code.diff`（220KB 补丁）。

### 四模块实现要点

- `sensing.py`：检测图片/内参/激光缺失或过期 → `Percept.ready=False`；显式置 `ready=True` 满足接口契约。
- `localization.py`：首帧视觉标记投票，后续 LiDAR 距离场匹配 + 视觉校验；不用 TF 真值、不用 root 位姿。
- `planning.py`：解析 `prior_map` 的 marker 49 / 0~16 停靠点；corridors 带宽度惩罚搜索 + 动态障碍侧绕；`detail` 保证为 str。
- `control.py`：先转后走，限幅 `MAX_VX=0.1`、`MAX_WZ=0.2`，`|wz|>0.01` 时 `vx=0`，arrived 零速。
- `test/module_selftest.py`：**37/37 通过**。

### motion 层改动（课程授权 `GO2_EDITABLE_LAB=1`）

`analytic.py` 当前取值：`yaw_gain = 0.5`、clip `±0.025`。这是第 6~9 轮试错后的稳定值（不倒地，但也不产生净偏航）。

## 四、核心结论（两周后重做前必读）

### 已证实的根因

**净偏航 ≈ 0 的根因是 `diag trot`（对角小跑）步态在偏航方向上的力矩自我抵消，不是指令振荡，也不是算力不足。**

九轮试验数据一致：

| 版本 | 关键改动 | 结果 |
|---|---|---|
| v3 | 只读观测，wz=1、yaw_gain=0.1 | 纯 wz 累计 1081s 只偏 640.8°，平均 0.0103 rad/s |
| v4 | analytic 差速转向通道 | 无净偏航 |
| v6 | yaw_gain=0.5，clip ±0.08 | 平均偏航速率 0.18439 rad/s，但 101/2199 帧 `fault_latched`，`base_z_min=0.0772` 倒地 |
| v7 | clip ±0.025 | 姿态稳定（`fault_frames=0`，`z_min=0.2851`），但净偏航 1.05°，达成率 52.92% |
| v8 | `TURN_FLIP_HOLD_TICKS=12` 方向锁 | 符号翻转 108 次，net_yaw -0.01° |
| v9 | `TURN_PULSE_TICKS=3` 脉冲转向 | 脉冲把姿态做到最好（`z_min=0.2868`、无低 z 帧），净偏航仍 0.18° |

### 已证伪路径（两周后不要再走一遍）

1. 调 `yaw_gain`（0.1 / 0.5 / 1.2 都试过；1.2 直接倒地，位移 0.0562m 超出 kp=80/kd=3 跟踪包络）
2. 差速转向通道（`analytic.py` 源码注释里课程作者已记录 v4 证伪）
3. 方向锁（`TURN_FLIP_HOLD_TICKS`）
4. 脉冲转向（`TURN_PULSE_TICKS`）
5. 摩擦假设：足端 `friction="0.4 0.02 0.01"`、`condim="6"`、`priority="1"`，实际 μ=0.4，手算不是主因
6. 姿态估计噪声：yaw 帧间抖动中位 0.126°、P90 0.611°，不是噪声源

### 营业倍速不能解决仿真慢

营业倍速唯一落点是 `Time.timeScale`（`RestaurantSpeedControls.cs`、`SpeedControl.cs`、`RestaurantSimulator.cs`），只加速 Unity 业务层，不影响 MuJoCo 物理。

MuJoCo 由 motion 容器自主驱动（`motion/node.py` 用 `time.monotonic()` + `accumulator` + `create_timer(0.002, STEADY_TIME)`），1 物理秒 = 1 墙钟秒，只可能落后，不可能超实时。调高营业倍速只会让订单堆积、`leg_timeout` 与碰撞概率上升。

## 五、下一步方向（两周后的正确路）

1. **换步态或策略迁移**：这是唯一未证伪的方向。任务书 3.2 与评分指南都硬性要求「在 NVIDIA Isaac Sim 中训练机器狗步态策略，导出并部署到运动后端，训练后的实测速度须高于 0.10 m/s」，0 分条款明确列出「B 未在 Isaac Sim 训练提速步态」。
2. **待向教师确认的缺口**：任务书要求「迁移至运动容器」，但仓库中 `policy_numpy` / `policy.onnx` / `policy_meta` 只命中 `gait/README.md` 与 `gait/train_go2_live.py`；`motion/` 下**没有**加载 `.npz` 策略的代码路径与部署脚本。`gait/README.md` 只说「课程负责人装入教师 ROS2 服务」。学生侧迁移路径需教师明确。
3. **文档事实**：全部任务书/实验手册/评分指南中 `controller` / `analytic` / `解析式` 出现 **0 次**，即不强制策略网络、也未禁止解析式控制器。`PROTOCOL.md L57-L62` 明确 `GO2_EDITABLE_LAB=1` 允许学生 lab 使用 edited controller 与 Go2 MJCF，只要物理门通过。

## 六、目录结构

```
README.md                 本文件
01_src/                   四模块源码 + 自测脚本（test/ 下含 4 个测试文件）
02_motion/                analytic.py（当前版）+ go2.json + motion/README.md
03_evidence/              evidence 的 B / _index / _ai / _templates 子目录
04_docs/                  B 线全部实验报告（md）、试验记录 docx、Unity 截图
05_data/                  帧级观测数据 jsonl（mission v2/v3/v4、yaw_gateway、retest）
06_env/                   docker-compose 配置
07_patch/                 b_line_code.diff（相对 main 的完整代码补丁）+ diff_stat.txt
```

## 七、重做时的环境恢复步骤

1. 关闭 Unity，**不要**同时开 VirtualBox（历史教训：Unity + MuJoCo + 五容器 + VM 同时跑曾导致内存耗尽卡死）。
2. 启动 Docker Desktop，`docker compose build motion` 重建镜像（`analytic.py` 改动需重建才生效）。
3. 启动 Unity 工程 `HBUT-RESTAURANT`，场景 `Restaurant-Operations`，先 Play，**运行中**再切 ROS2 模式（Play 期间改脚本会造成域重载）。
4. 端口：18140 数据服务 + Dashboard、18150 运营后台、18190 运营 Dashboard、12100 ROS-TCP、`ROS_DOMAIN_ID=45`。
5. 自测：`python module_selftest.py`，应 37/37 通过。
6. 跑闭环前先确认 `/go2/simulation/command` 的 SessionGate：不能直接发 sequence=1，必须走 `/go2/training/cmd_vel` 让 gateway 生成 sequence/request_id。
7. 自动派单在运行态关不掉（UI 无开关、TeacherDemoMode 硬编码 false、dashboard 18190 只读），唯一相关通道是 `/go2/training/navigation/cancel`，只能取消单个 request_id。

## 八、关键阈值备忘

- 验收：Unity 到达判定水平距离 ≤ 0.85m；零碰撞 = 无 collision 事件；`completed` 由注册状态机产生。
- 接口周期 `tick_period_s = 0.1`；限位 `vx ∈ [0, 0.1]`、`wz ∈ [-0.2, 0.2]`。
- `delivery.yaml`：`tick_period_s=0.1`、`leg_timeout_s=240.0`、`mission_timeout_s=700.0`（均为挂钟时间，不要等比缩放）。
- 历史失败特征：`pickup` 成功（`arrival_distance_m=0.015`、`collision_frames=0`），`delivery` 约 243s 超时，`marker_id=2`。

---

快照生成时间：2026-12-08
基线：edam main @ bf0b23d
