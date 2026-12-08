# B线 MuJoCo 运动配置只读核查（go2.json / analytic.py / qualification）

核查时间：2026-12-06　方式：只读，未修改任何文件

## 1. 路径与归属

| 项目 | 值 |
|---|---|
| 宿主机源文件 | C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\TeachingKit\student\ros2\motion\config\go2.json（382 B） |
| 容器内路径 | /opt/motion/config/go2.json |
| 进容器方式 | Dockerfile 中 COPY config ./config（镜像层覆盖，非 bind mount） |
| 容器挂载 | 仅 lidar.json 只读挂载；config 目录无宿主机挂载 |
| 构建上下文 | compose.yaml: motion 服务 build.context = ./motion |
| 镜像 | hbut-ros2-motion:student-v1，构建于 2026-11-28T18:07:44-08:00，label org.edam.student-tree=487a5c48fe699dfff25ca356b82bd4162cf194a9 |

结论：属于课程提供的运动仿真配置，且被课程明确定义为学生可编辑范围。README 标题为 "Editable Go2 motion support"，正文写明 "Read or change them locally"、"The source and checks are all editable in your own lab"；compose 与 Dockerfile 均设置 GO2_EDITABLE_LAB=1。

生效方式：改宿主机文件后必须 docker compose build motion 再 docker compose up -d，容器运行时不读取宿主机 config（无挂载），不重建则改动不生效。

## 2. 当前参数全量

go2.json（12 个键，全部）：

| 键 | 值 | 实际消费位置 |
|---|---|---|
| controller | experimental_analytic_go2_ik_pd | 被 analytic.py 的 config 同名字段覆盖（值相同） |
| physics_dt | 0.002 | physics.reset 建模型步长 |
| effort_limit | 23.5 | physics.step 关节力矩裁剪 ±23.5 N·m |
| velocity_limit | 30.0 | 关节速度上限，达到后该关节力矩置 0 |
| settle_seconds | 2.0 | 起步静置时长；standing 判定需稳定 ≥2.0 s |
| command_timeout_seconds | 0.5 | SessionGate 命令超时 |
| min_base_height | 0.28 | 站立高度下限 |
| max_base_height | 0.5 | 站立高度上限 |
| controller_qualified | true | 启动时由 verified_qualification 复核后覆盖 |
| command_limits | [0.1, 0, 0.2] | SessionGate 最大 vx/vy/wz |
| allow_combined_motion | false | 禁止平移+转向同发 |
| allow_reverse | false | 禁止倒行 |

步态参数不在 go2.json 中，硬编码于 motion/analytic.py（AnalyticController.__init__）：

| 参数 | 值 | 说明 |
|---|---|---|
| height | 0.30 | 站立髋高 |
| period | 1.2 s | 步态周期 |
| duty | 0.80 | 支撑相占比，摆动相仅 0.24 s |
| lift | 0.04 m | 抬腿高度 |
| kp | 80 | 关节位置增益 |
| kd | 3 | 关节阻尼增益 |
| action_scale | 1 | 目标缩放 |
| control_decimation | 5 | 每 5 个物理步更新一次目标（10 ms） |
| stride 上限 | ±0.16 m | stride = velocity*period*duty，再 clip |
| placement 上限 | ±0.04 m | 速度误差补偿 |
| l1 / l2 | 0.213 m | 大腿/小腿长度 |
| 髋侧偏 | ±0.0955 m | IK 髋关节横向偏置 |

派生量：vx=0.1 时需 stride=0.096 m（占上限 60%）；wz=0.2 时侧向 stride 需求 0.192 m，已被 clip 至 0.16（饱和，约损失 17%）。

## 3. profile / 预设档位

不存在。config 目录仅 go2.json 与 analytic_qualification.json 两个文件；全项目检索 profile/lite/standard/preset 只命中 LiDAR profile（lidar_profile_path、profile_id），与运动参数无关。go2.json 是唯一档位，无 lite/standard/qualified 切换机制，也就没有"更优档位可直接切"。

## 4. qualification 的 turn 验证条件与一致性

原始条件（scripts/analytic_motion.py，phase='turn'，duration=10 s，desired=[0,0,0.2*turn_sign]）：

| 检查项 | 原始判据 |
|---|---|
| turn_motion | turn_sign * yaw_change > 0.2 rad（10 s 累计转角） |
| yaw_velocity_tracking | 0.15 ≤ steady_wz ≤ 0.25 |
| pure_yaw_translation_under_10cm | hypot(dx,dy) ≤ 0.1 m |
| forward_motion | dx > 0.2 m |
| forward_velocity_tracking | 0.075 ≤ steady_vx ≤ 0.125 |
| stand_balanced | standing_fraction == 1 |
| physical_standing_during_motion | standing_fraction > 0.95 |
| stop_drift_under_3cm | 停止后位移 ≤ 0.03 m |
| normal_height | 0.28 ≤ height ≤ 0.5 |
| foot_only | nonfoot_max == 0 |
| no_fault / no_external_forces | 无故障、无外力 |

negative-turn 用 turn_sign=-1 复跑，qualify_analytic.py 要求其结果与 turn_check 同号判定（>=0 即不通过）。

一致性核对（sha256 逐项比对，全部一致）：

| 文件 | 记录值 vs 实际 |
|---|---|
| config/go2.json | ec37ed6b59cce157a03ccb61f77d8fdd93b46488e7df36ae7e063d0e4d1ca75b 一致 |
| motion/analytic.py | 5d83ab6affdb95847b97543c108295ae349726c92cb5a0d276a041a97af4d5fa 一致 |
| motion/physics.py | 07253266c0da744e9b3eb51a6a9bed5b49a9b1800bfad0e819f4d6e9b4a792b7 一致 |
| motion/node.py | 908aa742199bbcfdd3c151cf54bec76cecf5e9a5f088b1528a6a84f202f7f34e 一致 |

qualification.py 的 verified_qualification 在每次启动时重算 12 个 RUNTIME_FILES 的哈希，并与记录比对 schema_version=2、qualified=true、controller 名一致、7 项 validation 的 check 名与顺序一致且 passed 且证据哈希为 32 字节。当前运行状态 controller_qualified=true，说明运行时复核通过，当前部署与验证时的参数完全相同。

重要限制：判据本身宽松。yaw_velocity_tracking 只要求稳态 wz 落在 0.15~0.25（上限为防超调，不要求必须达到 0.2），turn_motion 只要求 10 s 内累计转 0.2 rad（等效平均约 0.02 rad/s）。因此"qualified=true"不代表转向效率达标，实测 0.0103 rad/s 的平均转向速率与此判据下限同量级。原始 evidence 目录（evidence/qualification-20261110-legacy-removal-r2/）未随课程导出，无法读取原始数值，只能以脚本判据为准。

## 5. 版本 / 来源标记

- README 标题与首段：Editable Go2 motion support；明确源码、配置、构建配方均可本地读改，改后重建 motion。
- 改动的副作用：README 明示 "Source changes can make the shipped gait qualification stale; this is displayed for reference and does not block the editable student lab"。实测机制：改动任一 RUNTIME_FILES（含 config/go2.json）会使 verified_qualification 返回 False，controller_qualified 变 false；但 editable_lab=1 时 control_ready 仍为 true，不会阻塞指令接收。
- Dockerfile 首行注："Editable MuJoCo support for the student lab."
- go2.json 内无注释、无版本字段（JSON 不支持注释）。
- qualification 记录：schema_version=2，证据目录名 qualification-20261110-legacy-removal-r2。
- 资产来源：assets.core.manifest.json + THIRD_PARTY.md 记录 Unitree MJCF 取自 unitreerobotics/unitree_mujoco commit 1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d，BSD-3-Clause；控制器为项目自研 analytic IK/PD，无预训练权重。

## 6. 可改性结论

go2.json 与 analytic.py 均可改，属课程授权的学生实验范围，但两点必须注意：config 无挂载，改动需重建镜像才生效；改后会丢失 controller_qualified 标记（不阻塞运行，但 qualification 证据失效，需自行用 scripts/qualify_analytic.py 重跑）。
