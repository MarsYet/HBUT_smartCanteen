---
AIGC:
    Label: "1"
    ContentProducer: 001191440300708461136T1XGW3
    ProduceID: 080a5c06cc96251482179d79e2cb80a0_d3aac943f18111f1913e525400dc9a98
    ReservedCode1: WRiEN76541nDZ0/4BvEaNFlG6PJXhIW9+vJxQZ5mDctjrZdYI6UpFWJFWHlfU7ytGCclrLlJKj0noU1iMKlJOXaKY4kG6myluQ0IAbPPnlmEdFr4k27P0fVXS+11BhvCKqvbf2R/Y4fAW/jy2ZpBs7Tup5ER96DF+5p2+849no1HD6QgTTubRWIyvM4=
    ContentPropagator: 001191440300708461136T1XGW3
    PropagateID: 080a5c06cc96251482179d79e2cb80a0_d3aac943f18111f1913e525400dc9a98
    ReservedCode2: WRiEN76541nDZ0/4BvEaNFlG6PJXhIW9+vJxQZ5mDctjrZdYI6UpFWJFWHlfU7ytGCclrLlJKj0noU1iMKlJOXaKY4kG6myluQ0IAbPPnlmEdFr4k27P0fVXS+11BhvCKqvbf2R/Y4fAW/jy2ZpBs7Tup5ER96DF+5p2+849no1HD6QgTTubRWIyvM4=
---

﻿# B 线容器限时重建与启动核查记录

- 时间：2026-12-06 22:10 ~ 22:40
- 工程：C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT
- compose 目录：TeachingKit\student\ros2
- 约束：未启动 Unity、未启动 VirtualBox

## 1. Docker 引擎

| 项 | 结果 |
|---|---|
| 初始状态 | 引擎未运行（npipe 连接失败），Docker Desktop 进程不存在 |
| 处置 | 启动 C:\Program Files\Docker\Docker\Docker Desktop.exe |
| 就绪耗时 | 约 90 s（WSL docker-desktop 发行版由 Stopped → Running） |
| ServerVersion | 29.9.3 |

## 2. 镜像构建

| 项 | 结果 |
|---|---|
| 现行镜像 | hbut-ros2-motion:student-v1，ID 41903a39afd4（构建于约 21:48） |
| 上一版 | hbut-ros2-motion:student-v1-prev，ID 810f7d85c9f4 |
| 容器内 /opt/motion/motion/analytic.py SHA256 | 514c0d9e06a66a7159df47c9af5333a02439d038ad84a790c1ebd9243aba4527（与新文件一致） |
| 本轮再次 build | 12 分钟内未完成，已中止；未覆盖现有镜像 |
| 未完成原因 | 依赖层未命中缓存，pip 需重新下载（--no-cache-dir）；日志显示 mujoco 收集 97 s、numpy 单包 420 s，仍未进入安装阶段 |

结论：新步态参数已存在于现行镜像与运行容器中，构建目标实质达成；本轮未产生新镜像，无需重新 build。

## 3. 容器状态（docker compose up -d --no-build）

| 容器 | 状态 | 端口 |
|---|---|---|
| hbut-student-node | Up | 内部 10000/8088 |
| hbut-student-gateway | Up | 内部 10000/8088 |
| hbut-student-bridge | Up | 127.0.0.1:12100 -> 10000 |
| hbut-student-dashboard | Up | 127.0.0.1:18190 -> 8088 |
| hbut-student-motion | Up（镜像 41903a39afd4，StartedAt 2026-12-06T14:11:14Z） | 内部 10000/8088 |

宿主机监听：12100 LISTEN，18190 LISTEN。

## 4. motion 状态核查

motion 日志：experimental_analytic_go2_ik_pd initialized; waiting for tagged acquire. 无 error / Traceback / fault 记录。

/go2/simulation/motion_status：

| 字段 | 值 |
|---|---|
| physics_engine | mujoco |
| standing | false |
| control_ready | false |
| fault_latched | false |
| error | ""（空） |
| controller | experimental_analytic_go2_ik_pd |
| controller_qualified | false |
| readiness_reason | awaiting_acquire |
| world_bound / dynamic_world_bound | false / false |
| physics_valid / physics_time | false / 0.0 |
| session_id / generation / robot_id | "" / 0 / "" |
| rejected_messages | 0 |

/go2/simulation/render_state：physics_valid=false、enabled=false、command_timed_out=true、applied_velocity_command=[0,0,0]、rejected_messages=0、last_rejection=""。

nonfoot_contacts 与 base_height 属物理运行期字段（physics.py 生成，随 render_state 输出）：因 world_bound=false（Unity 未绑定、未推进物理），本轮无该字段数据，不可得。需 Unity 启动并完成 session/generation tagged acquire 后方可读取。

controller_qualified=false 的直接原因：analytic.py 属 RUNTIME_FILES，参数改动后资质校验失效；GO2_EDITABLE_LAB=1 下不阻塞命令接收。恢复 true 需重跑 scripts/qualify_analytic.py。

## 5. 宿主机资源

| 项 | 值 |
|---|---|
| 物理内存总量 | 16077 MB（约 15.7 GB） |
| 物理内存可用 | 4635 MB（约 4.5 GB，可用率 28.8%） |

## 6. 遗留与下一步

1. 转向验收（wz=±0.2，各 5 s，平均偏航速率 ≥0.1 rad/s、净位移 ≤0.1 m、nonfoot_contacts=0、rejected 增量 ≤10）必须在 Unity 绑定 world 后执行，本轮按约束未启动 Unity，留待下一阶段。
2. 若后续必须重新 build，预计额外耗时 7~12 分钟用于重新下载依赖，建议在 Docker 端开启构建缓存或在 Dockerfile 中改用缓存挂载。
3. 现行镜像已含新参数，不要再次 build 后才 up，否则会重复等待依赖下载。
*（内容由AI生成，仅供参考）*
