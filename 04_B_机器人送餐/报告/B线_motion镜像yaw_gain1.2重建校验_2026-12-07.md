# B线 motion 镜像 yaw_gain=1.2 重建与校验

- 时间：2026-12-07 17:37~17:40
- 工作目录：`C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\TeachingKit\student\ros2`
- 变更意图：将切向落足偏航通道的 yaw_gain 由 0.1 提升至 1.2，切向 clip 由 ±0.02 m 放到 ±0.08 m，撤销上一版 stride 差速项

## 一、镜像
| 项 | 值 |
|---|---|
| 构建前 student-v1 | `4250f2d4bd93` |
| 构建后 student-v1 | `1bf0b1843b6c` |
| 创建时间 | 2026-12-07 17:37:42 +0800 CST |
| 大小 | 2.86GB |
| 旧 ID `4250f2d4bd93` | 已不存在（确认被替换） |
| 回退镜像 student-v1-prev | `810f7d85c9f4`（未变动） |
| 构建命令 | `docker compose build --progress=plain motion`，EXIT=0，日志 50 行，`Image hbut-ros2-motion:student-v1 Built` |
| pip 超时 | 未触发（无 ReadTimeout / Retrying） |

## 二、容器
- `docker compose up -d motion` 仅输出 `Container hbut-student-motion Recreate`，其余四容器未动
- hbut-student-motion Image=`sha256:1bf0b1843b6c…`, StartedAt=`2026-12-07T09:38:16Z`
- 五容器全部 Up：bridge（9h）、dashboard（9h）、gateway（9h）、node（8h）、motion（约 1 分钟）

## 三、SHA256 一致性
| | SHA256 |
|---|---|
| 宿主机 `motion\motion\analytic.py`（8964 字节，17:22:59） | `049707A07D223A5C65AE20CC962577799C95C9CB6562D82C7FEB4C093909C663` |
| 容器内 `/opt/motion/motion/analytic.py` | `049707a07d223a5c65ae20cc962577799c95c9cb6562d82c7feb4c093909c663` |

结论：**MATCH**，且与任务预期 `049707A0…09C663` 一致。

## 四、关键代码校验

正向命中（全部为 1）：
| 校验项 | 结果 |
|---|---|
| `yaw_gain=1.2` | HIT（L78） |
| `np.clip(-yaw_gain*yaw_err*tangential,-.08,.08)` | HIT（L124） |
| `wz_gain=1.0` | HIT（L90） |
| `kp=80.,kd=3.` | HIT（L24） |
| `np.clip(stride,-.20,.20)` | HIT（L93） |

反向检查（全部为 0）：
| 校验项 | 结果 |
|---|---|
| `yaw_diff_gain` | 0（差速项已移除） |
| `stride[0]+=(-side)` | 0（stride 差分已移除） |

相关上下文行：L91 `velocity=np.array([tracked_v[0]-wz_gain*tracked_wz*(hy+d),tracked_v[1]+wz_gain*tracked_wz*hx])`；L115 `yaw_err=float(np.clip(wz-self.yaw_rate,-.5,.5))`；L124 切向偏置叠加于 placement。

备注：L66-67、L122 注释中的数值（0.1、0.5）为历史版本残留，不影响运行逻辑。

## 五、日志
- 共 27 行，`Traceback|Exception|[ERROR]|error:` 命中 **0**
- WARN 25 条，全部为 Unity 未启动时的 `Rejected simulation input: command identity mismatch or disabled`，属预期
- 初始化：`experimental_analytic_go2_ik_pd initialized; waiting for tagged acquire. Simulation topics only.`

## 六、环境
- 端口：`127.0.0.1:12100`、`127.0.0.1:18190` 均 LISTENING
- 可用物理内存：5418.6 MB / 16077.5 MB

## 七、结论
镜像 `1bf0b1843b6c` 已生效，`yaw_gain=1.2` 与切向 clip ±0.08 全部落地，差速项彻底移除；仅 motion 容器重建，五容器运行正常，无错误日志。Unity 当前关闭，需重新启动并完成 tagged acquire 后方可复测偏航。