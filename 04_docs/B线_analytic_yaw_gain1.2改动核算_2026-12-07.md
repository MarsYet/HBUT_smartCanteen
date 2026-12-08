# B 线 analytic.py `yaw_gain` 0.5 → 1.2 改动核算

- 日期：2026-12-07（B 线第二天）
- 对象：`C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\TeachingKit\student\ros2\motion\motion\analytic.py`
- 备份：`temp\analytic.py.pre_gain12`

## 1. 改动摘要

单参数提升：`yaw_gain` 由 `0.5` 提到 `1.2`（×2.40，相对最初 0.1 为 ×12）。同步把紧邻的 4 行注释中的数值改成新工作点。`np.clip(...,-.08,.08)` 限幅与其余逻辑全部未动。

| 项 | 改前 | 改后 |
|---|---|---|
| `yaw_gain` | 0.5 | 1.2 |
| placement 限幅 | `np.clip(...,-.08,.08)` | 同左（未变） |
| 总行数 | 149 | 149 |
| 字节数 | 8954 | 8964 |
| 行尾 | CRLF 148 / loneLF 0 | CRLF 148 / loneLF 0 |

- 改前 SHA256（= 备份）：`1C27183A147F29F744AC51EB4CDCA9CF45BBE74EA368C9DBF5C4560073768E38`
- 改后 SHA256：`049707A07D223A5C65AE20CC962577799C95C9CB6562D82C7FEB4C093909C663`

## 2. 精确行号

| 行号 | 内容 |
|---|---|
| L78 | `yaw_gain=1.2` |
| L90 | `wz_gain=1.0` |
| L116 | `tangential=np.array([-(hy+d),hx])` |
| L124 | `placement=placement+np.clip(-yaw_gain*yaw_err*tangential,-.08,.08)` |

行号与改前完全一致（注释行数保持 4 行，未引起位移）。

## 3. diff

```diff
@@ -72,9 +72,9 @@
         # always one left + one right, so their opposite strides cancel under the
         # rigid-body constraint. The placement loop is therefore the last untested
-        # lever, and its amplitude was the only thing never raised. At 0.5 the
-        # shift becomes 0.0234 m (5x the old value) giving 0.18~0.31 rad/s of
-        # equivalent yaw and 0.17~0.28 N.m of torque, reaching the 0.185 N.m
-        # needed for 0.2 rad/s. Reaching a true 0.08 m shift would need 1.71.
-        yaw_gain=0.5
+        # lever, and its amplitude was the only thing never raised. At 1.2 the
+        # shift becomes 0.0562 m (2.4x the 0.5 run) giving 0.43~0.74 rad/s of
+        # equivalent yaw and 0.41~0.67 N.m of torque, well past the 0.185 N.m for
+        # 0.2 rad/s. The clip stays idle until yaw_err~0.34, binds at yaw_err=0.5.
+        yaw_gain=1.2
         targets=[]
```

## 4. 偏移量核算

几何底座：`tangential=[-(hy+d), hx] = [-0.1420, 0.1934]`，模长 `|t| = 0.2399 m`；机身半宽 0.1420 m，`|t|/半宽 = 1.690`。

| yaw_gain | yaw_err | 系数 | 偏移向量 (m) | 向量模 (m) | 单分量最大 (m) | 是否触发 ±0.08 | 限幅后模 / 最大分量 |
|---|---|---|---|---|---|---|---|
| 0.5 | 0.195 | 0.0975 | `[-0.01385, 0.01886]` | 0.02339 | 0.01886 | 未触发 | 0.02339 / 0.01886 |
| 0.5 | 0.500 | 0.2500 | `[-0.03550, 0.04835]` | 0.05998 | 0.04835 | 未触发 | 0.05998 / 0.04835 |
| **1.2** | **0.195** | **0.2340** | `[-0.03323, 0.04526]` | **0.05614** | **0.04526** | **未触发** | 0.05614 / 0.04526 |
| **1.2** | **0.500** | **0.6000** | `[-0.08520, 0.11604]` | **0.14396** | **0.11604** | **触发（两分量均超 0.08）** | 0.11314 / 0.08000 |

- 触发阈：`yaw_gain=1.2` 时 `yaw_err` 超过 **0.3447** 即开始限幅（首触分量是 0.1934 那个）；`yaw_gain=0.5` 时阈值为 0.8273，实际永远碰不到。
- 几何占比：`0.05616 / 0.1420 = 39.5%` 半宽，与预估的 40% 一致。
- 力矩/等效偏航（沿用上一轮等比缩放口径）：相对 0.5 放大 2.4 倍 → 半宽口径 τ `0.2826→0.6782 N·m`（0.185 需求的 3.67×），`|r|` 口径 τ `0.1673→0.4015 N·m`（2.17×）；等效 ω `0.3052→0.7325` 与 `0.1806→0.4334 rad/s`。
- 线性外推：`yaw_gain=0.5` 实测偏航 0.023 rad/s → 1.2 时约 **0.055 rad/s**，为验收线 0.02 rad/s 的 2.8 倍。

## 5. py_compile

`python -m py_compile analytic.py` → **returncode=0，stderr 空，PASS**。

## 6. 未变项确认（15/15 全通过）

| 项 | 计数 | 期望 | 结果 |
|---|---|---|---|
| `wz_gain=1.0` | 1 | 1 | OK |
| `stride=np.clip(stride,-.20,.20)` | 1 | 1 | OK |
| `kp=80.` | 1 | 1 | OK |
| `kd=3.` | 1 | 1 | OK |
| `action_scale=1.` | 1 | 1 | OK |
| `control_decimation=5` | 1 | 1 | OK |
| `height=.30` | 1 | 1 | OK |
| `period=.9` | 1 | 1 | OK |
| `duty=.60` | 1 | 1 | OK |
| `lift=.05` | 1 | 1 | OK |
| 步态相位 `(.1934,-1,0),(.1934,1,.5),(-.1934,-1,.5),(-.1934,1,0)` | 1 | 1 | OK |
| `yaw_integral`（含 L45 `np.clip(...,-.05,.05)`） | 5 | — | OK |
| `*=.98`（L49 velocity、L50 yaw） | 2 | 2 | OK |
| `abs(vx)>.005` 门控 | 1 | 1 | OK |
| `abs(vy)>.005` 门控 | 1 | 1 | OK |

控制器注册名仍是 `controller='experimental_analytic_go2_ik_pd'`（L23），未变。

## 7. 差速残留计数

| 关键词 | 计数 |
|---|---|
| `yaw_diff_gain` | **0** |
| `stride[0]+=(-side)` | **0** |
| `stride[0]+=` | **0** |
| `yaw_diff` | **0** |

v4 差速通道确认彻底不存在。

## 8. 只改了 analytic.py

`control.py`（`...\ros2\src\restaurant_delivery_student\restaurant_delivery_student\control.py`）SHA256 = `81C76C51FCB09AF02EFDB2BD5B388ED258A6711A825D51E29D152844BE13B582`，与基线一致，未被触碰。

## 9. 遗留提示

1. **L122 注释未同步**：该行仍写 "above yaw_gain~1.7; at the current 0.5 it acts as a safety ceiling on the 0.0234 m operating point"。改后 0.5 应变 1.2、0.0234 应变 0.0562、1.7 换成 0.3447 的 yaw_err 阈值。按"其余一律不动"约束本轮未改，如需一致性请单独授权。
2. **打满边界**：`wz` 上限 0.2 且 `yaw_rate` 反向时，`yaw_err` 可逼近 0.4，L78 的新工作点会进入限幅区（>0.3447），此时 placement 被逐分量压到 0.08，等效偏移从 0.144 降到 0.113 m。这是纯保护行为，不会放大几何风险，但意味着超阈区间的响应是非线性的。
3. 本轮未做仿真/实机运行，验收判据（符号一致率 >80%、实测偏航速率 ≥0.02 rad/s、配送闭环 completed）仍待下一轮 gateway 纯转向重测给出。
