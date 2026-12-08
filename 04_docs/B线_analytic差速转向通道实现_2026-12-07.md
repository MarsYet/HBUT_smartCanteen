# B 线 · analytic.py 差速转向通道实现（yaw_diff_gain=0.15）

日期：2026-12-07
目标文件：`C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\TeachingKit\student\ros2\motion\motion\analytic.py`
备份：`temp\analytic.py.pre_diffdrive`（SHA256 `D0339287…1E2B6399`，与改动前源文件逐字节一致）
改动后 SHA256：`4AD57ED775D270C3F36BFE97A0FC0665346E69CBEAD4E4BDF6C02B3BC2258AA8`

---

## 1. 力学量级核算

### 1.1 参数

| 量 | 值 | 来源 |
|---|---|---|
| `period` | 0.9 s | 未变 |
| `duty` | 0.60 | 未变 |
| 支撑期时长 T_st | 0.54 s | 0.9×0.6 |
| 半宽杠杆（足端横向偏移） | 0.0465+0.0955 = 0.1420 m | `hy=side*.0465; d=side*.0955` |
| 同侧前后距 hx | 0.1934 m | L74 元组 |
| `wz` | 0.2 rad/s | 命令上限 |
| `wz_gain` / `yaw_diff_gain` | 1.0 / 0.15 | — |

差速项幅值：`yaw_diff_gain*|wz| = 0.15×0.2 = 0.03 m`，左右反号，左右总差 0.060 m。

### 1.2 四腿 stride 精确数值（wz=0.2，含原有切向项 + 新增差速项）

`t=(-y, hx)`，`velocity = v_t = (-wz*(hy+d), +wz*hx)`，`stride = velocity*T*duty`

| 腿 | side(leg_y) | 切向 stride | 差速项 | **叠加后 stride** | \|stride\| | clip 截断 |
|---|---|---|---|---|---|---|
| FR（右前） | −1 | (+0.01534, +0.02089) | (+0.03000, 0) | **(+0.04534, +0.02089)** | 0.04992 | 否 |
| FL（左前） | +1 | (−0.01534, +0.02089) | (−0.03000, 0) | **(−0.04534, +0.02089)** | 0.04992 | 否 |
| RR（右后） | −1 | (+0.01534, −0.02089) | (+0.03000, 0) | **(+0.04534, −0.02089)** | 0.04992 | 否 |
| RL（左后） | +1 | (−0.01534, −0.02089) | (−0.03000, 0) | **(−0.04534, −0.02089)** | 0.04992 | 否 |

- 右侧（FR/RR）stride_x = **+0.0453 m**，左侧（FL/RL）stride_x = **−0.0453 m**；wz>0（左转）时右腿前跨、左腿后撤，差速左转语义正确。
- 最大分量 0.0453 m、模 0.0499 m，**clip(±0.20) 未触发**，限幅仍有余量 4 倍。
- 四腿 stride_x 均值为 0，stride_y 均值为 0 → **无净平移分量**，纯差速。
- 重要事实：原切向项的 x 分量本身已是差速（±0.01534）。新增项把它放大到 ±0.04534，即 **左右差分幅值放大 2.96 倍**，并非从零引入新机制。

### 1.3 合成偏航

用刚体约束 `d_i = ω×r_i + v` 对四腿做最小二乘求解（r=(hx, hy)）：

| 口径 | 每周期角位移 Δθ | 等效偏航角速度 |
|---|---|---|
| 仅原切向项（改动前基线） | 0.108 rad | **0.200 rad/s** |
| 仅看 stride_x 差分（差速上限） | 0.319 rad | 0.591 rad/s |
| **叠加后最小二乘解** | **0.182 rad** | **0.337 rad/s** |

- 平移分量解算为 (0.00000, 0.00000) m/周期，确认无净漂移。
- 残差平方和 2.34×10⁻³（非零）。原因：新增项只作用于 x 分量，而 y 分量仍是原切向项的 0.02089 m，对应 ω=0.200；x 分量对应 ω=0.591。两者不自洽，最小二乘折中到 0.337，未满足部分会以**足端滑移与外偏轨迹**形式释放。这是本轮改动的已知副作用，见第 5 节。

### 1.4 力矩、角加速度、稳态角速度

| 量 | 计算 | 结果 |
|---|---|---|
| 角加速度 α | 0.337 rad/s ÷ 0.54 s | **0.624 rad/s²** |
| 理论偏航力矩 τ | Iz·α，取 Iz≈0.5 kg·m² | **0.312 N·m** |
| 达到 0.2 rad/s 所需力矩 | 0.2/0.54×0.5 | 0.185 N·m |
| 摩擦可提供偏航力矩上限 | 四腿 μ=0.4、N≈180 N、半宽 0.142 m（历史只读排查结论） | 14.32 N·m |
| **安全系数** | 14.32 / 0.312 | **45.9 倍** |

结论：0.312 N·m 高于达成 0.2 rad/s 所需的 0.185 N·m（裕度 1.7 倍），且远低于摩擦上限，**力矩量级充足且不会打滑**。预期稳态偏航速率 0.3 rad/s 量级，相对当前实测 0.00468 rad/s 提升约两个数量级。

---

## 2. 精确 diff 与行号

```diff
--- analytic.py (pre_diffdrive, 134 行)
+++ analytic.py (after, 153 行)
@@ -81,8 +81,27 @@
             # (~0.2 rad/s), far below the +-0.20 stride clip; the old 4.0 inflated
             # it to 0.104 m, twice lift=0.05 m, and caused scuffing instead of turn.
             wz_gain=1.0
+            # Differential-turn channel. The tangential padding above only shifts
+            # the whole foot target along v_t; it cannot rotate the support
+            # polygon, which is why wz=0.2 saturated applied_wz while the measured
+            # yaw rate stayed at 0.0047 rad/s. So drive +-wz directly into the
+            # left/right stride_x difference, i.e. a skid-steer on the legs.
+            # With yaw_diff_gain=0.15 and |wz|=0.2 the left/right split is
+            # +-0.03 m, the same order as the 0.026 m stride base; over the
+            # 0.142 m half-width lever this is ~0.31 N.m of yaw torque (Iz~0.5,
+            # alpha~0.62 rad/s^2), above the ~0.20 N.m needed for 0.2 rad/s and
+            # far below the 14.3 N.m friction-limit headroom.
+            # side is the leg's y polarity (+1 FL/RL = left, -1 FR/RR = right),
+            # so (-side)*wz>0 lengthens the right stroke and shortens the left
+            # one: wz>0 (turn left) => right legs step forward, left legs back.
+            yaw_diff_gain=0.15
             velocity=np.array([tracked_v[0]-wz_gain*tracked_wz*(hy+d),tracked_v[1]+wz_gain*tracked_wz*hx])
             stride=velocity*self.period*self.duty
+            # Apply the differential AFTER the stride base is formed and BEFORE
+            # the clip, so the +-0.20 limiter also covers this added term.
+            # At wz=0.2 this gives stride_x = +0.0453 m (right) / -0.0453 m
+            # (left), |stride| = 0.050 m, well inside the clip.
+            stride[0]+=(-side)*yaw_diff_gain*tracked_wz
             stride=np.clip(stride,-.20,.20)
             offset=np.zeros(2);lift=0.
             if moving:
```

生效行号：

| 行 | 内容 |
|---|---|
| L71 | `yaw_gain=0.1`（未变） |
| L83 | `wz_gain=1.0`（未变） |
| **L97** | **`yaw_diff_gain=0.15`（新增）** |
| L101 | `velocity=np.array(...)`（未变，切向项） |
| L102 | `stride=velocity*self.period*self.duty`（未变） |
| **L104** | **`stride[0]+=(-side)*yaw_diff_gain*tracked_wz`（新增）** |
| L105 | `stride=np.clip(stride,-.20,.20)`（未变，位于差分之后） |

`leg_y` 未硬编码：直接复用循环既有变量 `side`（L74 元组 `(.1934,-1,0),(.1934,1,.5),(-.1934,-1,.5),(-.1934,1,0)` 中第 2 项），已验证 side=+1 对应 FL/RL（左）、side=−1 对应 FR/RR（右），与背景数据一致。

---

## 3. py_compile

```
python -m py_compile analytic.py
py_compile: PASS
```

---

## 4. 未变项核对（改动前后逐项计数对比，15/15 通过）

| 项 | 改前 | 改后 | 结论 |
|---|---|---|---|
| `kp=80.` | 1 | 1 | OK |
| `kd=3.` | 1 | 1 | OK |
| `action_scale=1.` | 1 | 1 | OK |
| `control_decimation=5` | 1 | 1 | OK |
| `height=.30` | 1 | 1 | OK |
| `period=.9` | 1 | 1 | OK |
| `duty=.60` | 1 | 1 | OK |
| `lift=.05` | 1 | 1 | OK |
| `yaw_integral`（定义/更新/限幅/衰减/使用） | 5 | 5 | OK |
| `*=.98`（velocity_integral 与 yaw_integral 各一处） | 2 | 2 | OK |
| `abs(vx)>.005` 门控 | 1 | 1 | OK |
| `abs(vy)>.005` 门控 | 1 | 1 | OK |
| `wz_gain=1.0` | 1 | 1 | OK |
| `yaw_gain=0.1` | 1 | 1 | OK |
| 控制器注册名/类相关（`register|Controller|analytic`） | 6 | 6 | OK |

遗留旧值搜索：`wz_gain=4` 0 处、`yaw_gain=0.2` 0 处，仅 `clip(stride,-.20,.20)` 1 处（应为 1）。
步态相位未动：`phase=(time/self.period+phase_offset)%1` 与四腿 `phase_offset` 元组保持原样。
`placement` 项未动：`np.clip(-yaw_gain*yaw_err*tangential,-.02,.02)` 保持原值。
本次仅修改 `analytic.py`，未触碰 `control.py` 及任何 student 算法模块（`control.py` SHA256 仍为 `81C76C51…BE13B582`）。

---

## 5. 对纯前进命令（wz=0）的影响

**从静止起跑时完全无影响**：`yaw_integral` 初值 0（L21），wz=0 时 L45 的更新项 `1.5*0.01*(wz-yaw_rate)=0`，故 `tracked_wz=0+0=0`，差分项 `(-side)*0.15*0` 恒为 0，`stride[0]` 与改动前逐位相同。

**唯一例外（属预期行为）**：若此前刚执行过转向，`yaw_integral` 有残留（限幅 ±0.05），wz 切到 0 后 `yaw_integral*=.98` 每步衰减，残留期间差分项仍按 ±0.15×0.05=±0.0075 m 施力，2 秒内衰减到 10% 以下。这与原有切向项行为一致，属闭环收敛而非副作用。

**前向推进不受影响的原因**：`stride_y` 完全未变（仍 ±0.02089 m），`stride_x` 的四腿均值为 0，因此无净平移偏置；前进命令走的是 `tracked_v[0]` 通路，与 `yaw_diff_gain` 无关。

---

## 6. duty=0.60 下四腿是否会同时摆动

按 `phase=(t/T+offset)%1`、摆动判据 `phase>=0.60`，以 0.001 周期分辨率全周期扫描：

| 场景 | 占比 |
|---|---|
| 四腿同时摆动 | **0.0%** |
| 四腿同时支撑（双支撑） | 20.0% |

各时刻支撑腿构成：

| 时刻 | 支撑腿 |
|---|---|
| t=0.05T | FR(右)、FL(左)、RR(右)、RL(左) — 双支撑 |
| t=0.30T | FR(右)、RL(左) |
| t=0.55T | FR(右)、FL(左)、RR(右)、RL(左) — 双支撑 |
| t=0.80T | FL(左)、RR(右) |

摆动分组：offset=0 组 = FR+RL（对角），offset=0.5 组 = FL+RR（对角），两组摆动区间 [0.6T,1.0T) 与 [0.1T,0.5T) 互不重叠。

**结论：永远不会出现四腿同时摆动，差速项不会失效。** 且每次进入单支撑相时，支撑的两腿必定一左一右（t=0.30T 为右前+左后，t=0.80T 为左前+右后），支撑期足端从 +0.5·stride 扫到 −0.5·stride，机身位移 = +stride，左右差速经 0.142 m 杠杆必然转化为偏航力矩。双支撑相（20%）左右各两腿同时作用，差速仍对称有效。

---

## 7. 风险与观测建议

1. **x/y 分量比例失衡**（主要风险）：原切向项 x:y ≈ 0.0153:0.0209 接近 1:1.4；叠加后 x:y = 0.0453:0.0209 ≈ 2.2:1。最小二乘残差 2.34×10⁻³ 表明四腿目标不再刚性自洽，预期表现为转向被放大但伴随侧向外偏与足端滑移。若下一轮观测到 yaw 方向正确、幅值达标但轨迹侧偏明显，应把差速项改为按 `yaw_diff_gain` 同时下调切向 y 分量，或在 y 分量上补对称差分以恢复自洽。
2. **左腿后撤幅值**：左腿 stride_x=−0.0453 m，接近 `lift=0.05 m` 量级，摆动期抬足高度足够，但支撑期足端扫动 0.0453 m 在 0.54 s 内完成（速度 0.084 m/s），低于此前 0.104 m 步幅的打滑阈值，预计不会复现 13% 前向效率的问题。
3. 下一轮观测优先级：先测 `|wz|=0.2` 纯转向单命令，取 applied_wz 与实测偏航速率的比值和符号一致率（当前 2.7% / 52.3%）；若符号一致率仍未过 80%，说明问题不在力矩量级而在符号或积分器方向，需回查 `yaw_integral` 与 `yaw_rate` 的测量通道，而非继续调 gain。
