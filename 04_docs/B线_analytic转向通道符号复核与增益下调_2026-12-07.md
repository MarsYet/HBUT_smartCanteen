# B线 · analytic.py 转向通道符号复核与增益下调

文件：`C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\TeachingKit\student\ros2\motion\motion\analytic.py`
备份：`temp\analytic.py.pre_signfix`（sha256 `4897A57722B4B4293663BBDAFC0F6C646CBCBA2C15BACD15E667E88AF495F6B3`，7591 B）
改后：134 行，sha256 `D03392878E3ABC13…`，`py_compile` PASS

---

## 一、符号推导复核（核心结论：现有 wz 项已是 +yaw，不应翻转）

### 1. 腿序与几何

`names` 顺序为 FR、FL、RR、RL，与 `phase` 元组顺序一一对应：

| leg | hx | side | 足端名义 y = hy+d | phase_offset |
|---|---|---|---|---|
| FR | +0.1934 | −1 | −0.1420 | 0 |
| FL | +0.1934 | +1 | +0.1420 | 0.5 |
| RR | −0.1934 | −1 | −0.1420 | 0.5 |
| RL | −0.1934 | +1 | +0.1420 | 0 |

`t = (-(hy+d), hx) = (-y, x)`，正是足端位置绕机身原点的 `+ω` 切向 `ẑ×r = (-y, x)`。

### 2. 关键一步：offset 在支撑相的扫动方向是 **−stride**

L90 `offset=stride*(.5-phase/self.duty)`：支撑相 `phase: 0→duty`，系数 `.5→-.5` **单调递减**，
故 offset 扫动量为 `−stride`，机身位移 `= +stride`。（摆动相 L93 `stride*(-.5+blend)` 从 −0.5s 回到 +0.5s，与之自洽。）

这一条与"机身位移等于 offset 扫动的负值"的旧判断相反，是本次符号结论的根因：
`velocity = +wz·t` ⇒ `stride = +wz·t·period·duty` ⇒ 机身位移同向 ⇒ **ω = +wz**。

### 3. 四腿逐条验算（wz=+0.2，wz_gain=1.0，period=0.9，duty=0.6）

| leg | t = (−y, hx) | stride = wz·t·T·duty | 该点应有速度 ω·(−y,x) | 同向 |
|---|---|---|---|---|
| FR | (+0.1420, +0.1934) | (+0.01534, +0.02089) | (+0.0284, +0.0387) | 是 |
| FL | (−0.1420, +0.1934) | (−0.01534, +0.02089) | (−0.0284, +0.0387) | 是 |
| RR | (+0.1420, −0.1934) | (+0.01534, −0.02089) | (+0.0284, −0.0387) | 是 |
| RL | (−0.1420, −0.1934) | (−0.01534, −0.02089) | (−0.0284, −0.0387) | 是 |

对 `d_i = ω ẑ×r_i + v_trans` 做最小二乘：`ω_fit = +0.1080 rad/s`，平移 `(0, 0)`。
`0.1080 / (T·duty = 0.54) = +0.200 rad/s` ⇒ **+yaw（逆时针）**，与命令 `wz=+0.2` 幅值精确一致、方向一致。

### 4. 因此

- 现有 `velocity=np.array([tracked_v[0]-wz_gain*tracked_wz*(hy+d), tracked_v[1]+wz_gain*tracked_wz*hx])`（wz 项 `= +wz·t`）在理想锚定下已合成 **+yaw**，无需翻转。
- 若按原计划翻成 `−wz·t`，上表四行全部反号，合成变为 **−0.2 rad/s（顺时针）**，直接违反"必须为 +yaw（逆时针）"的验收条件。
- 故本次**未执行符号翻转**，`L84` 公式与原文件逐字节一致。

### 5. 历史"实测反号"的更可能解释（超出本轮改动范围，不改代码）

1. 早前拟合脚本求解的是"足端相对机身"的旋转量，其符号与机身偏航天然相反；
2. `node.py` 侧 `rejected_messages` 高达 23057 条、`last_rejection="command identity mismatch or disabled"`，说明实际下发的 wz 与记录值可能并不一致；
3. actuator/关节顺序与 `names`（FR,FL,RR,RL）若存在左右腿错配，典型症状恰为**平动正常、转向反效**。

---

## 二、已落盘改动（仅增益与注释）

### 改动 2｜增益下调

| 位置（改后行号） | 原 | 新 |
|---|---|---|
| L71 `yaw_gain` | 0.2 | **0.1** |
| L83 `wz_gain` | 4.0 | **1.0** |

精确 diff（相对 `pre_signfix`，已核 `velocity` 行未变）：

```diff
@@ L65-71 @@
-        # yaw-rate error. Starts at 0.2 - tangential is unnormalised (|t|~0.24 m), so
-        # yaw_err=0.19 shifts the landing point by ~0.009 m (~11% of stride_y at
-        # wz=0.2, which is 0.084 m); the previous 0.04 gave only ~0.0018 m (~2%) and
-        # was too small to show any measurable effect. Raise stepwise to 0.4~0.8;
-        # the +-0.02 clip below is a hard bound regardless of gain or yaw_err.
-        yaw_gain=0.2
+        # yaw-rate error. The sign review below confirms the loop is already
+        # negative feedback, so 0.1 is enough damping and will not amplify
+        # oscillation: |t|~0.24 m and yaw_err<=0.5 give a 0.012 m shift, still
+        # inside the +-0.02 clip, so the gain is not saturated away. Raising it
+        # back to 0.2 pushes the shift to 0.024 m and just parks on the clip.
+        yaw_gain=0.1
@@ L79-84 @@
-            # Turning channel gets its own gain. At wz=0.2 the unscaled tangential
-            # term yields stride_y~0.021 m; gain 4.0 raises it to ~0.084 m, above
-            # lift=0.05 m. Kinematics unchanged; tunable range 3.0~6.0, and the
-            # +-0.20 stride clip below remains the final guard.
-            wz_gain=4.0
+            # Turning channel is physically normalised, so the ideal gain is 1.0:
+            # with the stance foot anchored, stride=wz*t*period*duty integrates to
+            # exactly the commanded yaw rate. wz=0.2 then gives |stride|=0.026 m
+            # (~0.2 rad/s), far below the +-0.20 stride clip; the old 4.0 inflated
+            # it to 0.104 m, twice lift=0.05 m, and caused scuffing instead of turn.
+            wz_gain=1.0
```

改后 `wz_gain=1.0` 的理论依据：`stride = ω·t·T·duty` 恰为"支撑期内足端需相对机身扫过的量"，增益 1.0 即物理归一化，不再需要经验放大。旧的 4.0 使 `|stride|` 达 0.104 m，两倍于 `lift=0.05 m`，抬脚高度不足必然拖地打滑，这也解释了"命令幅值足够但偏航几乎为零"。

---

## 三、验收项

### 1. 未变项核对（14/14 全部原样，缺失 0）

`kp=80.` / `kd=3.` / `action_scale=1.` / `control_decimation=5` / `height=.30` / `period=.9` / `duty=.60` / `lift=.05` / `stride=np.clip(stride,-.20,.20)` / 相位 `(.1934,-1,0),(.1934,1,.5),(-.1934,-1,.5),(-.1934,1,0)` / `yaw_integral` 限幅 `-.05,.05` / `self.velocity_integral*=.98` / `self.yaw_integral*=.98` / `abs(vx)>.005` 与 `abs(vy)>.005` 门控 / 注册名 `experimental_analytic_go2_ik_pd`。

### 2. clip 是否仍会触发

不会。`|t|=hypot(0.142, 0.1934)=0.2400 m`，`T·duty=0.54 s`：

| wz | wz_gain | \|stride\| | 触发 clip 所需 wz_gain |
|---|---|---|---|
| 0.1 | 1.0 | 0.01296 m | > 15.44 |
| 0.2 | 1.0 | 0.02591 m | > 7.72 |

余量约 7.7 倍，`clip(stride,-.20,.20)` 在本轮参数下永不生效，仅作最后兜底。

### 3. 改动 3｜stationary 判据——跳过

`analytic.py` 中 `stationary` 只是 `update_imu(..., stationary)` 的入参（L120），本文件内不产生该判据；
`foot_contacts==4` 的判定位于 `physics.py` L222 的 `contact_state()` 内，属跨文件改动。按约束**跳过**，未越界修改。

### 4. 未改动文件

`physics.py`、`go2.json`、`node.py` 及 student 算法模块均未改动。

---

## 四、遗留与建议

1. 若 gateway 重测后偏航仍与命令反号，则问题不在 `analytic.py` 的 wz 项（本轮已证其为 +yaw），优先排查 `node.py` 的命令透传（`rejected_messages`）与 actuator/关节顺序是否与 `names` 的 FR,FL,RR,RL 对齐。
2. `stationary` 若要改用承重足数（力 > 5 N），需改 `physics.py` 的 `contact_state()`，建议作为独立一轮处理，并把 `loaded_feet` 计数对外输出便于观测。
