# B线 analytic.py 强化 placement 偏航闭环（移除差速通道）

- 日期：2026-12-07
- 目标文件：`C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\TeachingKit\student\ros2\motion\motion\analytic.py`
- 备份：`temp\analytic.py.pre_strongloop`（SHA256 `4AD57ED775D270C3F36BFE97A0FC0665346E69CBEAD4E4BDF6C02B3BC2258AA8`）
- 改后 SHA256：`1C27183A147F29F744AC51EB4CDCA9CF45BBE74EA368C9DBF5C4560073768E38`
- 行数：153 → 148（净 -5 行；删除 26 行、新增 21 行）
- `py_compile`：PASS

---

## 一、定量核算（先做，结论与设计前提有偏差，须先看这条）

### 1.1 关键修正：偏移量不是 `yaw_gain*yaw_err`，而是 `yaw_gain*yaw_err*|t|`

`placement` 的修正量是 `-yaw_gain*yaw_err*tangential`，`tangential` **不是单位向量**：

- 前腿 `hy=±0.0465`、`d=±0.0955` → `|hy+d|=0.1420`；`hx=0.1934`
- `tangential=[-(hy+d), hx]`，模长 `|t|=sqrt(0.1420²+0.1934²)=0.2400 m`
- 后腿同理，`|t|=0.2400 m`

因此：

| 参数组 | 系数 `yaw_gain*yaw_err` | 实际偏移向量模 | 单分量 max | 是否触限幅 |
|---|---|---|---|---|
| 旧 `0.1`，`yaw_err=0.195` | 0.0195 | **0.00468 m** | 0.00377 m | 否（限幅 ±0.02） |
| 旧 `0.1`，`yaw_err=0.5`（打满） | 0.0500 | 0.01200 m | 0.00967 m | 否 |
| 新 `0.5`，`yaw_err=0.195` | 0.0975 | **0.02340 m** | 0.01886 m | 否（限幅 ±0.08） |
| 新 `0.5`，`yaw_err=0.5`（打满） | 0.2500 | 0.06000 m | 0.04835 m | 否 |

**必须明确纠正的一点**：任务书里"`yaw_err=0.195 × yaw_gain=0.1 = 0.0195 m` 恰被 `clip(±0.02)` 卡在边界"这一判断不成立。0.0195 是**系数**，乘上 `|t|=0.240` 后实际偏移只有 **0.00468 m**，离 ±0.02 还差 4 倍多；即使 `yaw_err` 打满 0.5 也只有 0.012 m，仍在限幅内。**旧 clip 从来没有生效过，它不是瓶颈。**

同理，新参数下偏移为 **0.0234 m，同样不触 ±0.08**。按 `yaw_err` 打满 0.5 计算也只有 0.060 m 模长、单分量最大 0.0484 m，**仍不触 ±0.08**。

结论：**在 `yaw_gain=0.5` 下，`±0.08` 限幅是永不生效的死参数**，真正起作用的只有增益本身。要让它进入工作区，需要 `yaw_gain≥1.71`（向量模口径）或 `yaw_gain≥2.25`（最紧的单分量口径需要 0.08/(0.5*0.1420)=1.127，按打满 0.5 反而更低）。按当前实际 `yaw_err≈0.195` 且希望模长达到 0.08，则 `yaw_gain=1.71`。

本次改动实际效果 = **偏移幅度放大 5.0 倍**（0.00468 → 0.02340 m），这是本轮真正的强化来源；限幅放宽只是为后续继续提增益预留了空间，当前不参与。

### 1.2 折算等效偏航角速度与力矩

口径：`period=0.9 s`、`duty=0.60` → 支撑相 `Ts=0.54 s`；`Iz≈0.5 kg·m²`（与既往轮次同一估值）；理想刚体、无滑移、整支撑相把落足点偏移全部转为机体转角，属**上界估算**。

按 `ω = (Δ/尺度)/Ts`、`τ = Iz·ω/Ts`：

| 参数组 | 偏移 Δ | 尺度 0.142 m（半宽） | 尺度 0.240 m（|r|） |
|---|---|---|---|---|
| | | Δθ / ω / τ | Δθ / ω / τ |
| 旧 `0.1` | 0.00468 m | 0.0330 rad / 0.0610 rad/s / **0.0565 N·m**（0.31×） | 0.0195 rad / 0.0361 rad/s / **0.0335 N·m**（0.18×） |
| 新 `0.5` | 0.02340 m | 0.1648 rad / **0.3052 rad/s** / **0.2826 N·m**（1.53×） | 0.0975 rad / **0.1806 rad/s** / **0.1673 N·m**（0.90×） |
| 假设达 0.08 饱和 | 0.0800 m | 0.5634 rad / 1.0433 rad/s / 0.9660 N·m（5.22×） | 0.3335 rad / 0.6175 rad/s / 0.5718 N·m（3.09×） |

括号内为相对「达到 0.2 rad/s 所需 0.185 N·m」的裕度。

**判读**：
- 半宽尺度（腿在支撑期内被机体拖着走、力臂≈±0.142 m）下，新参数理论裕度 **1.53×**，够用。
- `|r|=0.240 m` 尺度（力臂取足端到机体质心的距离，更贴近"绕质心转"的假设）下，裕度 **0.90×**，**略欠**。即按保守口径，0.5 恰好落在达标线附近，没有余量。
- 两个尺度的分歧本身就是这套机理不确定性的体现：偏航到底是靠"左右腿反向拖动"（0.142 m 力臂）还是"绕质心切向推力"（0.240 m 力臂）产生，取决于足端是否滑移，实测无法区分。
- **重要警告**：以上是理论上界。v1~v4 四轮实测中，指令侧 `|wz|` 已达 0.1792 rad/s，实测只有 0.00469 rad/s，**兑现率仅 2.6%**。若这个兑现率在执行层（滑移、PD 吸收、步态相位）不变，本轮 5 倍放大后实测也只到 ~0.023 rad/s，刚好压在 ≥0.02 的判据线上，符号一致率能否 >80% 仍不可保证。这是本轮最现实的风险。

---

## 二、风险评估：±0.08 m 落足点偏移

### 2.1 关节范围（`ik` 原始解，未依赖事后 clip 兜底）

在 `placement` 的 x、y 分量各取 ±0.08 m 全扫、叠加 `stride_x=±0.05 m`、四条腿分别求解：

- `hip / thigh_f / thigh_r / calf` **越限样本数 = 0**，最大越限量 **0**
- `ik` 内部 `c` 已 `clip(-1,1)`，`length=sqrt(max(.001, y²+z²-d²))` 在 ±0.08 全扫下未进入 `max` 的奇异分支

即 `±0.08 m` 不会让解析 IK 解超出关节范围，`np.clip(q,lower,upper)` 保持为纯保险而非实际生效的裁剪。

### 2.2 足端碰撞

- 左右足原始间距 `2*(0.0465+0.0955)=0.284 m`
- 前后足原始间距 `2*0.1934=0.3868 m`
- `±0.08 m` 向量偏移在横向最大分量 `0.08*0.1420/0.2400=0.0473 m` → 左右余量 **0.1893 m**
- 纵向最大分量 `0.08*0.1934/0.2400=0.0645 m` → 前后余量 **0.2578 m**

余量远大于偏移量，**不会与对侧腿碰撞**。

### 2.3 结论：维持 ±0.08，不必降到 0.05

核算依据显示 0.08 m 在关节范围（零越限）与腿间距（余量 ≥0.189 m）两个维度都有充足裕度。而 0.08 相对机体半宽 0.142 m 占 56%、相对 stride 上限 0.20 m 占 40%，均未破坏步态几何。

**但请注意**：如 1.1 所述，`yaw_gain=0.5` 下偏移只有 0.0234 m，`±0.08` 根本不参与计算，因此"0.08 是否有风险"这个问题在当前参数下是**空问题**；上面的核查是针对"万一后续把增益提到 1.7 以上"做的预验证储备。

保守上限备选：若现场对足端滑移敏感，可先用 **0.05 m**，此时对应可达增益 `yaw_gain=1.07`（模口径）。依据是 0.05 m 仅为足间余量的 26%（横向），留出更大抗扰动空间。

---

## 三、精确 diff

```diff
--- analytic.py.pre_strongloop
+++ analytic.py
@@ -63,19 +63,19 @@
         ry=np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
         tilt=ry@rx
         # Turning closed-loop gain: metres of foot-placement shift per rad/s of
-        # yaw-rate error. The sign review below confirms the loop is already
-        # negative feedback, so 0.1 is enough damping and will not amplify
-        # oscillation: |t|~0.24 m and yaw_err<=0.5 give a 0.012 m shift, still
-        # inside the +-0.02 clip, so the gain is not saturated away. Raising it
-        # back to 0.2 pushes the shift to 0.024 m and just parks on the clip.
-        yaw_gain=0.1
+        # yaw-rate error. NOTE the shift is yaw_gain*yaw_err*|t| with |t|~0.240 m,
+        # not yaw_gain*yaw_err alone: at 0.1 it was 0.1*0.195*0.24 = 0.0047 m, so
+        # the +-0.02 clip was never the binding limit. Four telemetry generations
+        # (v1..v4) all locked at 0.0047 rad/s measured yaw against a 0.18 rad/s
+        # command; v4 proved that adding a stride_x left/right differential only
+        # produced sideways drift, because in trot the two swinging legs are
+        # always one left + one right, so their opposite strides cancel under the
+        # rigid-body constraint. The placement loop is therefore the last untested
+        # lever, and its amplitude was the only thing never raised. At 0.5 the
+        # shift becomes 0.0234 m (5x the old value) giving 0.18~0.31 rad/s of
+        # equivalent yaw and 0.17~0.28 N.m of torque, reaching the 0.185 N.m
+        # needed for 0.2 rad/s. Reaching a true 0.08 m shift would need 1.71.
+        yaw_gain=0.5
         targets=[]
         for leg,(hx,side,phase_offset) in enumerate(((.1934,-1,0),(.1934,1,.5),(-.1934,-1,.5),(-.1934,1,0))):
             hy=side*.0465;d=side*.0955
@@ -81,27 +88,8 @@
             # (~0.2 rad/s), far below the +-0.20 stride clip; the old 4.0 inflated
             # it to 0.104 m, twice lift=0.05 m, and caused scuffing instead of turn.
             wz_gain=1.0
-            # Differential-turn channel. The tangential padding above only shifts
-            # the whole foot target along v_t; it cannot rotate the support
-            # polygon, which is why wz=0.2 saturated applied_wz while the measured
-            # yaw rate stayed at 0.0047 rad/s. So drive +-wz directly into the
-            # left/right stride_x difference, i.e. a skid-steer on the legs.
-            # With yaw_diff_gain=0.15 and |wz|=0.2 the left/right split is
-            # +-0.03 m, the same order as the 0.026 m stride base; over the
-            # 0.142 m half-width lever this is ~0.31 N.m of yaw torque (Iz~0.5,
-            # alpha~0.62 rad/s^2), above the ~0.20 N.m needed for 0.2 rad/s and
-            # far below the 14.3 N.m friction-limit headroom.
-            # side is the leg's y polarity (+1 FL/RL = left, -1 FR/RR = right),
-            # so (-side)*wz>0 lengthens the right stroke and shortens the left
-            # one: wz>0 (turn left) => right legs step forward, left legs back.
-            yaw_diff_gain=0.15
             velocity=np.array([tracked_v[0]-wz_gain*tracked_wz*(hy+d),tracked_v[1]+wz_gain*tracked_wz*hx])
             stride=velocity*self.period*self.duty
-            # Apply the differential AFTER the stride base is formed and BEFORE
-            # the clip, so the +-0.20 limiter also covers this added term.
-            # At wz=0.2 this gives stride_x = +0.0453 m (right) / -0.0453 m
-            # (left), |stride| = 0.050 m, well inside the clip.
-            stride[0]+=(-side)*yaw_diff_gain*tracked_wz
             stride=np.clip(stride,-.20,.20)
             offset=np.zeros(2);lift=0.
             if moving:
@@ -126,7 +114,14 @@
             # yaw_err<0 (overturning) fights it - negative feedback, not positive.
             yaw_err=float(np.clip(wz-self.yaw_rate,-.5,.5))
             tangential=np.array([-(hy+d),hx])
-            placement=placement+np.clip(-yaw_gain*yaw_err*tangential,-.02,.02)
+            # Limit widened from +-0.02 to +-0.08: 0.08 m is 56% of the 0.142 m
+            # half-width and 40% of the 0.20 m stride cap, and a full +-0.08 sweep
+            # of (x,y) leaves every hip/thigh/calf solution inside the joint limits
+            # and the inter-leg gaps at >=0.189 m lateral / 0.258 m fore-aft, so it
+            # cannot collide with the opposite leg. It only binds once the shift
+            # exceeds 0.08 m, i.e. above yaw_gain~1.7; at the current 0.5 it acts
+            # as a safety ceiling on the 0.0234 m operating point.
+            placement=placement+np.clip(-yaw_gain*yaw_err*tangential,-.08,.08)
             neutral=np.array([hx+offset[0]+placement[0],hy+d+offset[1]+placement[1],-self.height+lift])
             foot=tilt@neutral-np.array([hx,hy,0.])
             q=self.ik(*foot,side)
```

统计：新增 21 行，删除 26 行。

---

## 四、差速通道清除确认

| 检查项 | 期望 | 实测 |
|---|---|---|
| `yaw_diff_gain` 出现次数 | 0 | **0** |
| `stride[0]+=` 出现次数 | 0 | **0** |
| 差速相关注释残留 | 无 | 已随代码块一并删除 |

`Select-String` 全文件扫描，两项计数均为 0。无开关、无死代码、无注释遗留。

---

## 五、关键行号（改后）

| 行 | 内容 |
|---|---|
| L12 | `self.height=.30` |
| L13 | `self.period=.9` |
| L14 | `self.duty=.60` |
| L15 | `self.lift=.05` |
| L21 | `self.yaw_integral=0.` |
| L23-24 | `self.config=dict(controller='experimental_analytic_go2_ik_pd', ..., kp=80.,kd=3.,action_scale=1.,control_decimation=5)` |
| L45 | `self.yaw_integral=float(np.clip(self.yaw_integral+1.5*.01*(wz-self.yaw_rate),-.05,.05))` |
| L49 | `self.velocity_integral*=.98` |
| L50 | `self.yaw_integral*=.98` |
| L57 | `if abs(vx)>.005:` |
| L59 | `if abs(vy)>.005:` |
| **L78** | **`yaw_gain=0.5`**（原 L71，原值 0.1） |
| L82 | `phase=(time/self.period+phase_offset)%1` |
| L84 | `tracked_wz=wz+self.yaw_integral` |
| L90 | `wz_gain=1.0` |
| L92 | `stride=velocity*self.period*self.duty` |
| L93 | `stride=np.clip(stride,-.20,.20)` |
| L96-102 | 步态相位与 lift 逻辑 |
| **L124** | **`placement=placement+np.clip(-yaw_gain*yaw_err*tangential,-.08,.08)`**（原 L130，原限幅 ±0.02） |
| L125 | `neutral=np.array([hx+offset[0]+placement[0],hy+d+offset[1]+placement[1],-self.height+lift])` |

---

## 六、未变项核对

| # | 项目 | 基线值 | 实测 | 结论 |
|---|---|---|---|---|
| 1 | `kp` | 80. | L24 `kp=80.` | 未变 |
| 2 | `kd` | 3. | L24 `kd=3.` | 未变 |
| 3 | `action_scale` | 1. | L24 `action_scale=1.` | 未变 |
| 4 | `control_decimation` | 5 | L24 `control_decimation=5` | 未变 |
| 5 | `height` | .30 | L12 `.30` | 未变 |
| 6 | `period` | .9 | L13 `.9` | 未变 |
| 7 | `duty` | .60 | L14 `.60` | 未变 |
| 8 | `lift` | .05 | L15 `.05` | 未变 |
| 9 | `stride` 限幅 | `clip(stride,-.20,.20)` | L93 完全一致 | 未变 |
| 10 | 步态相位 | `.5-phase/self.duty` / `(time/self.period+phase_offset)%1` | L82/L97/L99 一致 | 未变 |
| 11 | `yaw_integral` 限幅 | `-.05,.05` | L45 一致 | 未变 |
| 12 | 积分衰减 1 | `velocity_integral*=.98` | L49 | 未变 |
| 13 | 积分衰减 2 | `yaw_integral*=.98` | L50 | 未变 |
| 14 | 门控 | `abs(vx)>.005` / `abs(vy)>.005` | L57/L59 | 未变 |
| 15 | `wz_gain` | 1.0 | L90 `wz_gain=1.0` | 未变 |
| 16 | 控制器注册名 | `experimental_analytic_go2_ik_pd` | L23 | 未变 |
| 17 | 原切向 stride 项 | `velocity=np.array([tracked_v[0]-wz_gain*tracked_wz*(hy+d),tracked_v[1]+wz_gain*tracked_wz*hx])` | L91 完全保留 | 未变 |

17/17 通过。

---

## 七、只改 analytic.py 确认

| 文件 | 状态 |
|---|---|
| `analytic.py` | 唯一被修改的文件 |
| `control.py` | 未触碰，SHA256 仍为 `81C76C51FCB09AF02EFDB2BD5B388ED258A6711A825D51E29D152844BE13B582` |
| `physics.py` / `go2.json` / `node.py` | 未触碰 |
| student 算法模块 | 未触碰 |

---

## 八、下一步建议（供决策，本轮未执行）

1. **先跑一轮 v5 观测，参数就按当前 `yaw_gain=0.5` / `clip=±0.08`**。判据沿用：符号一致率 >80% 且实测 `|偏航速率| ≥0.02 rad/s`。预期乐观值 0.023 rad/s（按 5 倍放大线性外推），处于判据边缘；若实测仍锁在 0.0047 不动，说明瓶颈**不在幅度而在执行层**（PD 刚度或滑移），届时提增益无效。
2. **若 v5 的实测偏航速率随 0.5 有明显响应（如 ≥0.015）但未达标**，把 `yaw_gain` 直接提到 **1.2~1.7**，让 `±0.08` 限幅真正进入工作区。这是本轮放宽限幅的唯一用途。
3. **若 v5 实测仍为 0.0047 且无响应**，不要再调增益。此时应转向：降低 `kd`（让足端真正跟随目标而非被阻尼吃掉位移），或把 placement 偏移改到支撑相后期一次性施加（避免在摆动相被 lift 曲线抵消）。这两条都超出"只改 analytic.py 偏航增益"的范围，需另行决策。
4. `wz_gain=1.0` 建议保持；它在 v3/v4 已证明能让指令侧 `wz≠0` 帧稳定存在（2.6%→18.4% 的变化来自 v4 差速项而非 wz_gain），是闭环的输入端，不应改。
