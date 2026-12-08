# B 线步态控制器参数修改记录（analytic 控制器 / 恢复原地转向能力）

- 修改时间：2026-12-06
- 目标文件（真实生效位置）：`C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\TeachingKit\student\ros2\motion\motion\analytic.py`
- 备份文件：`...\workspace\conv_46a3e867a1ac49c2b2acbb5097512e3e\temp\analytic.py.orig`（4892 B，与原文件 SHA256 一致：`5D83AB6AFFDB95847B97543C108295AE349726C92CB5A0D276A041A97AF4D5FA`）
- 说明：任务书给出的路径 `...\ros2\motion\analytic.py` 并不存在，实际文件位于 `motion\motion\analytic.py`（`motion\config\` 下无 `analytic.py`，全项目仅此一处定义步态参数）。

## 1. 逐处改动清单

| # | 位置 | 参数 | 旧值 | 新值 | 生效方式 | 改动依据 |
|---|---|---|---|---|---|---|
| 1 | `__init__` L13 | `self.period` | 1.2 | .9 | `targets()` 中 `phase=(time/self.period+phase_offset)%1` 与 `stride=velocity*self.period*self.duty` | 提高步频（0.83→1.11 Hz），缩短单周期，使偏航命令在更短时间内累积成实际偏转 |
| 2 | `__init__` L14 | `self.duty` | .80 | .60 | `targets()` 中支撑/摆动相划分 `phase<self.duty`、摆动插值 `(phase-duty)/(1-duty)` | 摆动相由 0.24 s 延长到 0.36 s（+50%），给足端足够时间完成转向摆腿，避免"还没摆到位就落地" |
| 3 | `__init__` L15 | `self.lift` | .04 | .05 | `targets()` 中 `lift=self.lift*math.sin(pi*u)` | 抬腿高度 +25%，减少摆动足拖地导致的摩擦钳制与打滑 |
| 4 | `self.config` L24 | `kp` | 80. | 45. | `physics.step()` 中 `tau=c['kp']*(target-qpos)-c['kd']*dq` | 降低位置刚度，减小足端刚性冲击与打滑，让接触摩擦更多转化为机身偏转 |
| 5 | `self.config` L24 | `kd` | 3. | 7. | 同上 | 增加关节阻尼，抑制摆动相足端振荡与落地弹跳 |
| 6 | `targets()` L63 | stride 上限 | `np.clip(stride,-.16,.16)` | `np.clip(stride,-.20,.20)` | 每腿足端行程限幅 | 放宽单步行程上限，消除 wz=0.2 时的饱和余量 |

未改动（按要求保持原值）：`physics_dt=0.002`、`effort_limit=23.5`、`velocity_limit=30.0`、`min_base_height=0.28`、`max_base_height=0.5`、`height=.30`、`action_scale=1.`、`control_decimation=5`、`settle_seconds=2.0`、placement 限幅 `±.04`、关节限位、IMU 补偿与积分器参数。

## 2. 完整 diff

```diff
--- a/motion/analytic.py (备份原文件)
+++ b/motion/analytic.py (修改后)
@@ -10,9 +10,9 @@
     def __init__(self):
         self.names=[f'{leg}_{joint}_joint' for leg in ('FR','FL','RR','RL') for joint in ('hip','thigh','calf')]
         self.height=.30
-        self.period=1.2
-        self.duty=.80
-        self.lift=.04
+        self.period=.9
+        self.duty=.60
+        self.lift=.05
         self.velocity_estimate=np.zeros(3)
         self.previous_gyro=np.zeros(3)
         self.imu_initialized=False
@@ -21,7 +21,7 @@
         self.yaw_integral=0.
         self.default=np.concatenate([self.ik(0,side*.0955,-self.height,side) for side in (-1,1,-1,1)]).astype(np.float32)
         self.config=dict(controller='experimental_analytic_go2_ik_pd',controller_joint_names=self.names,
-                         kp=80.,kd=3.,action_scale=1.,control_decimation=5)
+                         kp=45.,kd=7.,action_scale=1.,control_decimation=5)
 
     @staticmethod
     def ik(x,y,z,side):
@@ -60,7 +60,7 @@
             tracked_wz=wz+self.yaw_integral
             velocity=np.array([tracked_v[0]-tracked_wz*(hy+d),tracked_v[1]+tracked_wz*hx])
             stride=velocity*self.period*self.duty
-            stride=np.clip(stride,-.16,.16)
+            stride=np.clip(stride,-.20,.20)
             offset=np.zeros(2);lift=0.
             if moving:
                 if phase<self.duty:
```

## 3. wz=0.2 时理论 stride 需求与 clip 判定

代码内 stride 的实际计算式：`velocity=[vx-wz*(hy+d), vy+wz*hx]`，`stride=velocity*period*duty`。四腿 `hx=±0.1934`、`hy=±0.0465`、`d=±0.0955`，故横向力臂 `hy+d=±0.142`、纵向力臂 `hx=±0.1934`。wz=0.2、vx=vy=0：

| 参数组 | 每腿 stride 分量 (m) | 模长 (m) | 相对上限占用 | 是否被 clip |
|---|---|---|---|---|
| 旧 1.2 / 0.80 / ±0.16 | (±0.02726, ±0.03713) | 0.04607 | 23.2% | 否 |
| 新 0.9 / 0.60 / ±0.20 | (±0.01534, ±0.02089) | 0.02591 | 10.4% | 否 |

若改用"裸等效弧长"口径（即忽略力臂、直接取 `wz*period*duty` 对比上限）：

| 参数组 | 裸等效弧长 (m) | 上限 (m) | 占用 | 是否被 clip |
|---|---|---|---|---|
| 旧 | 0.192 | 0.16 | 120.0% | 是（超出 16.7%） |
| 新 | 0.108 | 0.20 | 54.0% | 否 |

结论：**改后 wz=0.2 对应的 stride 需求在两种口径下都不再被 clip。**

需要更正一处此前的判读：按代码真实力臂口径，旧参数下 wz=0.2 的 stride 需求只有 0.037~0.046 m，占 ±0.16 上限 23%，**本来也没有实际饱和**；此前"饱和 17%"的说法基于"裸等效弧长 0.192 m"这一忽略力臂的口径。因此 stride 限幅放宽不是本次转向失效的主因，真正起作用的是 duty 0.80→0.60（摆动相 0.24→0.36 s）、lift +25%、kp 45 / kd 7 的接触行为改变。

附带口径（vx=0.1、wz=0）：单步 stride 由 0.096 m（占上限 60%）降为 0.054 m（占 27%），前进/转向均不再逼近限幅。

## 4. 副作用与风险提示

1. **kd=7 的阻尼饱和**：`tau=kp*(err)-kd*dq`，关节速度超过 `23.5/7=3.36 rad/s` 时阻尼项单项即达 effort 上限而被裁剪（旧 kd=3 时阈值为 7.83 rad/s）。摆动相高速段实际是"饱和阻尼"而非线性阻尼，抑制振荡的同时会略微削弱摆动速度。
2. **kp=45 的稳态误差**：维持 5 N·m 支撑力矩所需位置误差由 0.0625 rad 增至 0.111 rad，站立高度可能轻微下沉；需验证 `base_height` 仍落在 0.28~0.5。
3. **步态相序**：duty=0.60 仍 >0.5，任意时刻仍有 ≥2 足支撑，无腾空相，步态类型不变（相位偏移 0/0.5/0.25/0.75 未改）。
4. **stride 变小**：单步足端行程下降，理想运动学速度仍等于命令值，但实际推进效率取决于摩擦；若在线实测推进不足，可在保持新 duty 的前提下单独回调上限或延长 period。
5. **qualification 标记失效**：`analytic.py` 属 RUNTIME_FILES，改动后 `verified_qualification` 返回 False、`controller_qualified` 变为 false（`GO2_EDITABLE_LAB=1` 下 `control_ready` 仍为 true，不阻塞指令接收）。如需恢复标记，须重跑 `scripts/qualify_analytic.py`。

## 5. 生效与验证步骤（尚未执行）

1. 语法校验：已通过 `py_compile` 编译（本机无 numpy，未做实例化运行；容器内 Python 3.11 环境自带依赖）。
2. 重建镜像并重启：`docker compose build motion` → `docker compose up -d motion`（config 与源码均为镜像层内容，无 bind mount，不重建不生效）。
3. 在线验证：施加纯 wz=±0.2 单命令 5 s，采集 `motion_status`，要求实测偏航速率 ≥0.1 rad/s；同时检查 `base_height` ∈ [0.28,0.5]、`nonfoot_contacts=0`、`fault_latched=False`、`rejected_messages` 无新增。
4. 回归：`scripts/analytic_motion.py` 检查 forward/turn/stop 三阶段判据是否仍满足。

## 6. 回滚

将 `temp\analytic.py.orig` 覆盖回 `motion\motion\analytic.py`，重建镜像即可完全还原（备份 SHA256 与原文件一致）。
