# 「营业倍速」实现与作用范围只读分析 / B 线安全提速评估

- 项目根：`C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT`
- 分析方式：纯只读（源码检索 + 逐行读取），**未修改项目内任何文件、未保存场景、未改动容器**
- 日期：2026-12-07
- 标注约定：`【事实】`= 代码/现场直接读到；`【推断】`= 基于事实的逻辑推导，未经运行验证

---

## 0. 一句话结论

【事实·推断混合，见 §3】营业倍速唯一作用是把 Unity 侧 `Time.timeScale` 设为 `settings.TimeScale × Speed.Effective`（1/2/3/4/8/16/32），**它只加速 Unity 业务模拟时钟**；MuJoCo 物理在 motion 容器内由 `rclpy` STEADY_TIME 的 2 ms 定时器 + `time.monotonic()` 自主推进，且被 `accumulator` 钳制成**严格实时（1 物理秒 = 1 墙钟秒）**，与 Unity 时间尺度完全解耦。因此**营业倍速不会让机器人跑得更快**，只会在机器人速度不变的前提下把业务需求端放大，从而加快订单堆积、更容易触发 `leg_timeout`。

---

## 1. Q1：营业倍速在代码里到底改了什么

### 1.1 UI 入口（全项目仅此一处「营业倍速」字样）

【事实】全 `Assets` 目录 `.cs` 文件中，"营业倍速"只出现 1 次。

`C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\Assets\Scripts\Runtime\TeachingKit\RestaurantSpeedControls.cs`

```csharp
L18:  if (!Application.isPlaying || simulator == null || !simulator.IsInitialized || !simulator.UsesTeachingKitData ||
L19:      simulator.mainCamera == null || simulator.mainCamera.targetTexture != null) return;
L20:  var speed = simulator.Speed;
L21:  if (values == null || !speed.AllowedEquals(values))
L23:      int[] allowed = speed.Allowed; // copy only when the dataset's list changed
L26:      for (int i = 0; i < allowed.Length; i++) labels[i] = allowed[i] + "×";
L30:      c.Title("营业倍速 · 当前 " + speed.Effective + "×");
L31:      int clicked = c.ButtonRow(labels, System.Array.IndexOf(values, speed.Effective));
L32:      if (clicked >= 0) speed.Request(values[clicked]);
L36:      // Unity caps one frame's game time (Time.maximumDeltaTime); at 16×/32× a low frame rate gives less.
L37:      float? achieved = simulator.AchievedSpeedMultiplier;
L38:      if (speed.Effective > 1 && achieved > 0f && achieved < speed.Effective * .9f)
L39:          c.Hint("实际约 " + achieved.Value.ToString("0.0") + "×：单帧最大时间步长限制了加速");
```

L36–L39 是一手证据：作者自己说明 `16×/32×` 下受 Unity `Time.maximumDeltaTime`（单帧游戏时间上限）限制，**标称倍速常常达不到**。

### 1.2 倍速状态机（纯状态，不含物理）

【事实】`C:\...\Assets\Scripts\Core\TeachingKit\SpeedControl.cs`

```csharp
L5:  /// <summary>Business speed multiplier (contract §1.10, §7). <c>requested</c> comes from the HUD or the data service
L6:  /// (latest wins); <c>effective = requested</c> in every mode (user: "ROS2 场景和嵌入式场景都可以调整倍数，只是默认为1倍"):
L7:  /// entering a possession mode falls back once to <c>default_multiplier</c> (1×) and the HUD / data service may change
L8:  /// it afterwards; ... Pure state: the simulator applies <see cref="Effective"/> to the time scale.</summary>
L15: private int[] allowed = { 1, 2, 3, 4, 8, 16, 32 };
L19: public int Requested { get; private set; } = 1;
L24: public int Effective => Requested;
L54: public bool Request(int multiplier)
L56:     if (!IsAllowed(multiplier)) return false;
L57:     Requested = multiplier;
```

要点：
- 该处是 `Effective => Requested`，**没有任何物理相关因子**；
- 注释明确 `effective = requested in every mode`，即 **ROS2 仿真模式下倍速同样生效**，不是自动运营专属；
- 数据服务端点 `/api/v2/control/speed` 与 UI 改的是同一个 `Requested`（L5–L6 注释、L92 `.Set("requested", Requested).Set("effective", Effective)`）。

### 1.3 真正写入 Unity 时间的地方：`Time.timeScale`

【事实】`C:\...\Assets\Scripts\RestaurantSimulator.cs`

```csharp
L20:  [FormerlySerializedAs("timeScale")] public float baseTimeScale = 1.0f;
L47:  public SpeedControl Speed { get; } = new SpeedControl();
L48:  /// <summary>Unity time scale actually applied: base multiplier × effective speed multiplier.</summary>
L49:  public float EffectiveTimeScale => (settings == null ? Mathf.Max(0f, baseTimeScale) : settings.TimeScale) * Speed.Effective;
L50:  public float? AchievedSpeedMultiplier { get; private set; }
```

写入点共 3 处：

```csharp
// 初始化完成时
L269:            ApplyRobotPossession();
L270:            Time.timeScale = EffectiveTimeScale;
L271:            BindLayout(navigation);

// 运行时参数变更
L655:    public void ApplyRuntimeParameters()
L657:        settings = new RestaurantRuntimeSettings(this);
L658:        if (initialized && npcManager != null) npcManager.ApplySettings(settings);
L659:        if (Application.isPlaying && initialized && ownsTimeScale) Time.timeScale = EffectiveTimeScale;

// 每帧
L694:        UpdateSpeedModes();
L695:        Time.timeScale = EffectiveTimeScale;
L696:        float delta = settings.TimeScale > 0f ? Time.deltaTime : 0f;
L697:        SampleAchievedSpeed(delta, Time.unscaledDeltaTime);
```

退出时恢复：

```csharp
L775:        if (ownsTimeScale)
L777:            Time.timeScale = previousTimeScale;
L778:            ownsTimeScale = false;
```

`settings.TimeScale` 的上限来自：

【事实】`C:\...\Assets\Scripts\Runtime\RestaurantRuntimeSettings.cs`

```csharp
L27:            rawScale = source.baseTimeScale;
L31:            TimeScale = Mathf.Clamp(Safe(rawScale, 1f), 0f, 20f);
```

### 1.4 Q1 结论

| 项目 | 结论 | 依据 |
|---|---|---|
| 改的是 `Time.timeScale` 吗 | **是**，最终唯一落点就是 `Time.timeScale = baseTimeScale × Speed.Effective` | Simulator L49、L270、L659、L695 |
| 改 `Time.fixedDeltaTime` 吗 | **否**。全 `Assets` 目录 `.cs` 中不存在 `fixedDeltaTime` 的赋值或读取 | 全量检索 `fixedDeltaTime` 无命中 |
| 改 `Time.maximumDeltaTime` 吗 | **否**，只在注释中被提及为限制因素 | RestaurantSpeedControls L36；CustomerFrameStepTests L41/L59 |
| 只是业务层计时器累加步长吗 | **不完全是**。它是 Unity 全局时间缩放，但因为项目里机器人由容器 MuJoCo 驱动，实际受影响的只有 Unity 业务侧（见 §2） | §2 逐项证据 |

---

## 2. Q2：倍速作用到哪些层（逐项）

### 2.1 Unity 业务层：**受影响，且是唯一真正被加速的层**

【事实】`RestaurantSimulator.cs` 主循环把 **scaled** 的 `Time.deltaTime` 喂给业务模块：

```csharp
L696:        float delta = settings.TimeScale > 0f ? Time.deltaTime : 0f;
L698:        // Before any hold: ElapsedSimulationSeconds (ROS /clock, NDI simulation_seconds) is monotonic over the whole run,
L700:        ElapsedSimulationSeconds += delta;
L701:        try
L703:            if (fleet != null)
L704:                ... fleet.Tick(delta)         // 车队（含配送路由）用 scaled delta
L729:        dayCycle.Tick(delta, Time.unscaledDeltaTime, startPoints);   // 营业日循环用 scaled delta
L736:        if (settings.TimeScale > 0f) speedSampleBusinessSeconds += scaledSeconds / (double)settings.TimeScale;
L738:        AchievedSpeedMultiplier = (float)(speedSampleBusinessSeconds / speedSampleRealSeconds);
```

【事实】顾客侧同样以 `Time.timeScale` 为暂停/推进判据（`Assets\Scripts\Managers\CustomerAgent.cs`）：`L241-249`、`L834-856 BeginDining()`、`L1188`、`L552-555`（注释说明移动距离 = `speed × Time.deltaTime`）。

判定：顾客进店间隔、点餐、订单生成、备餐/用餐计时、营业日时钟 **全部随倍速线性加快**。

### 2.2 Unity 侧物理/运动学：**无刚体物理属于 Unity；机器人桥接一律用未缩放时间，不受影响**

【事实】`C:\...\Assets\ROS2Training\Runtime\RestaurantPossessedGo2.cs`

```csharp
L777:            TryPublishMission();
L778:            float dt = Time.unscaledDeltaTime;
L779:            Vector3 moved = robot.transform.position - lastPosition; moved.y = 0; lastPosition = robot.transform.position;
L780:            if (missionId != null && dt > 0 && simulationAdvancing)
L782:                PathTravelled += moved.magnitude;
L783:                EvaluateContacts();
L784:                EvaluateArrival(dt);
L786:            if (simulationAdvancing && IsConnected && SensorReady && Time.unscaledTimeAsDouble >= nextCapture && rgb.TryQueueFrame())
L787:                nextCapture = Time.unscaledTimeAsDouble + 1 / Mathf.Max(1, settings.cameraRate);
```

同文件其它时间量也全是墙钟：

```csharp
L345:            missionStartedAt = Time.realtimeSinceStartupAsDouble;
L567-568:        nextWorldUpdate = Time.realtimeSinceStartupAsDouble + WorldUpdateSeconds;
L589-599:        nextAcquireAt = Time.realtimeSinceStartupAsDouble + AcquireRetrySeconds;
L737-748:        elapsed_seconds = missionTable != null ? (float)(Time.realtimeSinceStartupAsDouble - missionStartedAt) : 0;
```

路由时钟同样是墙钟：

```csharp
L794:        deliveryRouter = new PossessedDeliveryRouter(fleet, () => Time.realtimeSinceStartupAsDouble);
```

判定：机器人位姿只由容器渲染状态驱动；Unity 侧的到达判定/路径里程/相机采集/任务 elapsed_seconds **均不受倍速影响**（`EvaluateArrival(dt)` 的 `dt` 只用于限速类计算，到达主判据是距离）。

### 2.3 ROS-TCP 话题发布频率：**发布节奏不变，但 `/clock` 类时间量会被放大**

【事实】Unity → ROS 的话题名集中在 `Assets\ROS2Training\Runtime\Go2MujocoProtocol.cs`：

```csharp
L9:  public const string Control = "/go2/simulation/control";
L10: public const string RenderState = "/go2/simulation/render_state";
L11: public const string WorldUpdate = "/go2/simulation/world_update";
```

【事实】`Assets\ROS2Training\Runtime\RestaurantVisionTraining.cs` `L20: public const string Prefix = "/go2/training/";`，`Assets\ROS2Training\Runtime\PriorNavigationLayoutBridge.cs` `L14: const string Prefix = "/go2/training/layout/";`

- 发布由 Unity 每帧驱动（`RestaurantPossessedGo2.cs L777 TryPublishMission()` 在 Update 内无节流条件）；Unity 帧率由引擎帧循环决定，**`Time.timeScale` 只改 delta，不改帧率**，故单位墙钟时间内的发送次数不变。
- 【推断】但若 Unity 发布 `/clock`，其值源自 `ElapsedSimulationSeconds`（`RestaurantSimulator.cs L698-700` 注释明确 "ROS /clock"），**该时间量会被倍速线性放大**。
- 【事实】不过关键节点并不消费它：`motion` 节点用 STEADY_TIME 定时器（见 §3），`delivery` 节点 `use_sim_time=False`（`TeachingKit\student\ros2\src\restaurant_delivery_student\test\test_delivery_node.py L164`）。**故 `/clock` 被放大对物理和超时判定无实际影响。**

### 2.4 MuJoCo 物理步进：**完全不受影响**

见 §3。

---

## 3. Q3【核心】MuJoCo 物理由谁驱动

### 3.1 驱动源：容器内 `rclpy` STEADY_TIME 定时器 + 挂钟，与 Unity 无关

【事实】`C:\...\TeachingKit\student\ros2\motion\motion\node.py`

```python
L43:        self.last_tick = time.monotonic()
L45:        self.timer = self.create_timer(0.002,self.tick,clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
L46:        self.create_timer(0.05,self.publish,clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
```

```python
L85:    def tick(self):
L86:        now = time.monotonic()
L87:        elapsed,self.last_tick = now-self.last_tick,now
L88:        if self.engine.data is None:
L89:            return
L90:        # Bound CPU catch-up after a stall, never teleport forward or mutate root.
L91:        self.accumulator = min(self.accumulator + elapsed, 0.20)
L92:        dt = self.engine.config['physics_dt']
L93:        steps = min(int(self.accumulator / dt), round(0.05 / dt))
L94:        for _ in range(steps):
L95:            healthy = self.engine.state()['control_ready'] and self.world_binding.bound
L96:            self.applied_velocity_command = self.gate.velocity() if healthy else [0.,0.,0.]
L97:            self.engine.step(self.applied_velocity_command)
L98:            self.accumulator -= dt
```

结论（逐条对应你要求核查的三点）：

| 核查项 | 结论 | 证据 |
|---|---|---|
| 是否由 Unity 命令/时钟驱动 | **否**。Unity 只通过 `/go2/simulation/control` 下发速度指令、`/go2/simulation/world_update` 更新动态代理世界；物理推进节奏由容器自己的定时器决定 | node.py L45/L46；Go2MujocoProtocol L9-L11 |
| 是否用 `time.monotonic()` | **是**，`last_tick` 与 `elapsed` 全部来自 `time.monotonic()` | node.py L43、L86-87 |
| 是否用 `rclpy` 定时器 | **是**，2 ms 步进定时器 + 50 ms 发布定时器（20 Hz），均显式指定 `STEADY_TIME`（不受 `use_sim_time` 影响） | node.py L45、L46 |
| 是否等待 Unity tick | **否**，代码中不存在任何等待/阻塞 Unity 消息的同步点（无 barrier、无 condition、无阻塞 recv） | node.py 全文 |

这与你给的现场事实一致：关闭 Unity 后 `/go2/simulation/render_state` 仍 20 Hz、`physics_time` 继续推进。**Unity 只是观察者与指令下发方，不是物理时钟源。**

### 3.2 物理推进速度被钳制为"实时"，不可能超实时

【事实·关键】node.py L91 + L93 的组合含义：
- `accumulator` 每 tick 只累加**真实消逝时间** `elapsed`（上限 0.20 s，防卡顿后瞬移）；
- 每 tick 最多推进 `round(0.05 / dt) = 25` 步（dt=0.002），即单 tick 上限 0.05 物理秒；
- 因此长期平均：**1 物理秒 = 1 墙钟秒**。物理永远追不上"比实时更快"，只可能因 CPU 不足而落后。

单步物理实现（每步一次 `mj_step`，控制器每 5 步更新一次）：

【事实】`C:\...\TeachingKit\student\ros2\motion\motion\physics.py`

```python
L198:        if self.step_count % c['control_decimation'] == 0 and not self.fault:
L200:            cmd = np.zeros(3) if d.time < c['settle_seconds'] else np.asarray(command)
L206:            next_target = self.default + np.asarray(c['action_scale'])*np.clip(self.action,-100,100)
L207:            max_delta=c['velocity_limit']*c['physics_dt']*c['control_decimation']
L208:            self.target += np.clip(next_target-self.target,-max_delta,max_delta)
L210:        tau = c['kp']*(self.target-d.qpos[self.qids])-c['kd']*dq
L217:        mujoco.mj_step(m,d)
L218:        self.step_count += 1
L236:        self.stable_for = self.stable_for+c['physics_dt'] if balanced else 0.
```

`physics_time` 是 MuJoCo 自身 `d.time`（随 `mj_step` 累加），与 Unity 无关；`control_ready` 还要求 `stable_for >= settle_seconds`（physics.py L253 区段），因此**倍速也不会缩短 2 s 的 settle 等待**（`settle_seconds=2.0`，`go2.json L6`）。

### 3.3 Q3 结论

**倍速无法加速机器人运动。** Unity `Time.timeScale` 与容器物理属于两条互不相关的时间轴：前者改 Unity delta，后者由 STEADY_TIME 定时器 + `monotonic()` 锁定实时。

---

## 4. Q4：真正可行的提速路径与代价

### 4.1 Unity `Time.timeScale` 对 ROS2 模式是否仍有意义

| 判断 | 结论 |
|---|---|
| 是否仍会生效 | 【事实】会生效，`SpeedControl` 注释明确 "in every mode"，`Simulator.Update` 无条件写入（L695）。 |
| 对机器人 / MuJoCo 是否有意义 | 【事实·否】机器人侧全部使用 `unscaledDeltaTime` / `realtimeSinceStartup`（§2.2），容器物理自持时钟（§3）。 |
| 对 B 线验收是否有帮助 | 【推断】有害无益：只放大业务侧负载（§5）。 |

### 4.2 是否存在「仿真倍速」独立开关

【事实】**不存在**。全项目 `.cs` 中"倍速"字样仅 `RestaurantSpeedControls.cs L30` 一处；运行模式只有三档（自动运营 / ROS2 仿真 / 嵌入式仿真），无速度档位；`baseTimeScale` 是 Inspector 字段（`Simulator L20`，`Clamp 0~20`，`RestaurantRuntimeSettings L31`），置 0 会连 Unity 业务一起冻结，且与"仿真倍速"不是同一概念（它是 Unity 时间缩放的基座，不是物理速度）。

### 4.3 容器侧 `physics_dt` / `control_decimation` 能否调大

当前值（【事实】）：

| 参数 | 值 | 位置 |
|---|---|---|
| `physics_dt` | `0.002` | `TeachingKit\student\ros2\motion\config\go2.json L3` |
| `effort_limit` | `23.5` | 同文件 `L4` |
| `velocity_limit` | `30.0` | 同文件 `L5` |
| `settle_seconds` | `2.0` | 同文件 `L6` |
| `control_decimation` | `5` | `TeachingKit\student\ros2\motion\motion\analytic.py L24`（`kp=80., kd=3., action_scale=1., control_decimation=5`） |
| 配置合并方式 | `self.config = json.loads((ROOT/'config/go2.json').read_text())`（physics.py L78），随后 `self.config.update(self.bundle.config)`（physics.py L80 区段），故 `control_decimation` 只来自代码，不在 json 中 | physics.py L74-88 区段 |
| MuJoCo 时间步 | `make_model(setup['world'], self.config['physics_dt'])` → `opt.set('timestep', str(dt))` | physics.py L91、L40 |

可行性判定：

| 调整 | 效果 | 代价/风险 |
|---|---|---|
| 调大 `physics_dt`（如 0.002→0.003/0.004） | 【事实】每 tick 需要的 `mj_step` 次数减少（node.py L93 `steps = int(accum/dt)`），CPU 余量增加 | 【推断】**不提升物理前进速率**（accumulator 仍按真实时间累计）；接触分辨率下降，站立/足端判定（`min_base_height`/`foot_force` 阈值，physics.py L248-253 区段）更易抖动 |
| 调小 `physics_dt` | 精度提高 | CPU 负载上升；在当前频繁倒地重置的状态下更可能触发 `accumulator` 0.2 s 截断（node.py L91）导致物理落后墙钟 |
| 调大 `control_decimation`（5→8/10） | 控制器更新变稀，CPU 更省 | 【推断】控制带宽下降，`max_delta = velocity_limit × physics_dt × control_decimation`（L207）变大，步态更易失稳；与已有 `yaw_gain=1.2` 倒地现场叠加会显著恶化 |
| 想真正"超实时" | 必须改 `node.py`：把 `accumulator` 累加改成 `elapsed × K`、并把 `steps` 上限改为 `round(0.05 × K / dt)` | 【推断】见 §4.6 风险，属于改代码，当前任务禁止 |

### 4.4 gateway / delivery 的 `tick_period_s=0.1` 与腿超时 `240 s` 能否按比例缩放

【事实】`C:\...\TeachingKit\student\ros2\src\restaurant_delivery_student\config\delivery.yaml`

```yaml
L18: tick_period_s: 0.1
L23: leg_timeout_s: 240.0
L24: mission_timeout_s: 700.0
```

【事实】`.../restaurant_delivery_student/delivery_node.py`

```python
L69:        self.flow = MissionFlow(param('handoff_s', 1.5), param('leg_timeout_s', 240.0), param('mission_timeout_s', 700.0))
L106:       self.create_timer(float(param('tick_period_s', 0.1)), self.tick, clock=self.wall_clock)
```

【事实】`wall_clock` 为 `RosClock(clock_type=ClockType.STEADY_TIME)`；超时判据 `.../delivery_legs.py`：

```python
L129:        if now - self.started_at >= self.mission_timeout_s:
L131:        elif self.stage in NAVIGATION_STAGES and now - self.stage_started >= self.leg_timeout_s:
L132:            self.cancel('leg_timeout', now, failed=True)
```

判定：
- 【事实】**这些时限全部基于挂钟（STEADY_TIME），与 `physics_time` 无关**，也与 Unity 倍速无关；
- 【推断】`tick_period_s` 只影响判定粒度（0.1 s 一次），把它调小（如 0.05）只会让超时判定更精细，**不会让机器人更快**；
- 【推断】单独放大 `leg_timeout_s` 能给机器人更多墙钟时间，但会与验收口径冲突：`TeachingKit\contracts\ROS2_DELIVERY_CONTRACT.md L168` 明确"单腿 240 s、整任务 700 s、交接 1.5 s … **Unity 不强制单腿/整任务时限**"，即技术上调得动，但改了就属于变更验收标准，需与教师/评分口径确认后才能算有效数据；
- 【推断】在物理不加速的前提下"等比缩放 tick 与 240 s"是零收益的：分子分母同步变化，机器人单位墙钟时间走过的距离不变。

### 4.5 可行的"安全提速"清单（不改任何代码即可执行）

| 优先级 | 手段 | 可行性 | 依据/代价 |
|---|---|---|---|
| 1 | **保持营业倍速 1×**，避免业务侧过载 | 立即可做，零代价 | §5 |
| 2 | 停掉业务派单以独占命令行通道（教师空场 Go2 模式） | 需要改 1 行代码（`RestaurantRobotModeContract.cs L25 return false → true`），**当前只读约束下不可执行** | App Agent 已完成核查 |
| 3 | 先用"纯转向"把 `yaw_gain` 稳定性问题解决（回退 0.04 或 0.2 重建 motion 镜像） | 属改代码/重建镜像，非本任务范围 | 已有现场数据 |
| 4 | 若必须缩短单腿耗时：优化路径（减少拐点、缩短起点到桌位的半径）而非拉时间尺度 | 改业务/数据集，中等代价 | 【推断】距离是唯一硬约束（0.1 m/s 上限） |
| 5 | 让物理"超实时"（改 node.py 加速因子 K） | 技术可行但是**高风险**，且当前禁止 | §4.6 |

### 4.6 为什么"物理超实时"是高风险项（推断，附依据）

若把 `node.py` 改为 `accumulator += elapsed × K`：
- 【事实基础】发布定时器仍是墙钟 0.05 s（node.py L46），物理变 K 倍后，**每 0.05 物理秒才收到一帧观测**，等价物理视角的观测频率下降 K 倍；
- 【推断】控制器裕度本来就紧（`kp=80, kd=3`，analytic.py L24；现场已出现 0.056 m 落足点偏移即倒地），观测稀疏化会进一步放大失稳概率；
- 【推断】`leg_timeout` 240 s 是按墙钟计，物理 K 倍后 240 s 墙钟约等于 240K 物理秒，超时几乎不可能触发，**会把"跑不完"伪装成"跑得完"**，污染试验记录；
- 【推断】翻转量：`physics_time` 会与墙钟严重偏离，NDI / 事件时间戳（`ElapsedSimulationSeconds`，Simulator L698-700）对不齐，录像与日志无法互证。

---

## 5. Q5：倍速提高对 B 线验收的具体影响

验收口径（前提）：到达判定 ≤ 0.85 m、零碰撞、单腿 `leg_timeout` 240 s（墙钟）。

| 场景 | 对验收的影响 | 性质 |
|---|---|---|
| 营业倍速 4× 及以上 | 顾客进店 / 点餐 / 备餐 / 营业时钟按 4× 推进，派单需求 4 倍增长；机器人速度不变 → 队列堆积（`maxQueueSize=10`）、单腿 240 s 内更难完成 → `leg_timeout` 更频繁 | 【事实+推断】业务端事实、超时后果为推断 |
| 订单堆积 | 队列满后新顾客被丢弃或阻塞，进店判定使用初始化时的 `queue_cap`，运行态改 `maxQueueSize` 无效（App Agent 已核查） | 事实 |
| 到达判定 ≤0.85 m | 判定用距离，`EvaluateArrival(dt)` 的 `dt=unscaledDeltaTime`（L778/L784），倍速不改变判定阈值与几何 | 【事实】阈值不变；【推断】但因为订单更密，机器人被反复指派新任务，轨迹更难收敛到同一桌位 |
| 零碰撞 | 【推断】风险不变或略升：机器人侧物理未变，但改派频率升高会打断正在收敛的接近段，接触概率上升 | 推断 |
| `physics_time` 与事件时间戳 | 【事实】`/clock` 若启用，其值来自 `ElapsedSimulationSeconds`（scaled），会被倍速放大；`delivery` 却用挂钟（STEADY_TIME, use_sim_time=False）→ 两套时间轴不一致 | 事实+推断 |
| 32× | 【事实】作者注释与测试都指出受 `Time.maximumDeltaTime`（0.333 s/帧）限制，实际达不到 32×（RestaurantSpeedControls L36-39；CustomerFrameTest L41/L59） | 事实 |

**对你最关心的那条假设的直接回答**：是的——**只加速业务层而不加速物理，必然导致订单堆积与更频繁的 `leg_timeout`**。因为：
1. 业务时钟被放大（Simulator L695-704、L729），派单需求按倍速增长；
2. 物理被钳制为实时（node.py L91-93），机器人单位墙钟时间能走的物理距离不变（`vx ≤ 0.1 m/s`）；
3. 超时判据是墙钟 240 s（delivery.yaml L23 + delivery_legs L131）。

三者叠加 → 需求端加速、供给端不变、宽容度不变 → 失败率单调上升。

---

## 6. 事实 / 推断分栏（速查）

**读到的事实（可直接引用）**
1. 营业倍速 UI 仅一处：`RestaurantSpeedControls.cs L30`，档位固定 `{1,2,3,4,8,16,32}`（`SpeedControl.cs L15`）。
2. 生效落点唯一：`Time.timeScale = settings.TimeScale × Speed.Effective`（`RestaurantSimulator.cs L49、L270、L659、L695`）。
3. 退出时恢复原值（`Simulator L775-779`）。
4. `Time.fixedDeltaTime`、`Time.maximumDeltaTime` 均**未被写入**（全量检索无命中；后者仅注释提及）。
5. Unity 机器人桥接、任务计时、相机采集全部使用 unscaled / realtime（`RestaurantPossessedGo2.cs L345、L567、L589、L737、L778、L786`）。
6. MuJoCo 由容器内 `create_timer(0.002, …, STEADY_TIME)` + `time.monotonic()` 驱动（`node.py L43、L45、L46、L86-87`）。
7. 物理被钳制实时：`accumulator = min(accum+elapsed, 0.20)`，`steps = min(int(accum/dt), round(0.05/dt))`（`node.py L91、L93`）。
8. `control_decimation = 5`、`kp=80`、`kd=3` 写死在 `analytic.py L24`，不在 `go2.json`。
9. `physics_dt = 0.002`、`settle_seconds = 2.0`（`go2.json L3、L6`）。
10. delivery 用挂钟：`wall_clock = RosClock(STEADY_TIME)`，`tick_period_s=0.1`、`leg_timeout_s=240.0`、`mission_timeout_s=700.0`（`delivery_node.py L106`、`delivery.yaml L18/L23/L24`），且 `use_sim_time=False`（`test_delivery_node.py L164`）。
11. 合同写明单腿 240 s / 整任务 700 s 为参考默认，**Unity 不强制**（`ROS2_DELIVERY_CONTRACT.md L168`）。
12. 项目内不存在"仿真倍速"独立开关（"倍速"字样全项目仅 1 处）。

**推断（需运行验证，不可当结论写进试验记录）**
1. 营业倍速对 B 线配送成功率只有负作用，且倍速越高失败率越高。
2. `physics_dt` / `control_decimation` 调整改善的是 CPU 余量与数值稳定性，不改变"1 物理秒 = 1 墙钟秒"。
3. `leg_timeout` 放宽能"缓解"超时，但属于验收口径变更。
4. 改 `node.py` 实现超实时会导致观测稀疏化、控制器失稳概率上升、时间戳互证失效。

---

## 7. 证据索引（文件绝对路径）

| 层 | 文件 | 关键行 |
|---|---|---|
| 倍速 UI | `C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\Assets\Scripts\Runtime\TeachingKit\RestaurantSpeedControls.cs` | 18-39 |
| 倍速状态 | `...\Assets\Scripts\Core\TeachingKit\SpeedControl.cs` | 5-9、15、19、24、54-57、72-87 |
| 时间缩放 | `...\Assets\Scripts\RestaurantSimulator.cs` | 20、47-50、218-229、269-274、650-660、694-704、729、736-738、775-779、794 |
| 参数夹取 | `...\Assets\Scripts\Runtime\RestaurantRuntimeSettings.cs` | 27、31 |
| 机器人桥接 | `...\Assets\ROS2Training\Runtime\RestaurantPossessedGo2.cs` | 345、567-568、589-599、737-748、777-787 |
| 话题常量 | `...\Assets\ROS2Training\Runtime\Go2MujocoProtocol.cs` | 9-11 |
| 物理配置 | `C:\...\TeachingKit\student\ros2\motion\config\go2.json` | 3-6 |
| 控制器参数 | `C:\...\TeachingKit\student\ros2\motion\motion\analytic.py` | 24 |
| 物理步进 | `C:\...\TeachingKit\student\ros2\motion\motion\physics.py` | 78、80、91、198-217、236、248-253 |
| 节点时钟 | `C:\...\TeachingKit\student\ros2\motion\motion\node.py` | 43、45、46、85-98 |
| 配送时限 | `C:\...\TeachingKit\student\ros2\src\restaurant_delivery_student\config\delivery.yaml` | 18、23、24 |
| 配送节点 | `C:\...\restaurant_delivery_student\restaurant_delivery_student\delivery_node.py` | 69、106 |
| 配送状态机 | `C:\...\restaurant_delivery_student\restaurant_delivery_student\delivery_legs.py` | 40-43、129-132 |
| 合同口径 | `C:\...\TeachingKit\contracts\ROS2_DELIVERY_CONTRACT.md` | 47、168、300-301 |

（`C:\...` 均指 `C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT`）

---

## 8. 对 B 线第二天的直接建议（不含任何文件改动）

1. **不要用营业倍速做 B 线提速**：它只放大需求端，物理被实时锁定，必然抬高 `leg_timeout` 与碰撞概率。
2. 当前首要矛盾不是时间尺度，而是**机器人在 `yaw_gain=1.2` 下起步即倒地**（`fault_latched=fallen_or_body_collision`、`generation` 由 7 涨到 180）。时间尺度层面的调参对这个问题零收益。
3. 在解决站立问题前，任何"提速"讨论都无意义；建议先按既定方向回退 `yaw_gain` 复测纯转向，再跑配送闭环。
4. 试验记录中应写明：`physics_time` 与墙钟在正常状态下近似 1:1（node.py L91/L93 的实时钳制），这是解读所有腿耗时数据的前提。
