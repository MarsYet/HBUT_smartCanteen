# ROS2 送餐作业接口契约（考核线 B）

状态：v1（2026-11-03），2026-11-11 修订为两道题共用一个后端（§8）。适用对象：附身一只送餐机器狗（Unity Go2），按所选题目允许的输入（§8）用 ROS2 把餐送到桌。
对应骨架：`TeachingKit/student/ros2/`（构建与运行见该目录 README）。

本文只写接口：话题、消息格式、单位、频率、限制、评估规则、可用/禁用输入。没有任何算法建议或调优参数。
**两道题**（题一 `prior_lidar`：视觉 + LiDAR + 先验地图；题二 `vision_only`：纯视觉）共用 §1–§7 的同一个后端、同一套话题和同一个会话握手，唯一的差别是 §8 的允许输入。
凡标注“待确认”的条款，是代码里查不到确定依据的地方，由课程组核定后另行通知。

## 1. 总览

```
 Unity 模拟器 ──ROS-TCP (127.0.0.1:12100)──▶ ros_tcp_endpoint ──┐
   相机图像 / CameraInfo / 仿真 /clock / 会话握手 session、ready    │ ROS2, 域 45（见 §10）
   任务 mission / 评价 evaluation / 复位 reset                   ▼
   ◀── 会话握手 layout/navigation_status ──────── ┌─ 学生节点（你实现：感知→定位→规划→控制）
 MuJoCo 运动容器 ──LiDAR ranges/cloud/status/attitude、motion_status──▶│
   (预构建镜像)   ◀──/go2/simulation/command──┐                       │ /go2/training/status（速度请求+心跳）
                                              └── 指令网关 ◀──────────┘ /go2/training/task（当前腿）
 Dashboard（只读 HTTP）订阅以上话题用于观察                              /go2/training/mission/status
```

要点：
- 你的节点不直接写 `/go2/simulation/command`。你在 `/go2/training/status` 里给出**速度请求**，指令网关（学生包里提供）按会话身份、速度限制和运动就绪状态生成 `/go2/simulation/command`。网关格式见 §5.4。
- Unity 判断“到没到”：你上报 `state:"arrived"`，Unity 等待 1.5 s 后用**仿真真值距离**评估（§7）。你不能、也不需要自己知道真值。
- 全部 JSON 话题的类型都是 `std_msgs/msg/String`（UTF-8 JSON，对象，不含 NaN/Infinity）。
- 后端始终发布全部传感器话题（包括 LiDAR）；题二只是不许你的节点订阅其中的 LiDAR（§8）。
- Unity 在会话握手（§5.5）完成之前不派单。两道题都必须握手；骨架已实现（`handshake.py`）。

## 2. 附身语义（运营模式中的一只狗）

实现：Unity `PossessedDeliveryRouter`（派单/回退）+ `RestaurantPossessedGo2`（本契约的话题端）。运营场景（`Restaurant-Operations`）左上角“运行模式”选“ROS2 仿真模式”即启用；没有单独的 ROS2 场景。

> **2026-11-08 起（ROS2 仿真模式 = 独占）**：启用后自动送餐车队收回（空闲的狗立即消失，正在送的狗送完这一趟回厨房后消失），场上只剩附身狗，**所有单都派给它**，按出餐先后排队；启用时已在车队排队、还没有狗出发去送的单也转给它。超时或失败的单回到附身狗的队列队首继续等它，不会由别的狗代送（2026-11-10 起没有“回交自动车队”的共享路由）；附身狗不可派的桌（无 marker）上的单直接失败（`NoServiceableRobot:Ros2TableNotServable`）。切回自动运营模式时车队恢复，排队中的单原样交还车队。

- **附身狗是新增的一只**，不占 `plan.robots`（自动车队上限）名额：`robot_id = "go2-ros"`，启用时出现在厨房取餐点（marker 49 停靠点），姿态只由 MuJoCo `render_state` 驱动；运动会话就绪前它只是静止的模型（无碰撞、不挡自动狗的导航）。
- **派单规则**（Unity 决定，学生栈不能选单）：附身期间，附身狗空闲（没有持有的单、上一任务已结束）时，**下一张出餐完成、进入送餐队列的单**派给它，前提是该桌有可派的 marker（见下）；同桌在交餐前新到的单并入同一任务一起交付；其余单按出餐先后排队等附身狗。附身狗交餐后在返回厨房（`completed`）之前不接新单。
- **可派桌**：先验地图中有停靠点（`map.json` 的 `stops.tables`）的桌都可派。运营场景使用 `restaurant_prior_v4`，17 张桌（marker 0..16）全部有停靠点，因此全部可派。`Assets/ROS2Training/Resources/PossessedGo2Settings.asset` 的 `possessableMarkers` 可再限定（空 = 不限定）。marker 编号 = 桌按 `tableId` 序数排序的下标（与 `map.json` 的 `table_id_to_marker_id` 一致）。
- 一个任务 = `{mission_id, marker_id}`：把餐从厨房（取餐点，marker 49）取到，送到 `marker_id` 对应的桌，再回厨房。由你的节点拆成三条“腿”（§6）。运动会话（`/go2/simulation/control` acquire）就绪前任务不下发，Unity 在每次建立新运动会话时先发一次 `/go2/training/reset`。
- **交餐时刻**：`delivery` 腿的到达评估成功（§7）即算送达，顾客此刻收到餐，Unity 照常记 `served` 事件，`robot_id = "go2-ros"`；返回腿只影响附身狗何时能接下一单。
- **回退**（全部由 Unity 执行，学生栈不需要做任何事来触发，也不能阻止）。该单回到附身狗队列的队首，顾客继续等待；Unity 记数据服务事件 `possession`（`kind:"robot"`, `target_id:"go2-ros"`, `state:"timeout"`），附加字段 `reason`、`table_id`、`orders`（DATA_SERVICE_API 允许额外字段）：

  | reason | 触发 |
  | --- | --- |
  | `not_connected` | 派单后 **30 s**（物理秒，`PossessedDeliveryRouter.AcceptTimeoutSeconds`）内没有接单，且 ROS-TCP 未连接 |
  | `accept_timeout` | 同上，但已连接（无订阅者、运动会话未就绪、没有发出合法的 `pickup` task 等） |
  | `task_timeout` | 派单后 `simulation.json possession.robot_task_timeout_s`（300 s，物理秒）内没有交餐；Unity 同时发 `"cancel"` |
  | `mission_failed` / `mission_cancelled` | 交餐前你上报 `stage:"failed"` / `"cancelled"`（§5.3） |
  | `link_lost` | 交餐前 MuJoCo 运动会话故障/超时或世界导出失效（如布局变更） |
  | `completed_without_handover` | 交餐前你就上报了 `stage:"completed"` |
  | `day_hard_close` | 当天到硬截止（`close_hour + hard_close_after_min`）时任务仍未交餐：Unity 发 `"cancel"`，持有的单**不**回到队列（店已打烊，这些顾客由硬截止按 `not_served` 结算），也不进入超时状态，下一天照常接单 |

  “接单” = Unity 收到该任务第一条合法 task（§5.1）。已交餐后的超时只取消任务，不再回退、不记事件。
- 回退后附身狗进入超时状态（面板显示“超时，等待 ROS2”）：直到运动会话再次就绪（ROS 已连接、MuJoCo 就绪且先验相机标定已生效，§4.1）才接下一单，避免未接入时每单都等 30 s。
- **先验路线装配**（`RestaurantPossessedGo2.AssemblePriorRig`）：`PriorCameraMount`（相机标定，§4.1）、`PriorSensorSelfFilter`（自身机体不进图像）、`PriorLocalizationLandmarks`（定位标记 18–21，§9）、`PriorNavigationLayoutBridge`（会话握手，§4.1 `/go2/training/layout/session`、§5.5）。地图目录由 `Assets/ROS2Training/Resources/PossessedGo2Settings.asset` 的 `priorMapDirectory`（学生工程中实际使用 `TeachingKit/student/ros2/prior/restaurant_prior_v4`）指定。
- **会话握手的前提**（两题相同）：Unity 只在“现场桌集合 = `map_identity.json` 的 `active_table_ids`”且运动会话就绪时发布 `/go2/training/layout/session`；不一致时面板显示“先验地图会话未发布（原因）”，握手无法完成，附身狗不接单。这是 Unity 侧对场景的校验，题二的节点不需要读这个文件。运营场景（17 桌）与 `restaurant_prior_v4` 一致；未接 ROS 时面板显示“地图已校验，等待 ROS 连接”，ROS 已连接但运动会话未就绪时显示“等待 MuJoCo 运动会话”。
- 附身狗持有运动会话期间，Unity 拒绝运营面板的桌位启停/布局变更（先验地图在会话内不变），面板显示“布局变更未提交：ROS2 先验路线正持有 MuJoCo 运动租约……”；释放附身后才能改（运动会话失效后附身狗约 5 s 内会自动重新获取，见 §9）。
- 打开/关闭附身记 `possession` `state:"bound"` / `"released"`；关闭时持有的单静默回交车队并向本栈发 `"cancel"`。
- 右侧“模式状态与操作”面板显示：未连接 / 已连接 / 执行中 / 超时，等待 ROS2，以及派单、送达、超时计数、排队单数和 ROS/MuJoCo 细节。
- 任务状态（§5.3）是你向 Unity 回报进度的唯一通道。

## 3. 坐标系、单位、时间

- 单位：米、秒、弧度；速度 m/s、rad/s。
- 机器人本体 `base`：x 前、y 左、z 上（ROS 约定）。
- 先验地图坐标系 `map`（`map.json` 的 `frame_id`，仅题一使用）：单位米，z 向上，边界 `[x_min,y_min,x_max,y_max]`；停靠点 `stops.pickup` 与 `stops.tables["<marker>"]` 给出 `xy` 与朝向 `yaw`（弧度）。`map.json` 与 Unity 场景坐标的对应关系见该文件 `provenance`，学生不需要使用 Unity 世界坐标。
- 相机光学坐标系 `go2_camera_optical`：+x 右、+y 下、+z 前（ROS optical 约定）。
- LiDAR 坐标系 `utlidar_lidar`：x 前、y 左、z 上。
- 传感器和任务用仿真时间。运动容器的 `physics_time` 和标准 JointState/Imu 用自 acquire 开始计数的局部物理时间。`/clock` 来自 Unity，**不是连续时钟**：Unity 每发布一帧相机图像时同时发布一条 `/clock`（时间戳与该帧图像相同）。因此 `/clock` 频率 = 相机帧率。LiDAR 每个新的 `/clock` 时间戳最多出一帧扫描。仿真时间可能快于或慢于墙钟；节点超时判断请用墙钟 steady timer。
- 仿真时钟回退意味着本轮重置：旧任务全部作废，需等待新的 `mission`。
- 按天营业（2026-11-07 起，运营场景）：一轮仿真包含多天。每天按营业时段开门；关门（`close_hour`）后店内还有顾客时，到 `close_hour` + `hard_close_after_min`（默认 60 分钟，营业时间）硬截止，强制结束当天。一天结束后进入日终报告/日终调参：**营业时钟暂停，但 `/clock` 仍单调递增**，指令网关与运动会话照常可控（狗可以原地停着或回厨房）。开始下一天**不重启仿真**：`/clock` 不回退、不发 `/go2/training/reset`、会话握手不因换天失效。只有开始新一轮（新的运行 ID）时 `/clock` 才从 0 重新开始，按上一条处理。

## 4. 输入话题（你订阅）

### 4.1 Unity 发来的

| 话题 | 类型 | 频率 | 内容 |
| --- | --- | --- | --- |
| `/go2/training/camera/image_raw` | `sensor_msgs/Image` | 默认 5 Hz（Unity 参数 1–15 Hz） | 前置 RGB。`encoding="rgb8"`，`step=width*3`，`frame_id="go2_camera_optical"`，`header.stamp` = 仿真时间 |
| `/go2/training/camera/camera_info` | `sensor_msgs/CameraInfo` | 与图像同帧发布 | 内参 `k`（3×3 行主序，像素），`d`，宽高，`frame_id="go2_camera_optical"`。**以实收值为准** |
| `/clock` | `rosgraph_msgs/Clock` | = 相机帧率（见 §3） | 仿真时间 |
| `/go2/training/mission` | `String` | 事件 | 任务请求，见下 |
| `/go2/training/evaluation` | `String`(JSON) | 事件 | Unity 评价事件，见 §7。参考解答用于腿的记账、自查与日志 |
| `/go2/training/reset` | `String` | 事件 | 内容 `"reset"`：本轮重置，丢弃全部任务和状态 |
| `/go2/training/layout/session` | `String`(JSON) | 2 Hz（运动会话就绪后） | 会话握手第一步（§5.5，两题都订阅）：`{"session_id","generation","robot_id","map_sha256","layout_revision","world_revision":0,"nonce":"","ready":false}`。`session_id`/`generation`/`robot_id` 与 `/go2/simulation/control` acquire 的运动会话身份相同；`map_sha256`/`layout_revision` 取自 Unity 读取的 `map_identity.json`。前提见 §2 |
| `/go2/training/layout/ready` | `String`(JSON) | 收到合法的 `navigation_status`（`startup_ready:false`）后 | 会话握手第三步：字段同 `session`，另有你发来的 `nonce`，`ready:true` |

相机几何（运营场景附身狗，Unity 实际发布；与先验文件 `prior/restaurant_prior_v4/camera_mount.json` 逐项一致，由 `PriorCameraMount` 加载并校验，不一致即不发图）：**960×960 像素、5 Hz**，垂直 FOV **100°**，光轴相对 `base` **下俯 20°**，安装在 URDF `base` 上前 0.28 m、上 0.23 m；名义内参 `fx=fy=402.768, cx=cy=480`，以每帧 `camera_info` 为准。附身狗自身机体不出现在图像中（`PriorSensorSelfFilter`）；运营者视角仍可见。相机标定未生效（文件缺失/尺寸不符/自身遮挡层冲突）时不发布图像，附身狗不接单。
上面的先验相机几何与端口 12100 是附身狗唯一的相机与端口配置。

任务消息 `/go2/training/mission`：

```json
{"mission_id": "<session_id>.mission-3", "marker_id": 5}
```

- 必填键为 `mission_id` 和 `marker_id`。仅可额外传可选布尔键 `direct_delivery`。`mission_id` 匹配 `[A-Za-z0-9_.-]{1,64}`，并以 `<session_id>.` 开头；`marker_id` 是整数 0..16（目标桌）。
- 字符串 `"cancel"`：取消当前任务。
- 同一 `mission_id` 重发视为重试，不得重复送餐。

### 4.2 运动容器发来的（MuJoCo 物理 + 射线 LiDAR）

| 话题 | 类型 | 频率 | 内容 |
| --- | --- | --- | --- |
| `/go2/training/lidar/ranges`（仅题一） | `sensor_msgs/Image` | ≤5 Hz，且每个新 `/clock` 时间戳最多一帧 | `encoding="32FC1"` 小端，9 行（第 r 行对应 profile 里 `elevation_rad[r]`，即从 −45° 到 +45°，间隔 11.25°）× 480 列（方位角从 −π 起，步长 0.75°，`azimuth_step_rad=0.01309`）。单位米。`+inf` 表示此射线在量程内无命中，`NaN` 表示未知，例如自身遮挡。参考解答不会把这两种值视作有确认净空。`header.stamp` = 触发该扫描的仿真时间，`frame_id="utlidar_lidar"` |
| `/utlidar/cloud`（仅题一） | `sensor_msgs/PointCloud2` | 同上 | 传感器局部 XYZ float32（无强度、无几何 ID），同帧、同 stamp，`frame_id="utlidar_lidar"`，至多 4320 点 |
| `/go2/training/lidar/status`（仅题一） | `String`(JSON) | 同上；出错时按周期 | `{session_id,generation,robot_id,sequence,stamp_ns,profile_sha256,ranges_sha256,available,error,scan_ms,ray_count,self_occlusion_count}`。`available:false` 或 `error` 非空时不要使用该帧 |
| `/go2/training/lidar/attitude` | `String`(JSON) | 同 LiDAR 帧 | `{session_id,generation,robot_id,stamp_ns,profile_sha256,roll_rad,pitch_rad,source}`。仅有 roll/pitch，不含 yaw/位置。两题都可用（§8），例如 LiDAR 调平、RGB 地面投影 |
| `/go2/simulation/motion_status` | `String`(JSON) | 20 Hz | 只含标志：`session_id,generation,robot_id,sequence,physics_time,physics_engine,physics_valid,standing,world_bound,dynamic_world_bound,world_revision,control_ready,controller,controller_qualified,error,fault_latched,readiness_reason`。**没有位姿、关节、速度、接触**。`control_ready` 与 `standing` 均为 true 且 `error` 为空时才可能移动 |
| `/go2/simulation/navigation_status` | `String`(JSON) | 20 Hz | 指令网关输出：`{session_id,generation,robot_id,sequence,enabled,request_id,vision_fresh,planning_fresh,motion_fresh,error}`。用来确认网关是否接受了你的心跳 |

LiDAR 传感器几何（仅题一，`prior/restaurant_front_lidar_v1/lidar.json`）：量程 0.05–20 m，相对 `base` 平移 `[0.293, 0, −0.06]` m，旋转为单位阵。这是仿真射线（理想碰撞体射线），**不是真机 L1 的扫描图样**；不保证看见没被光束采样到的缝隙、机身自遮挡方向；人物是碰撞代理体（胶囊），不是真实肢体。

QoS：相机、`/clock`、LiDAR、状态类话题按 best-effort 深度 1 订阅即可（与可靠发布者兼容）；`mission`/`evaluation`/`reset`、`layout/session`、`layout/ready` 用可靠、深度 10。

## 5. 输出话题（你发布）

### 5.1 `/go2/training/task`（`String` JSON）——声明当前腿

由你的任务逻辑在腿切换时发布一次（骨架里 `delivery_legs.py` 已实现）：

```json
{"request_id": "<mission_id>.<serial>.<leg>", "mission_id": "<mission_id>", "leg": "pickup", "marker_id": 49}
```

- 恰好这四个键。`leg ∈ {pickup, delivery, return}`；`pickup`/`return` 的 `marker_id` 必须是 49（厨房取餐点），`delivery` 的 `marker_id` 必须是任务里的桌号 0..16（不能是 49）。
- `request_id` = `<mission_id>.<serial>.<leg>`，`serial` 为 1..12 位十进制，**严格递增**（每条腿一个，从 1 开始），长度 ≤96（Unity 按 `[A-Za-z0-9_.:-]` 且 ≤96 校验；网关上限更宽，以 Unity 为准）。`mission_id` 必须以 `<session_id>.` 开头（取自 Unity 的 mission，原样使用）。同一 request_id 可重发，内容必须一致。
- 发出前，Unity 与网关都会按上述规则校验，不合格的 task 被忽略并使 Unity 记 `invalid task`。整条 task JSON 超过 2048 字符时 Unity 直接丢弃。

### 5.2 `/go2/training/status`（`String` JSON）——速度请求与心跳（至少 5 Hz，建议 10 Hz）

```json
{
  "state": "tracking", "phase": "tracking",
  "request_id": "<当前腿的 request_id；无任务时为空串>", "marker_id": 49,
  "linear_mps": 0.0, "angular_rps": 0.0,
  "image_age_s": 0.12, "model_loaded": true,
  "navigation": {"sim_time": 123.4},
  "detail": ""
}
```

字段含义与约束：

| 字段 | 要求 |
| --- | --- |
| `state` | 字符串。`"arrived"` 表示你认为已到达当前腿的停靠点（Unity 据此开始 1.5 s 交接并评估）。其余值 Unity 只显示，不使用（骨架用 `idle`/`tracking`/`arrived`/`not_implemented`/`error`） |
| `phase` | 字符串，自由说明；Dashboard 要求 `state` 与 `phase` 两个字段都存在 |
| `request_id`、`marker_id` | 必须与当前活动的 task 一致。不一致的状态被 Unity 丢弃。无任务时 `request_id:""`、`marker_id:-1` |
| `linear_mps`、`angular_rps` | 有限数。速度请求，网关会截断到 §5.4 限制并强制平移/转向分开 |
| `image_age_s` | 有限数 ≥0：你的节点当前最新图像的接收年龄（秒）。网关据此判断“视觉新鲜”；没有图像时不要发该值（网关会报错并停车） |
| `model_loaded` | **布尔，名称沿用旧字段**。网关要求它为 `true` 才认为视觉新鲜；含义是“你的感知链路已就绪”。学生骨架里它取自 `sensing.perceive()` 返回的 `Percept.ready`（默认 `False`）：只有设为 `True`，网关才放行速度。待确认：后续版本可能改名 |
| `navigation.sim_time` | 你最近收到的 `/clock` 值（秒）。网关要求它与网关自己收到的 `/clock` 相差 0–1.2 s，否则本拍作废 |
| 其余键 | 可以添加，Dashboard 只展示其中的已知字段。**整条 JSON 不要超过 4096 字符**：Unity 丢弃更长的状态（Dashboard 上限 16 KiB） |

另有可选的 `/go2/training/control_status`（`state,phase,request_id,marker_id` 四个短字段，≤4096 字节）和 `/go2/training/cmd_vel`（`geometry_msgs/Twist`，仅供 Dashboard 展示）；骨架已发布。

### 5.3 `/go2/training/mission/status`（`String` JSON）——任务状态回报

```json
{"mission_id":"...","marker_id":5,"stage":"delivery","request_id":"...","active":true,"failure":"",
 "elapsed_seconds":42.0,"completed_legs":[{"leg":"pickup","request_id":"...","marker_id":49,"elapsed":31.2}],"loaded":true}
```

- 建议 ≥2 Hz 持续发布。`stage ∈ {idle, pickup, loading, delivery, unloading, return, completed, failed, cancelled}`。
- Unity 只读取 `mission_id` 与 `stage`：`delivery`/`unloading` 阶段显示托盘餐品；`completed` 结束任务（附身狗可接下一单）；交餐前的 `failed`/`cancelled` 让该单回退（§2：回到附身狗队列队首，`reason` 为 `mission_failed`/`mission_cancelled`）；`mission_id` 必须等于当前派发的任务。（一单 `failed`/`cancelled` 后，只结束该单；运行仍在营业时可继续自动派单。）
- 阶段顺序固定：`pickup`（去 49）→`loading`（原地交接，参考 1.5 s）→`delivery`（去桌）→`unloading`（交接 1.5 s）→`return`（回 49）→`completed`。每个导航阶段有且只有一个活动 task；`loading`/`unloading` 期间不要上报 `arrived`。
- 参考任务时限（骨架 `config/delivery.yaml` 的默认值）：单腿 240 s、整任务 700 s、交接 1.5 s，超时应上报 `failed`。Unity 不强制单腿/整任务时限；运营场景只强制 §2 的接单 30 s 与交餐 `robot_task_timeout_s`（300 s）。

### 5.4 `/go2/simulation/command`（由指令网关发布，格式即最终运动指令）

你不直接发布，但 Unity、运动容器和 Dashboard 都以这个格式为准：

```json
{"session_id":"s1","generation":1,"robot_id":"go2","sequence":42,"request_id":"s1.mission-3.1.pickup","vx":0.08,"vy":0.0,"wz":0.0}
```

- 会话身份 `session_id`（`[A-Za-z0-9_.-]{1,64}`）、`generation`（非负整数）、`robot_id` 由 Unity 在 `/go2/simulation/control` 的 `acquire` 里下发；运动容器只接受与当前会话完全一致的指令，`sequence` 严格递增。会话释放/换代后旧指令全部失效。
- 限制（运动容器当前合格控制器的窄限制，覆盖更宽的通用线上限）：
  - `vx ∈ [0, 0.1]` m/s，**只能前进**；`vy = 0`；`wz ∈ [−0.2, 0.2]` rad/s；
  - **平移与转向分开**：|wz| > 0.01 时 `vx` 被强制为 0（先转后走）；组合运动、倒退、横移被拒绝；
  - 本地接收超时 ≥0.5 s 则期望速度归零（站稳不倒）；会话未就绪时全部归零。
- 网关还会在以下情况把指令置零：没有活动 task、你的 `status` 心跳超过 0.4 s 未更新、视觉不新鲜（`image_age_s` 过大或 `model_loaded=false`）、运动状态超过 0.35 s 未更新或未就绪、`/clock` 停滞。

### 5.5 `/go2/training/layout/navigation_status`（`String` JSON）——会话握手（两题都必须做）

Unity 只有在握手完成后才派单（附身狗就绪 = ROS 已连接、物理就绪、相机标定生效、会话已发布，且你最近一条合法的 `navigation_status` 带 `startup_ready:true`）。骨架 `handshake.py` + `delivery_node.py` 已实现，每个 tick（默认 10 Hz）发布一次，学生不需要自己写。

```json
{"session_id":"<session>","generation":3,"robot_id":"go2-ros","map_sha256":"<64 位小写十六进制>","layout_revision":1,
 "nonce":"<32 位小写十六进制>","startup_ready":false}
```

1. Unity 以 2 Hz 发 `layout/session`（§4.1）。你的节点绑定该会话（`session_id`、`generation`、`robot_id`），生成新的 `nonce`，在 `navigation_status` 里回报会话身份、`map_sha256`、`layout_revision`、`nonce` 和 `startup_ready:false`。
2. Unity 校验：`session_id`/`generation`/`robot_id` 等于当前运动会话，`map_sha256`/`layout_revision` 等于它读取的 `map_identity.json`，`nonce` 为 32 位小写十六进制。不合格的消息被忽略。合格且 `startup_ready:false` 时，Unity 在 `layout/ready` 回显会话身份、`map_sha256`、`layout_revision`、`world_revision` 和你的 `nonce`，并置 `ready:true`。
3. 你的节点收到与当前会话、`nonce` 和 `world_revision` 都一致的 `ready` 后置 `startup_ready:true`，此后持续发布。Unity 的就绪状态跟随最近一条合法消息的 `startup_ready`：发 `false` 会让附身狗暂停派单，直到再次确认。
- **题一**：节点先比对 `layout/session` 的 `map_sha256`/`layout_revision` 与自己加载的 `prior/restaurant_prior_v4/map_identity.json`，不一致就不绑定（地图不是当前场景的）。
- **题二**：不读任何地图文件，`map_sha256`/`layout_revision` 只作为会话标识从 `layout/session` 原样回显。
- 新的运动会话（新的 `session_id` 或更大的 `generation`）要重新握手；旧会话身份不再接受。收到 `reset` 或 `/clock` 回退时，骨架换新 `nonce`、置 `startup_ready:false`，等待 Unity 再次确认。会话变更时，`mission_id` 不以新 `session_id.` 开头的进行中任务被取消。

## 6. 任务流程（谁做什么）

0. 会话握手（§5.5）完成后，附身狗才进入可派单状态。
1. Unity 发 `mission {mission_id, marker_id}`。
2. 你的节点发 task `pickup`(49) → 导航 → 上报 `arrived` → Unity 评价并发 `evaluation` 事件。
3. 事件显示 `arrival` 且 `success=true` 才算该腿完成；进入 `loading`，1.5 s 后发 `delivery` task（桌号）→ 同样流程 → `unloading` → `return`(49) → `completed`。
4. 任意腿出现 `collision` 事件（同 request_id）、`arrival` 且 `success=false`、超时，或收到 `cancel`/`reset`：任务进入 `failed`/`cancelled`。
5. `direct_delivery:true` 从 `delivery` 开始。收到成功交餐的独立评价后结束该任务，无取餐和回航腿。骨架 `delivery_legs.py` 已实现两种记账流程。
6. 营业时段之外（日终报告、日终调参、当天尚未开门）Unity 不下发新任务。硬截止时（§3）Unity 对进行中的任务发 `"cancel"`，未完成的送餐请求按 `day_hard_close` 计为失败；你的节点按第 4 条进入 `cancelled`，等待下一天的新 `mission`。

## 7. 评估规则

评估在 Unity 内使用仿真测量，结果通过评价事件发布。

- **到达判定**：你上报 `state:"arrived"` 且 `marker_id`/`request_id` 与活动 task 一致后，Unity 等待 1.5 s（交接；运营场景按物理秒计，不随 Unity timeScale 缩放），然后取机器人与**目标停靠点**（桌：该桌的服务位 `robotServiceStop`；厨房：取餐点 `kitchenPickupPoint`）的**水平距离**；距离 ≤ **0.85 m** 为成功。先验地图 `stops[...].unity_arrival_acceptance_m = 0.85` 与此一致。每条腿只评估一次；失败的到达不会清除目标，Unity 的 `state` 显示 `evaluation rejected distant arrival`，任务按 §6 失败。
- **评价事件** `/go2/training/evaluation`（`String` JSON）：`{event, episode, marker_id, success, request_id, mission_id, leg, arrival_distance_m, collision_frames, collision_contacts, dynamic_collision_contacts, path_travelled_m, elapsed_seconds, successful_handoffs, ...}`。`event ∈ {arrival, collision, reset}`。
  - `arrival_distance_m` 在 arrival 事件中是实测评估距离。其他事件用 `-1`。碰撞事件也可报告 `collision_label`。参考解答只把这个字段用于显示、日志和事后分析。
- **碰撞**：机器人胶囊体（高度约 0.35–0.65 m、半径 0.33 m）与非地面、非机器人的实体（家具、人、动态障碍）重叠记一次接触；Unity 发 `collision` 事件，`collision_frames`/`collision_contacts` 计入到达事件。参考任务逻辑（骨架）把碰撞当作失败，**最终成绩如何计碰撞——待确认**。
- **参考解答与学生骨架的到达判定不同**（键集合与类型校验一致，判定语义不同）：参考解答的任务逻辑要求 arrival 事件 `success:true` 且整数 `collision_frames == 0` 才算该腿到达；`collision` 事件要 `mission_id` 与 `leg` 都匹配当前腿且 `collision_frames > 0` 才判失败。学生骨架（`delivery_legs.py`）只按 `request_id` 匹配：同 `request_id` 的任何 `collision` 事件即判失败，`success:true` 即算到达，不检查 `collision_frames`。骨架可按需修改，Unity 发出的事件对两者相同。
- **送达时延**：事件可包含 `elapsed_seconds` 和 `path_travelled_m`；成绩是否使用及权重待确认。
- 一次成功送餐 = 一个任务完成且三条腿都成功（`completed`）。`successful_handoffs` 不是送餐次数：它是跨任务累计的计数，每次到达评估成功（pickup、delivery、return 各算一次）加 1。

## 8. 两道题与允许输入

两道题共用 §1–§7 的同一个后端（运营场景附身狗、ROS-TCP 12100、ROS 域 45、MuJoCo 运动 + 射线 LiDAR、指令网关、Dashboard）、同一套话题和同一个会话握手（§5.5）。**两题唯一的差别是下面的允许输入表。** 本节是两道题允许输入的唯一定义，其他文档只引用本节。

| 题 | 节点参数 `scheme` | 题面 | 启动（目录 `TeachingKit/student/ros2/`） |
| --- | --- | --- | --- |
| 题一（较易） | `prior_lidar`（默认） | 视觉 + LiDAR + 先验地图：用前置 RGB、LiDAR 和 §9 的先验地图把餐送到桌 | `docker compose up -d --no-build` |
| 题二（较难） | `vision_only` | 纯视觉：没有地图、不用 LiDAR，靠场景分割、目标检测等视觉方法把可通行路面和目标号牌检出来，把餐送到桌 | `docker compose -f compose.yaml -f compose.vision-only.yaml up -d --no-build` |

### 8.1 允许输入表

| 输入 | 题一 `prior_lidar` | 题二 `vision_only` |
| --- | --- | --- |
| 前置 RGB `camera/image_raw`、`camera/camera_info`、仿真 `/clock` | 可用 | 可用 |
| 相机标定 `camera_mount.json`（内外参；学生仓库 `sensors/`，与 `prior/restaurant_prior_v4/` 中的同名文件内容相同） | 可用 | 可用（容器内只有 `/sensors/camera_mount.json`） |
| 场景设施：桌号牌 0..16、厨房号牌 49 的外观与安装几何（§8.3） | 可用 | 可用 |
| LiDAR 测量：`lidar/ranges`、`/utlidar/cloud`、`lidar/status`，以及 LiDAR profile `prior/restaurant_front_lidar_v1/` | 可用 | **禁用**：不得订阅、不得读取（后端照常发布） |
| roll/pitch（`lidar/attitude`，只有这两个分量） | 可用 | 可用 |
| 先验地图 `prior/restaurant_prior_v4/`：`map.json`、`localization_landmarks.json`、`furniture_ownership.json`、`map_identity.json`、`manifest.json`、定位标记图案 | 可用（§9） | **禁用**：不得读取。握手里的 `map_sha256`、`layout_revision` 只从 `layout/session` 原样回显（§5.5） |
| 自身速度指令及其积分（你在 `status` 里请求的速度、网关发出的 `/go2/simulation/command`，可积分成位姿，即航位推算；它们是指令，不是仿真真值） | 可用 | 可用 |
| 离线训练的感知模型（分割、检测等，自己采数据、自己训练） | 可用 | 可用 |
| 离线建好的环境地图（含视觉地标图、占据栅格；跨运行保存、下次再加载的也算） | 视同先验，可用，报告中注明来源 | **禁用**：只能在本次运行中在线建图 |
| 任务与就绪：`mission`、`reset`、`motion_status`、网关 `navigation_status`、会话握手话题（§4.1、§5.5）；`evaluation` 只用于任务记账和自查，不作导航输入 | 可用 | 可用 |
| 真值与反推几何（§8.2） | 禁用 | 禁用 |

说明（非规范性）：纯指令积分会随时间漂移，建议与观测融合；题一的参考解答自己不使用指令积分，这只是说明，不限制学生。

### 8.2 两题都禁用的底层数据

- 障碍物、家具、人物/顾客的位姿或语义真值（包括 Unity 场景坐标、NavMesh、碰撞体列表）；
- 机器人 root 位姿/yaw、高度、IMU 数据本体、关节状态、世界几何、接触信息，包括这些话题：`/go2/simulation/render_state`、`/go2/simulation/joint_states`、`/go2/simulation/imu`、`/go2/simulation/control` 里的 `initial_position`/`world`、`/go2/simulation/world_update`；
- 深度图、仿真给出的里程计与 TF 真值；
- `/go2/training/evaluation` 里的 `arrival_distance_m` 等评价字段；
- 以 Unity 场景文件、Docker 镜像、MuJoCo XML 反推出的几何。

学生 Dashboard 和节点在同一个实验 ROS 域，可查看底层数据以便调试，但不得接入算法。

### 8.3 场景设施（两题共用）

- 桌号牌：每张可派桌旁一块双面方牌，牌面 0.24 m × 0.24 m，贴该桌 marker id（0..16）的 ArUco `DICT_4X4_50` 图案；牌面中心位于该桌机器人服务停靠点（§7 到达评估的目标点）朝桌子方向内收 0.45 m 处，比停靠点高 0.65 m。
- 厨房号牌 49：同样的双面方牌，在厨房取餐点旁，中心比取餐点高 0.65 m、水平偏离取餐点 0.65 m。
- 定位标记 18–21 由 Unity 放置（§9）。题二可以看见它们，但标记位置文件 `localization_landmarks.json` 属于先验地图，不可用。

### 8.4 约束方式与验收

- 骨架按 `scheme` 决定订阅：题二不订阅 LiDAR 测量话题（`lidar/ranges`、`/utlidar/cloud`、`lidar/status`）、不读任何地图文件，`prior_map` 参数恒为 `{}`；`scheme` 取其他值、或题二同时设 `subscribe_lidar_cloud: true`，节点启动即报错。题二的 compose overlay 不挂载 `prior/`（容器内 `/prior` 为空），只挂载 `sensors/`。你自己加的节点同样受本表约束。
- 验收口径（两题相同）：到达以 Unity 的到达评估为准（§7，≤0.85 m）；零碰撞（该任务没有 `collision` 事件）；一次成功送餐 = 任务 `completed`（§7）。提交时附上每个自己的 ROS 节点的 `ros2 node info <节点名>` 输出作为订阅图证据：题二的订阅里不得出现上面三个 LiDAR 测量话题。报告注明实际用了本表中的哪些输入。
- 两题的分值权重和题二的合格线由任课教师确定：【待任课教师填写】（见 `PROJECT_KICKOFF.md` §4.4）。

## 9. 允许使用的先验知识（仅题一）

本节文件只有题一可用（§8）。题二只能用相机标定 `TeachingKit/student/ros2/sensors/camera_mount.json`（容器内 `/sensors/camera_mount.json`，与下表 `restaurant_prior_v4/camera_mount.json` 内容相同），题二的容器里没有 `/prior/`。

位于学生仓库 `TeachingKit/student/ros2/prior/`（题一容器内 `/prior/`）：

| 文件 | 内容 |
| --- | --- |
| `restaurant_prior_v4/map.json` | **运营场景（附身狗）用的先验**。离线标定地图：边界、可行走多边形、静态障碍多边形（含高度范围）、桌/取餐标记的 3D 角点（`markers`）、停靠点 `stops`、走廊图 `corridors`、桌号到标记号 `table_id_to_marker_id`、规划包络 `planning_envelope`（机器人半径、余量）、相机安装 `camera_mount`、定位标记目录 `localization_marker_catalog`。dense56 布局 17 张桌全部启用（`active_table_ids` 17 个，`stops.tables` 0..16，障碍 339 个 = 场景 38 + 桌椅 301），几何与运营场景 `Restaurant-Operations` 一致。 |
| `restaurant_prior_v4/camera_mount.json`、`localization_landmarks.json`、`furniture_ownership.json`、`map_identity.json`、`manifest.json` | 相机外参、定位用 ArUco 标记（id 18–21）位置、家具归属、地图版本哈希；`manifest.json` 写明来源场景、布局与生成时间 |
| `restaurant_prior_v4/aruco_4x4_50_18…21.png` | 定位标记图案（字典 `DICT_4X4_50`） |
| `restaurant_front_lidar_v1/lidar.json`、`identity.json` | LiDAR 与前置相机 profile（话题、frame、波束布局、量程） |

不提供任何训练好的模型（`.onnx` 等）。桌面上的桌号标记 id 0..16、厨房标记 49，见 `map.json` 的 `markers`；运营场景在启用附身时由 Unity 放置同样的桌号牌（marker 0..16、49）。附身狗用 `restaurant_prior_v4`，`stops.tables` 覆盖 marker 0..16。`localization_landmarks.json` 的定位标记 18–21 由 Unity 在运行时放置（`PriorLocalizationLandmarks`：附身狗启用时），位置、朝向、尺寸与该文件一致；其中 21 号归属桌 `dense-central-1-0`，该桌停用时隐藏。
地图在运行期间可能与现场有差异（可动椅子、人群）：地图是先验，不是真值。运营模式下的桌位启停不会让正在使用的 `map.json` 过期：
- 附身期间不能调桌：附身狗持有 MuJoCo 运动租约时（租约失效后约 5 s 内自动重新获取，所以实际上是整个附身期间），Unity 拒绝桌位/座位启停并回滚，日终调参面板显示“布局变更未提交：ROS2 先验路线正持有 MuJoCo 运动租约，先验地图在会话内冻结，不能调整桌椅……”。要调桌，先把左上角“运行模式”切回“自动运营模式”释放附身狗（切换布局预设同样要求先释放），调整后再切回“ROS2 仿真模式”；重新附身时 Unity 按调整后的现场导出物理世界并建立新的运动会话。
- Unity 发布会话前比对的是当前布局预设的全部桌位（`map_identity.json` 的 `active_table_ids`），不是各桌的启用状态，所以逐桌启停后会话照常发布。停用桌的家具在 `map.json` 中仍是静态障碍（偏保守）；停用桌没有顾客，不会有送往它的单。
- 学生版地图随学生仓库发布（`prior/restaurant_prior_v4`），运行中不会更新；换成桌集合不同的布局预设需要对应的新版先验地图（§11 第 12 条）。

## 10. ROS 域与网络

- 五个服务在同一个本地 Compose 网络，使用 ROS 域 `45`。两道题的后端服务（`unity-bridge`、`motion`、`gateway`、`dashboard`）完全相同；题二的 `compose.vision-only.yaml` 只改 `student` 服务的挂载和 `scheme`。Unity TCP 和 Dashboard HTTP 默认只绑定宿主回环。可直接查看和修改公开的支撑代码。
- 附身狗连 `127.0.0.1:12100`（`Assets/ROS2Training/Resources/PossessedGo2Settings.asset` 的 `rosPort`；先验路线的 `PriorNavigationLayoutBridge` 只在 12100 上发布地图会话）。学生 `compose.yaml` 的 `STUDENT_UNITY_PORT` 默认 12100，与附身狗一致，不需要改。Dashboard 默认 `http://127.0.0.1:18190/`。
- 运动容器使用课程组预构建的镜像 `hbut-ros2-motion:student-v1`（获取方式由课程组通知），学生工程带有可编辑的运动源码和构建脚本。

## 11. 待确认汇总

1. ~~主运营场景实际发布的相机分辨率~~：已定，附身狗采用先验标定 960×960、5 Hz、垂直 FOV 100°、下俯 20°（§4.1），与 `camera_mount.json` 一致。
2. ~~附身未接入的超时秒数与回退细节~~：已定（§2：接单 30 s、交餐 `robot_task_timeout_s`=300 s，事件 `possession` state=timeout + reason）。
3. 碰撞与送达时延如何计入成绩；单腿 240 s / 整任务 700 s 不由 Unity 强制（§5.3）。
4. ~~学生版 roll/pitch 接口~~：随运动容器的同帧姿态话题发布（§4.2、§8）。
5. `model_loaded` 字段是否保留旧名。
6. 变更布局后的先验地图需匹配当前桌集合。附身狗持有物理租约期间，Unity 拒绝布局变更（§2）。
7. 运动镜像的发布方式（标签为 `hbut-ros2-motion:student-v1`，见 §10）。
8. ~~早期先验（v3，学生包已不再提供）只覆盖 marker 0..7 的停靠点~~：运营场景使用 `restaurant_prior_v4`（17 桌全部有停靠点，§2、§9）；定位标记 18–21 已由 Unity 运行时放置（§9）。
9. ~~桌集合不一致~~：已定，运营场景使用 `restaurant_prior_v4`（17 桌），Unity 校验通过后发布先验地图会话（§2）。v4 的停靠点 11–16（窗边桌）离作者目标点 0.15 m，静态净空正好 0.75 m（规划包络下限）。
10. （已解决 2026-11-03）学生 `compose.yaml` 的 `STUDENT_UNITY_PORT` 默认改为 12100。
11. ~~运营场景附身狗在硬截止时的回退原因~~：已定（2026-11-07）。见 §2 回退表的 `day_hard_close` 一行（`PossessedDeliveryRouter.CloseForDay`：取消任务、持有的单不回交车队、记一条 `possession` `state:"timeout"`）。
12. 两天之间调整布局对先验地图的影响：运营场景可在两天之间切换布局预设或逐桌启停（营业中拒绝；附身狗持有运动租约期间也拒绝，§9）。逐桌启停不改变比对用的桌集合（当前布局预设的全部桌位），会话照常发布（§9）；切换预设后现场桌集合若与先验地图 `active_table_ids` 不一致，Unity 按 §2 的前提不发布 `layout/session`，握手无法完成，附身狗不接单（两题都一样）；同一布局下换天不影响会话。不同预设各自的先验地图版本待定。
13. 两道题的分值权重、题二的合格线（§8.4）：【待任课教师填写】。
