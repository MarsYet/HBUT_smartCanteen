# 项目启动说明（第一天必读）

本文告诉你：模拟器是什么、三条考核线各做什么、仓库里有哪些现成的代码、各组件怎么连起来、你要交什么、能用哪些数据。细节以三份接口契约为准，本文只给入口和要点。

- 学生入口与快速开始：[`TeachingKit/README.md`](../../../HBUT-RESTAURANT/TeachingKit/README.md)
- 接口契约：[`contracts/DATA_SERVICE_API.md`](../../../HBUT-RESTAURANT/TeachingKit/contracts/DATA_SERVICE_API.md)、[`contracts/OPS_BACKEND_API.md`](../../../HBUT-RESTAURANT/TeachingKit/contracts/OPS_BACKEND_API.md)、[`contracts/ROS2_DELIVERY_CONTRACT.md`](../../../HBUT-RESTAURANT/TeachingKit/contracts/ROS2_DELIVERY_CONTRACT.md)

本文所有路径都相对仓库根目录（即含 `Assets/`、`TeachingKit/` 的目录）书写。标 **【待任课教师填写】** 的内容由课程组补充；标 **【待确认】** 的是现有文件之间尚不一致或没有定论的地方，以课程组后续通知为准。

---

## 1. 项目概览

### 1.1 模拟器是什么

Unity 里有一家会自己运转的餐厅：顾客进店、排队、就座、点餐、等餐、用餐、到前台买单、离开；厨房按菜谱出餐，Go2 机器狗车队负责送餐。时间单位是仿真分钟（`simulation.json` 的 `clock.sim_minutes_per_second` = 0.2，一个 10:00–22:00 的营业日在 1× 下约 3600 秒，可切到 2×/3×/4×，见 4.1「营业倍速」），金额单位是分。

### 1.2 三条考核线

每个小组都要完成 A、B、C 三条考核路线，可以在组内分工。路线 B 的两个题目任选其一。

| 线 | 你扮演 | 你写什么 | 你能用什么 |
| --- | --- | --- | --- |
| **A 运营后台** | 餐厅经理 | `TeachingKit/student/ops_backend/decision.py` 中的 `make_plan`：每个营业日开门前提交一次方案（开多少把椅子、机器狗上限、上哪些菜、每种食材采购多少），营业中不能改 | 公开数据集、只读 Dashboard 与 API（订单、库存、满意度、方案回执、每日汇总）、两路 NDI 视频、营业倍速 |
| **B ROS2 视觉送餐**（两道题，选一道） | 附身一只 Go2 送餐狗 | `TeachingKit/student/ros2/src/restaurant_delivery_student/` 中感知、定位、规划、控制四个模块 | **题一 `prior_lidar`**（较易）：前置 RGB 相机、LiDAR、先验地图与标定；**题二 `vision_only`**（较难）：只用前置 RGB 相机与相机标定，没有地图、不用 LiDAR。两题后端与接口相同，允许输入以契约 §8 为准；都**不能**用 Unity 真值 |
| **C 餐厅点餐及前台结账（必做）** | 餐厅设备端开发 | 在桌边提交订单，到前台核对原单并模拟收款 | [虚拟设备面板、协议和联调步骤](../../../HBUT-RESTAURANT/TeachingKit/TRACK_C_EMBEDDED.md) |
| **C 工业视觉质检（必做）** | 质检系统开发者 | 在 RDK X5 上部署大模型与工业质检程序，自建后台和看板 | USB 摄像头、工件样本、项目任务书 |

线 A 里，烹饪时长与用餐时长全店统一（`menu.json` 的 `service_times.cook_min` = 10、`service_times.dining_min` = 25 分钟），是固定参数，不是满意度指标，你改变不了它们。

### 1.3 运营模式与附身

- **运营模式（默认）**：点餐、送餐、买单全部由 Unity 自动完成。没有任何外部服务时也能运行，数据取自随工程打包的公开数据集。
- **附身**：路线 B 切换 ROS2 仿真模式，把一只送餐机器狗交给 ROS 2 学生节点控制。自动车队收回，订单按序派送，未连接或超时的订单留在队首。
- **自动回退**：你的实现没接上、超时或出错时，仿真不会卡死。

| 你的部分缺失或失败 | 处理方式 |
| --- | --- |
| 线 A 后台不在、超时（2 s）、返回非法方案 | 当日改用基线方案 `operations_baseline.json`，方案回执写明原因 |
| 线 B 栈不接单（30 s）、交餐超时（300 s）、上报失败、运动会话断开 | 面板显示“等待 ROS2”及超时计数，订单留在 `go2-ros` 队首等待连接就绪后继续派送（不由其他机器狗代送） |

---

## 2. 现有代码

### 2.1 Unity 工程

需要 Unity **6000.3.28f1**（HDRP，见 `ProjectSettings/ProjectVersion.txt`）。构建设置里只有一个场景（没有单独的 ROS2 场景）：

| 场景 | 用途 |
| --- | --- |
| `Assets/Restaurant-Operations.unity` | 智慧餐厅系统运营场景，路线 A、B 使用。A 选自动运营模式，B 选 ROS2 仿真模式。C 的餐厅任务选嵌入式仿真模式，工业质检另在独立工位运行。 |

主要脚本目录（都是基础设施，**不要修改**；成绩评估以原样工程为准）：

| 目录 | 内容 |
| --- | --- |
| `Assets/Scripts/Core/`（程序集 `RestaurantSimulation.Core`） | 纯逻辑：时钟、座位、顾客生命周期、设备会话 `EmbeddedTeachingSession` |
| `Assets/Scripts/Core/TeachingKit/` | 运营模型：数据集读取与 Plan v2 校验、椅子分配、厨房库存 `KitchenLedger`、遥测事件格式 `EventSchema`、倍速状态 `SpeedControl`、顾客附身状态 `CustomerPossession` |
| `Assets/Scripts/Runtime/TeachingKit/` | **数据面客户端**：`RestaurantDataClient`（连数据服务）、`RestaurantOperationsRuntime`（开门前取方案回执并应用椅子、菜单、机器狗上限，发遥测）、`RestaurantTelemetry`（事件与心跳）、倍速面板 `RestaurantSpeedControls`、机器狗附身派单 `PossessedDeliveryRouter` |
| `Assets/Scripts/Delivery/` | 自动送餐车队 `Go2DeliveryFleet` 及调度 |
| `Assets/ROS2Training/Runtime/`（程序集 `RestaurantSimulation.ROS2`） | **ROS2 附身桥** `RestaurantPossessedGo2`、相机发布、MuJoCo 运动会话桥、先验标定加载 `PriorCameraMount`、定位标记 `PriorLocalizationLandmarks`；教师训练宿主 `RestaurantVisionTraining`（附身狗复用它的静态成员，学生版没有挂载它的场景） |
| `Assets/ROS2Training/Resources/PossessedGo2Settings.asset` | 附身狗参数：`rosHost` 127.0.0.1、`rosPort` 12100、相机 960×960 / 5 Hz、`robotId` go2-ros。其中 `priorMapDirectory` 写的目录学生版里没有，Unity 会自动改用 `TeachingKit/student/ros2/prior/restaurant_prior_v4` |
| `Assets/StreamingAssets/RestaurantData/` | 数据集的随包副本（`TeachingKit/datasets/v2/` 的 6 个公开 JSON 与默认画像 `personas.json`），数据服务不可达时使用 |
| `Assets/Tests/` | EditMode 测试 |

数据面回退：Unity 启动时向数据服务（`RestaurantSimulator.dataServiceUrl`，默认 `http://127.0.0.1:18140`）取数据集，1.5 s 内取不到就改读 `StreamingAssets/RestaurantData/`。每个营业日开门前请求当日方案回执（最多等 3 s，期间仿真时钟停在开门时刻），失败则本地用随包基线开门（不产生回执，Unity 面板提示）；遥测约每 0.5 s 发送一批，另外至少每 1 s 发一次心跳（带时钟与倍速状态），发送失败的批次留在队首重发，不影响仿真。

### 2.2 ROS2 学生栈（线 B）

位于 `TeachingKit/student/ros2/`，由 `compose.yaml` 启动 5 个容器，全部使用 `ROS_DOMAIN_ID=45`。题一直接用 `compose.yaml`；题二再叠加 `compose.vision-only.yaml`，它只改 `student` 服务（不挂载 `prior/`、只挂载 `sensors/`、`scheme=vision_only`），其余 4 个服务两题完全相同：

| compose 服务 | 容器名 | 镜像 | 作用 | 宿主机端口 |
| --- | --- | --- | --- | --- |
| `unity-bridge` | `hbut-student-bridge` | `hbut-ros2-student:dev` | `ros_tcp_endpoint`：Unity ↔ ROS2 传输 | `127.0.0.1:${STUDENT_UNITY_PORT:-12100}` → 容器 10000 |
| `motion` | `hbut-student-motion` | `${STUDENT_MOTION_IMAGE:-hbut-ros2-motion:student-v1}` | Go2 MuJoCo 物理 + 理想射线 LiDAR（预构建镜像，不含源码） | 无 |
| `gateway` | `hbut-student-gateway` | `hbut-ros2-student:dev` | 指令网关 `sim_gateway`：把你的速度请求转成 `/go2/simulation/command` | 无 |
| `dashboard` | `hbut-student-dashboard` | `hbut-ros2-student:dev` | 只读 Dashboard `sim_dashboard` | `127.0.0.1:${STUDENT_DASHBOARD_PORT:-18190}` → 容器 8088 |
| `student` | `hbut-student-node` | `hbut-ros2-student:dev` | **你的节点** `restaurant_delivery_student.delivery_node` | 无 |

两个 ROS 包：

- `src/restaurant_sim_bridge/`：基础设施（网关、Dashboard、截图工具 `sim_capture`），**不要修改**。
- `src/restaurant_delivery_student/`：**你的包**。四个空模块（都是 `raise NotImplementedError`）：

| 文件 | 函数 | 输入 → 输出 |
| --- | --- | --- |
| `sensing.py` | `perceive(observation)` | `Observation` → `Percept` |
| `localization.py` | `estimate_pose(percept, prior_map, previous)` | → `Pose2D`（先验地图坐标系） |
| `planning.py` | `plan(pose, goal, prior_map, percept)` | → `PathPlan`（到达时 `arrived=True`） |
| `control.py` | `track(pose, path, percept)` | → `VelocityRequest`（`vx`、`wz`） |

  其余文件：`delivery_node.py`（ROS 接线，每 0.1 s 调用一次四个模块；按参数 `scheme` 决定订阅哪些话题、是否加载先验地图）、`delivery_legs.py`（三条腿的任务记账，已实现）、`handshake.py`（与 Unity 的会话握手，已实现，两题相同）、`contract.py`（话题名、两道题的订阅集合与速度上限；改变接口时两端一起调整）、`datatypes.py`（数据结构）、`config/delivery.yaml`（参数，含 `scheme`）。

- 先验知识（仅题一）：`TeachingKit/student/ros2/prior/`（容器内 `/prior/`）；相机标定（两题）：`TeachingKit/student/ros2/sensors/camera_mount.json`（容器内 `/sensors/`），见第 5 节。
- **不提供**：任何感知、定位、规划、控制算法，训练好的模型，运动容器源码。Dashboard 不带 ArUco 检测叠加，标记检测要你自己做。

### 2.3 数据服务与 Dashboard（线 A 必需）

`TeachingKit/data_service/`，Python 标准库实现：`cd TeachingKit && python3 -m data_service`，默认 `http://127.0.0.1:18140/`。浏览器打开即为 Dashboard（运行状态、当日方案回执、订单、库存与流水、满意度、每日汇总、公开数据集、两路摄像头名称、接口说明）；除营业倍速按钮外全部只读。常用参数：`--ops-backend URL`（转发给你的后台）、`--backend-timeout`（默认 2 s）、`--port`。数据只在内存中，数据服务重启或 Unity 开始新一轮（新 `run_id`）时清空。测试：`cd TeachingKit && python3 -m pytest tests -q`。

线 A 骨架 `TeachingKit/student/ops_backend/`：`decision.py`（你的算法 `make_plan`）、`server.py`（HTTP 框架，路由 `POST /ops/v2/plan`，默认 `127.0.0.1:18150`）、`data_client.py`（读 `/api/v2/*` 只读接口与切换倍速的示例）。用法见 [`student/ops_backend/README.md`](../../../HBUT-RESTAURANT/TeachingKit/student/ops_backend/README.md)。

### 2.4 RDK X5 工业视觉质检（线 C）

路线 C 要分别交付[餐厅桌边点餐与前台结账](../../../HBUT-RESTAURANT/TeachingKit/TRACK_C_EMBEDDED.md)和工业视觉质检。工业工位独立运行。使用自建边缘程序、SQLite 后台、通讯协议和看板。参见[路线 C 工业视觉质检项目任务书](TRACK_C_INDUSTRIAL_INSPECTION.md)。

---

## 3. 连接

### 3.1 拓扑

```
                     浏览器 http://127.0.0.1:18140/ (只读 Dashboard)
                                   │
 ┌──────────────┐  HTTP 18140   ┌──┴───────────┐  HTTP 18150   ┌────────────────────┐
 │              │──────────────▶│  数据服务    │──────────────▶│ 线A 你的运营后台   │
 │              │/api/v2/sim/*: │ data_service │ /ops/v2/plan  │ ops_backend        │
 │              │bootstrap、plan│              │ (开门前一次)  │                    │
 │              │events(含心跳) └──────────────┘               └────────────────────┘
 │              │                     ▲  GET /api/v2/*（只读）      │
 │              │                     │  POST /api/v2/control/speed │
 │              │                     └─────────────────────────────┘
 │   Unity      │
 │ 运营场景     │  NDI：Outside Stream（门外）、Inside Stream（餐区）
 │ Restaurant-Operations│──────────────────────────────▶ 你的 NDI 接收端（线 A 自己统计进店率、翻台率）
 │              │
 │              │
 │              │  ROS-TCP 127.0.0.1:12100
 │              │─────────────────────┐
 └──────────────┘                     ▼
  ┌──────────────── docker compose（ROS 域 45，独立网络）────────────────┐
  │                                                                      │
  │  unity-bridge ──相机 /clock mission reset evaluation──▶ student      │
  │       ▲  ◀──task  mission/status  status(心跳+速度请求)── (你的节点) │
  │       │                                                    │ status  │
  │       │ render_state(只给 Unity)                           ▼         │
  │     motion ◀──/go2/simulation/command───────────────── gateway       │
  │       └──LiDAR ranges/cloud/status/attitude, motion_status──▶ student│
  │                                                                      │
  │  dashboard（只读，订阅以上话题）── http://127.0.0.1:18190/           │
  └──────────────────────────────────────────────────────────────────────┘
```

### 3.2 端点一览

| 进程 | 地址 | 协议 | 方向 | 谁启动 |
| --- | --- | --- | --- | --- |
| 数据服务 + Dashboard | `127.0.0.1:18140` | HTTP/JSON | Unity → 服务（`/api/v2/sim/*`，仅本机）；浏览器、你的后台 → 服务（`GET /api/v2/*` 只读；唯一的写入口是 `POST /api/v2/control/speed`） | 你：`cd TeachingKit && python3 -m data_service` |
| 线 A 运营后台 | `127.0.0.1:18150` | HTTP/JSON | 数据服务 → 你的后台（`POST /ops/v2/plan`，每个营业日开门前一次） | 你：`cd TeachingKit/student && python3 -m ops_backend` |
| NDI 视频 | 局域网 NDI 源 `<电脑名> (Outside Stream)`、`<电脑名> (Inside Stream)` | NDI | Unity → 任意 NDI 接收端（只读） | Unity 运营场景运行时自动广播 |
| ROS-TCP 端点 | `127.0.0.1:12100`（容器内 10000） | TCP（ROS-TCP-Connector） | Unity → `unity-bridge` | `docker compose up -d` |
| ROS2 Dashboard | `127.0.0.1:18190`（容器内 8088） | HTTP | 浏览器 → Dashboard（只读） | `docker compose up -d` |
| ROS2 话题 | compose 网络内，`ROS_DOMAIN_ID=45` | DDS | 见第 5.2 节 | `docker compose up -d` |

端口可改：数据服务 `--port`，后台 `--port` / `--data-service`，面板 `--bind` / `--port`，ROS 栈 `STUDENT_UNITY_PORT` / `STUDENT_DASHBOARD_PORT`。改了之后 Unity 端要同步（Inspector 中 `RestaurantSimulator.dataServiceUrl`、`PossessedGo2Settings.rosPort`），但 Unity 侧属于基础设施，评估默认使用原值。注意：附身狗的会话握手话题 `layout/session` 只在端口 12100 上发布（契约 §10），改了 `rosPort` / `STUDENT_UNITY_PORT` 后会话不会发布、握手无法完成，附身狗也就不能正常工作（两道题都一样）。

### 3.3 启动顺序

**线 A**

1. `cd TeachingKit && python3 -m data_service --ops-backend http://127.0.0.1:18150`
2. 另开终端：`cd TeachingKit/student && python3 -m ops_backend`
3. Unity 打开 `Assets/Restaurant-Operations.unity`，进入 Play。
4. 浏览器看 <http://127.0.0.1:18140/>，或 `curl -s http://127.0.0.1:18140/api/v2/plan/current`（当日方案回执）。

不开 Unity 也能联调：`curl -s -H 'X-HBUT-Simulation: 1' -H 'Content-Type: application/json' --data '{}' 'http://127.0.0.1:18140/api/v2/sim/plan?run_id=test&day=0'`，模拟 Unity 开门前要方案（本机才能调用）。骨架未实现时回执 `status` 为 `backend_error`、`source` 为 `baseline`，`errors` 含 `HTTP 501`。也可以直接测你的后台：

```bash
curl -s -X POST localhost:18150/ops/v2/plan -H 'Content-Type: application/json' \
     -d '{"day":0,"datasets_version":2,"history":[],"inventory":{"as_of":null,"lots":[],"usable_today":{}}}'
```

**线 B**

1. 导入课程提供的镜像（[`student/ros2/README.md`](../../../HBUT-RESTAURANT/TeachingKit/student/ros2/README.md)「获取镜像」、第 7 节），确认 `docker images | grep hbut-ros2` 能看到两个镜像。骨架 `config/delivery.yaml` 默认已指向运营场景用的 v4 先验。
2. 题一：`cd TeachingKit/student/ros2 && docker compose up -d --no-build`；题二：`cd TeachingKit/student/ros2 && docker compose -f compose.yaml -f compose.vision-only.yaml up -d --no-build`（自己构建学生镜像用 `docker compose build`，需要联网）。
3. （可选）启动数据服务，用来看订单与上菜状态（附身狗的接单、回退以 Unity 面板和 ROS2 Dashboard 为准，数据服务的学生接口不提供 `possession` 事件）。
4. Unity 运营场景 Play → 左上角"运行模式"点"ROS2 仿真模式"。附身狗出现在厨房取餐点，运动会话就绪、且你的节点完成会话握手（骨架已实现，契约 §5.5）后才会派单。
5. 在课程 Dashboard 路线 B 左侧总览的「完整任务阶段」一栏核对完整任务编号和当前阶段。在「选择原始话题」用 `layout_navigation` 核对握手回执 `startup_ready`。查任务原文时选 `mission`。本机 ROS 2 观测页为 <http://127.0.0.1:18190/>。用 `docker compose logs -f student` 查看日志。改代码后 `docker compose restart student`。

联调状态：Windows FF11 已验证默认融合配置的会话握手、Unity 派单、学生节点接单和传感器更新。骨架从感知阶段开始由学生实现。纯视觉挑战请按契约独立联调。

**线 C**

独立启动 X5 边缘程序和自建后台。采集端先验证 USB 或文件输入，再验证逐摄像头标定和检测记录；后台通过心跳与 SQLite 记录核对多设备数据。见[路线 C 工业视觉质检项目任务书](TRACK_C_INDUSTRIAL_INSPECTION.md)。

### 3.4 组件缺失或超时会怎样

| 情况 | 结果 | 在哪里看 |
| --- | --- | --- |
| 数据服务没启动 | Unity 读 `StreamingAssets/RestaurantData/`，本地按基线方案开门（不产生回执），遥测留在本地队列等待重发 | Unity 面板 |
| 数据服务没加 `--ops-backend` | 一直用基线，回执 `status:"no_backend"`、`source:"baseline"`，`errors` 为空 | Dashboard、`/api/v2/plan/current` |
| 后台连接失败 / >2 s / 非 2xx / 不是 JSON 对象 | 当日用基线，`status:"backend_error"`、`source:"baseline"`，`errors` 写原因（如 `HTTP 501`、`timeout`） | 同上 |
| 后台返回的方案校验不通过 | 整份拒绝，当日用基线，`status:"rejected"`，`errors` 列出全部原因，`submitted` 是你的原样应答 | 同上 |
| 附身狗派单后 30 s 内未接单 | 该单回到附身狗队列队首继续等它，原因为 `not_connected`（ROS-TCP 未连）或 `accept_timeout` | Unity 面板 |
| 派单后 300 s（`possession.robot_task_timeout_s`）未交餐 | 同上回到队首，`task_timeout`，Unity 发 `"cancel"` | 同上 |
| 交餐前上报 `failed` / `cancelled` | 同上回到队首，`mission_failed` / `mission_cancelled` | 同上 |
| 交餐前运动会话故障 | 同上回到队首，`link_lost` | 同上 |
| 回退之后 | 面板显示"超时，等待 ROS2"，运动会话再次就绪后才接下一单；ROS2 仿真模式下场上只有这只狗，订单不会由别的狗代送 | Unity 面板 |
| 你的心跳超过 0.4 s 未更新、视觉不新鲜、运动未就绪、`/clock` 停滞 | 网关把速度指令置零 | ROS2 Dashboard 的 `runtime` |

完整规则：线 A 见 [`OPS_BACKEND_API.md`](../../../HBUT-RESTAURANT/TeachingKit/contracts/OPS_BACKEND_API.md) §2，线 B 见 [`ROS2_DELIVERY_CONTRACT.md`](../../../HBUT-RESTAURANT/TeachingKit/contracts/ROS2_DELIVERY_CONTRACT.md) §2、§5.4。

---

## 4. 任务与交付

### 4.1 线 A 运营后台

| 项目 | 内容 |
| --- | --- |
| 要实现 | `TeachingKit/student/ops_backend/decision.py`：`make_plan(day, datasets, history, inventory)`，返回当日方案（Plan v2）。界面、每日自动提交、日结后自动优化、两日之间手动调整都可以做在你自己的系统里 |
| 何时调用 | 每个营业日开门前一次：Unity 停在开门时刻，数据服务向你的后台 `POST /ops/v2/plan`。营业中方案不能改，没有中途调整接口，没有预制，也没有营业中补货 |
| 输入 | 请求体 `{day, datasets_version: 2, history, inventory}`：`history` = 本轮之前各日的每日汇总 DaySummary（第 0 日为空数组）；`inventory` = `{as_of, lots, usable_today}`（现有批次，以及只计今天开门后还能用的量）。数据集不随请求发送，从只读接口读（一轮内不变）。见 `OPS_BACKEND_API.md` §1 |
| 输出 | Plan v2，四个字段，见下表 |
| 时限 | 2 秒（数据服务的 `--backend-timeout` 默认值），超时即当日用基线。耗时计算放在两日之间（例如看到前一日打烊后）预先做好 |
| 校验 | 任一字段不合法 → 整份拒绝，当日用基线，回执写明原因。未知字段（包括 v1 的旧字段 `prep` / `tables_open`）被忽略并写进回执 `warnings`；`menu_available` 去重；`purchase` 没列出的食材按 0。完整规则见 `DATA_SERVICE_API.md` §2.2 |
| 回执 | 每天一份：`status` ∈ `adopted` / `rejected` / `backend_error` / `no_backend`，`errors`、`warnings`、`submitted`（你的原样应答）、`effective`（当日真正执行的方案）、`allocation`（椅子分到各桌的结果）。`GET /api/v2/plan/current`、`/api/v2/plan/receipts`、`/api/v2/plan/receipts/{day}` |
| 自检 | `python3 TeachingKit/tools/validate_datasets.py --plan my_plan.json`（离线校验，并打印生效值与椅子分配）；离线开发：`cd TeachingKit/student && python3 -m ops_backend --datasets ../datasets/v2` |
| 可修改 | 数据集、模拟器参数与支撑源码均可改；记录改动便于复现。改数据集时，任何一层对象里出现原文件没有的键（拼错的键名、旧版字段）都会校验失败，报错写明文件、对象路径和键名，例如 `menu.json: menu.dishes[0] 含未知字段 "cook_min"`；一天时长、行走速度、入座/起身/付款与卡住判定时长、设备与送餐超时是必填项，缺了也会校验失败，不回退到默认值（规则见 `TeachingKit/contracts/DATA_SERVICE_API.md` §1.2）。 |
| 怎么衡量 | 数据服务按 Unity 事件构建的每日汇总 DaySummary（`GET /api/v2/summary`，`DATA_SERVICE_API.md` §1.8）：满意度均值 `satisfaction.mean`（含没吃到就离开的 −5 分）与 −5 分人数 `zeros`（键名沿用旧称）、毛利 `gross_profit_fen`（见下「毛利与机器狗成本」）、营业额 `revenue_fen`、采购成本 `purchase_cost_fen`、过期损耗 `waste_cost_fen`。课程目标与报告评分见 4.4 |

**Plan v2 的四个字段**（`OPS_BACKEND_API.md` §1）

| 字段 | 规则 | 含义 |
| --- | --- | --- |
| `chairs` | JSON 整数 `simulation.plan_limits.chairs_min`..`chairs_max` = 1..30（`true`、`20.0` 都不算整数） | 全店椅子总数 = 同时在店就座人数上限。系统按 `layout.json` 的 `chair_order` 依次把各桌坐满（`DATA_SERVICE_API.md` §3），你不设桌；准入只由椅子数决定 |
| `robots` | JSON 整数 `plan_limits.robots_min`..`robots_max` = 1..10 | 送餐机器狗上限。实际同时出动 `min(robots, 待送桌数, ceil(待送人数 / fleet.guests_per_robot))` 只（`guests_per_robot` = 1）；每趟只送一份已出锅的菜（一位顾客的订单），按出锅先后全局先到先送，同一桌有几份就跑几趟。每只狗按天计成本，见下「毛利与机器狗成本」 |
| `menu_available` | `menu.json` 的菜品 id 数组，去重后至少 1 道 | 当日菜单 |
| `purchase` | `{食材 id: 数量}`，0..`plan_limits.purchase_qty_max`（100000）；鸡蛋等 `integer_qty: true` 的食材必须是整数 | 当日开门时到货的采购量。开门时先记过期损耗（批次在 `arrived_day + shelf_life_days` 那天开门时过期），再到货；下单时按配方扣，先到先用；库存跨日结转 |

```json
{"chairs": 20, "robots": 3,
 "menu_available": ["mapo_tofu", "tomato_egg", "kung_pao_chicken"],
 "purchase": {"tofu": 12.5, "minced_pork": 2.1, "tomato": 9, "egg": 90, "rice": 30}}
```

（上面只是格式示例，不是推荐值。）取舍：椅子多 → 进店的人多，但送餐与上菜跟不上会拉低满意度；椅子少 → 多数路人进不了店，营业额低。椅子本身不计成本，它的代价只体现在满意度与营业额的取舍上。

**仿真规则要点**（`DATA_SERVICE_API.md` §4，全部公开）

- 进店：路人按 `arrivals.passers_by_per_hour` 到达门口，以全体统一的 `arrivals.entry.enter_probability`（0.9）决定是否感兴趣；店外队列为空且有空椅才直接入座，否则队列短于 `entry.queue_cap`（5）就排队，再否则走过。有椅子空出时队首先坐。排队从到门口算起满 `entry.abandon_after_min`（30 分钟，等于下面的店外等待扣满点）就离开，满意度 −5（`outcome = queue_timeout`）。顾客都是单人：一人一椅一单。
- 点餐：就座即点一道菜：在当日菜单中、现有库存够做的菜里，选该顾客所属类型喜好排序中最靠前的一道；排序之外的菜不会点；一道都点不了 → 立即离开，满意度 −5（`outcome = no_dish`）。默认顾客类型的占比与喜好排序在 `personas.json` 里明文公开、可读可换（见第 5 节）；推断类课题用教师另给、与默认画像不同的考核画像，要从消费记录、满意度与视频中推断。
- 厨房与送餐：烹饪统一 `cook_min`（10 分钟），厨房不限并发；出锅后由空闲机器狗按出锅先后每趟送一份（取餐 `fleet.pickup_s` = 1.5 s、交餐 `fleet.handoff_s` = 2.0 s，交餐完成才记上桌），速度见下「机器狗速度」；上桌后用餐统一 `dining_min`（25 分钟），然后自动结账离店。
- 只有排队或入座的人才是"顾客"、才有满意度；看一眼走开的路人（含排队已满离开的）没有满意度记录。

**满意度公式**（`simulation.json` 的 `satisfaction`，公式与参数全部公开，阈值对所有顾客相同）

```
没吃到（outcome ≠ ate）:  S = −5
吃到:  S = clamp(−5, 5, 5 − 10·(w_choice·P(rank) + w_queue·ramp(queue_wait, q_grace, q_full) + w_food·ramp(food_delay, f_grace, f_full)))
ramp(x, a, b) = 0（x ≤ a）；1（x ≥ b）；(x − a)/(b − a)（其余）
queue_wait = 入座时刻 − 到达门口时刻（店外排队 + 走到座位）
food_delay = max(0, (上桌时刻 − 下单时刻) − cook_min)      只计超过统一烹饪时间的延误（等机器狗与配送路程）
P(rank)    = choice_penalty_by_rank[min(rank, 列表长度) − 1]；rank 1 = 该顾客最喜欢的菜；附身顾客 P = 0
```

| 符号 | 数据集路径 | 当前值 |
| --- | --- | --- |
| `w_choice` / `w_queue` / `w_food` | `simulation.satisfaction.weights` | 0.3 / 0.3 / 0.4 |
| `choice_penalty_by_rank` | `simulation.satisfaction.choice_penalty_by_rank` | [0, 0.25, 0.5, 0.75, 1.0] |
| `q_grace` / `q_full`（店外等待，宽松） | `simulation.satisfaction.queue_wait_min.grace` / `.full` | 15 / 30 分钟 |
| `f_grace` / `f_full`（坐下后等餐，严格） | `simulation.satisfaction.food_delay_min.grace` / `.full` | 5 / 20 分钟 |
| `cook_min` | `menu.service_times.cook_min` | 10 分钟 |

以 `simulation.json` 为准。每位顾客离店时的满意度总值在 `GET /api/v2/satisfaction`（含 −5 分与 `outcome`），三项分量不公开（分量会直接暴露点菜名次）。

**毛利与机器狗成本**（2026-11-04 起）

```
gross_profit_fen = revenue_fen − purchase_cost_fen − robots × robot_daily_cost_fen
```

- `revenue_fen`：当日已结账订单金额之和；`purchase_cost_fen`：当日开门到货的采购成本。**损耗已包含在采购成本里**：过期的食材在到货那天已计入 `purchase_cost_fen`，DaySummary 把过期损耗 `waste_cost_fen` 单列给你看，不再重复扣。
- 机器狗成本 `robot_cost_fen` = 当日方案的 `robots`（上限）× `simulation.fleet.robot_daily_cost_fen`（5000 分，即每只每天 50 元），不论当天实际出动几只；只对真正开门（`day_started`）的营业日计，只有方案回执、没有开门的日子记 0。
- 椅子不计成本：椅子的取舍是满意度对营业额。

**机器狗速度**：`simulation.fleet.speed_mps` = 1.5 m/s，是运营场景自动送餐车队的实际巡航速度（公开、只读）。附身狗（线 B）不受这个值影响。

**两路 NDI 视频**（`GET /api/v2/cameras`，`DATA_SERVICE_API.md` §1.9）

| 源名 | 画面 | 你可以从中统计 |
| --- | --- | --- |
| `<运行 Unity 的电脑名> (Outside Stream)` | 门外街道与入口：路人、进店、店外排队 | 路人数、进店率、排队长度与放弃情况 |
| `<运行 Unity 的电脑名> (Inside Stream)` | 餐区：桌位占用、上菜、翻台（画面内的桌见 `tables_in_view` / `layout.json` 的 `inside_view`；2 张阳台卡座不在画面内） | 桌位占用、上菜时刻、翻台率 |

- 进店率、路人数、翻台率、桌位利用率**不由接口提供**，要你从视频自己算。
- 在同一局域网用任何 NDI 接收端接收（NDI Tools 的 Studio Monitor、OBS + NDI 插件、NDI SDK 或其 Python 封装）。没有接收端时 Unity 不渲染该路，连上后约 0.25 s 开始出画。
- 每帧带 XML 元数据：`simulation_hour × 60` = 接口里的 `minute`，`session_id` = `run_id`，用它把画面与订单、满意度对齐。

**营业倍速**（`DATA_SERVICE_API.md` §1.10）

- 可选 1× / 2× / 3× / 4× / 8× / 16× / 32×（`simulation.speed.allowed_multipliers`），Unity 时钟与全部运动同步加快。切换方式：Unity 左上角"营业倍速"面板、Dashboard 上的倍速按钮，或你的系统调用 `POST /api/v2/control/speed`，请求体 `{"multiplier": 3}`（`data_client.set_speed(3)`）。
- 应答：Unity 在线 → 202 `{"accepted": true, "command_seq": …, "speed": {…}}`，命令随下一次 Unity 心跳送达（通常 ≤ 1 s）；倍数不在允许范围 → 400 `invalid_multiplier`；Unity 离线 → 503 `unity_offline`，命令不保存；访问用的主机名不是 IP 地址、`localhost`、本机主机名或数据服务 `--allow-host` 给出的名字（或端口不对）→ 403 `invalid_host`；浏览器从其他网站发起 → 403 `cross_origin`。局域网里用 `http://<那台电脑的局域网 IP>:18140` 访问可以改倍速（见 `TeachingKit/README.md`「小组局域网共用」）。当前状态看 `GET /api/v2/control/speed` 或 `GET /api/v2/status` 的 `speed`（`requested`、`effective`、`pending`）。
- 所有模式默认 1×、可调整：首次进入附身机器狗（ROS2 仿真模式）时回到 1× 一次，之后仍可切换，不再锁定。新一轮从 1× 开始。
- 倍速不改变规则与随机序列，但高倍速下寻路与物理不保证与 1× 逐帧相同。

随机种子固定（`simulation.json` 的 `seed`）：客流到达、顾客类型和进店的随机数可复现；顾客行走、机器狗配送等物理过程的耗时会随帧率变化，所以同一方案的结果是近似可复现，比较算法时建议多跑几次。

### 4.2 线 B ROS2 视觉送餐

| 项目 | 内容 |
| --- | --- |
| 题目 | 两道题选一道，后端、话题、任务流程完全相同，只有允许输入不同（契约 §8）：题一 `prior_lidar` 视觉 + LiDAR + 先验地图；题二 `vision_only` 纯视觉，没有地图、不用 LiDAR，靠场景分割 / 目标检测把路面和目标号牌检出来。在 `config/delivery.yaml` 的 `scheme` 里体现，题二用 `compose.vision-only.yaml` 启动 |
| 要实现 | `restaurant_delivery_student/` 下的 `sensing.perceive`、`localization.estimate_pose`、`planning.plan`、`control.track` |
| 任务 | 收到 `/go2/training/mission` `{mission_id, marker_id}` 后：`pickup`（厨房 marker 49）→ `loading` → `delivery`（桌 marker 0..16）→ `unloading` → `return`（49）→ `completed`。腿的记账 `delivery_legs.py` 已实现，你只负责"怎么走到"。见契约 §4.1、§6 |
| 输出 | `/go2/training/task`、`/go2/training/status`（≥5 Hz 心跳 + 速度请求）、`/go2/training/mission/status`，骨架已发布。格式见契约 §5.1–§5.3 |
| 速度限制 | `vx` ∈ [0, 0.1] m/s，只能前进；`wz` ∈ [−0.2, 0.2] rad/s；不能边走边转（契约 §5.4） |
| 时限 | Unity 强制：接单 30 s、交餐 300 s。契约 §5.3 给出的参考时限：单腿 240 s、整任务 700 s、交接 1.5 s（骨架 `config/delivery.yaml` 采用这些值，Unity 不强制） |
| 允许与禁用输入 | 契约 **§8**（允许输入表只在那里定义）。两题都禁用（§8.2）：障碍物 / 家具 / 人物真值（含 Unity 场景坐标、NavMesh、碰撞体），机器人 root 位姿 / yaw、IMU 本体、关节、世界几何、接触，深度、仿真里程计与 TF 真值，`evaluation` 中的真值字段，以及从场景文件、镜像、MuJoCo XML 反推的几何；题二另外禁用 LiDAR 和先验地图。**出现即视为作弊** |
| 可修改 | 可按需修改 `contract.py`、桥接与 Compose 配置；接口两端同步调整 |
| 怎么衡量 | 契约 §7：上报 `arrived` 后 Unity 等 1.5 s，用真值算到停靠点的水平距离，≤ **0.85 m** 为成功；碰撞记 `collision` 事件；`elapsed_seconds`、`path_travelled_m` 随事件给出；一次成功送餐 = 三条腿都成功、任务 `completed`（`evaluation` 里的 `successful_handoffs` 是跨任务累计的计数，每条腿到达成功各加 1，不等于送餐次数）。两题验收口径相同：Unity 到达评估、零碰撞、`completed`，另交每个自己的节点的 `ros2 node info` 订阅图证据（契约 §8.4）。数据服务的学生接口里只能看到该单在 `/api/v2/orders` 中变为 `served`，不标明由哪只狗送达，也不提供 `possession` 事件；附身狗的送达与回退以 Unity 面板、ROS2 Dashboard 为准 |

自测：`cd TeachingKit/student/ros2/src/restaurant_delivery_student/test && PYTHONPATH=.. python3 -m pytest -q .`（不需要 ROS）。没有 Unity 时也可以手工发任务检查连通，命令见 [`student/ros2/README.md`](../../../HBUT-RESTAURANT/TeachingKit/student/ros2/README.md)。

### 4.3 路线 C 餐厅设备与工业视觉质检

餐厅任务演示同一顾客在桌边点餐、餐后到前台确认模拟收款并离店。保留订单号、两次回执和异常测试，再演示独立质检工位。

在 RDK X5 边缘主机上运行大模型与缺陷检测程序，连接多个 USB 摄像头并支持本地文件。自行实现标定、条码和测量、报警、数据上报与汇总，将结果展示为数字孪生或大屏。验收要求和证据见[路线 C 工业视觉质检项目任务书](TRACK_C_INDUSTRIAL_INSPECTION.md)。

### 4.4 评分、截止与提交

- **第一周末**，小组完成《项目方案设计报告》。成员从个人入口上传小组统一稿，同组共用方案分。写三条路线的需求、技术链与选型、总体架构、功能模块与接口、数据流、技术验证、分工计划、安全影响、成本质量和效益。学习通 AI 按目标 2（方案设计 40 分）、3（安全与影响 20 分）、5（团队 20 分）、6（成本质量效益 20 分）评阅。
- **第二周末**，每人提交《课程设计报告》，附本人模块的核心算法、结构图、代码提交号、数据接口、复现步骤和测试结果、安全与责任、项目复盘及投入回报。学习通 AI 按目标 1（需求与验证 40 分）、3（安全 20 分）、4（责任 20 分）、7（工程管理与回报 20 分）评阅。小组提交源代码、算法资料和三条路线的验收证据。路线 C 独立部署，小组演示三条路线，每人参加答辩。
- **课程总评** = 小组项目方案设计报告 × 30% + 个人课程设计报告 × 40% + 个人答辩 × 30%。每个报告评分点分别对应一个课程目标，A、B、C 的运行结果用作相应评分点的证据。教师复核每组方案分和个人报告分。未参加答辩时，个人课程设计报告和答辩均按 0 计。

每次上传一份 Word 或 PDF，单文件小于 10 MB。小组用自己的 Gitee 仓库统一管理工程、报告和试验材料。以任课教师发布的日期和重交安排为准。详见[启动课件](../../《智慧餐厅系统》课程设计%20启动课件.pptx)。

---

## 5. 提供的数据与读写权限

"读 / 写"指你的实现能否读取或改变它。"本地改动"一栏只写文档里有说法的内容。

### 5.1 总表

| 数据源 | 内容与格式 | 位置 / 端点 | 读 | 写 | 本地改动与官方评估 |
| --- | --- | --- | --- | --- | --- |
| 公开数据集 | 6 个 JSON（`version: 2`）：`menu`、`ingredients`、`arrivals`、`layout`、`simulation`、`operations_baseline` | `TeachingKit/datasets/v2/`；`GET /api/v2/datasets`、`/api/v2/datasets/{name}`；随包副本 `Assets/StreamingAssets/RestaurantData/` | ✓ | ✗（接口只读） | 默认数据可以换成自己的一套做实验（数据服务 `--datasets DIR`、播放器 `-restaurant-data DIR`）；考核用教师数据集，以 `day_started.datasets_fingerprint` 为准 |
| 顾客画像 | 默认顾客类型与喜好（明文公开） | `TeachingKit/datasets/v2/personas.json` 与随包副本；`GET /api/v2/datasets/personas` 可读当前明文画像（数据目录只有 `personas.blob` 时返回 404） | ✓（读文件） | 可替换 | 推断类课题用教师另给、与默认画像不同的考核画像 |
| Dashboard 与只读 API | HTML 页面与 JSON：状态、方案回执、订单、库存、满意度、每日汇总、摄像头、契约 | `http://127.0.0.1:18140/`、`/api/v2/*`（GET） | ✓ | ✗（倍速除外，见下行） | 没有任何接口能改数据集或改当日方案（画像见上一行）；`/api/v2/sim/*` 只接受本机回环地址（loopback）来源的请求，是给 Unity 用的 |
| 方案回执 | `PlanReceipt`：`status`、`errors`、`warnings`、`submitted`、`effective`、`allocation` | `GET /api/v2/plan/current`、`/api/v2/plan/receipts`、`/api/v2/plan/receipts/{day}` | ✓ | ✗ | — |
| 消费记录 | 每单含时间、桌号、菜名与份数、金额（分）和状态（`placed` / `served` / `paid` / `unpaid`）。用单号关联库存流水 | `GET /api/v2/orders?day=&after=&limit=` | ✓ | ✗（由 Unity 事件生成） | — |
| 库存 | 当前量与批次；到货 / 消耗 / 过期损耗流水 | `GET /api/v2/inventory`、`/api/v2/inventory/ledger?day=&after=&limit=` | ✓ | ✗ | — |
| 满意度 | 每位顾客离店时的总值与 `outcome`（含 −5 分），每日均值；不含三项分量 | `GET /api/v2/satisfaction?day=&after=&limit=` | ✓ | ✗ | 公式见 4.1 |
| 每日汇总 | `DaySummary`（均可由上面几项推出），也是方案请求里的 `history` | `GET /api/v2/summary`、`/api/v2/summary/days/{day}` | ✓ | ✗ | — |
| 运行状态 | Unity 在线、仿真时钟、是否营业、回执状态、实际启用椅子数、倍速 | `GET /api/v2/status` | ✓ | ✗ | — |
| 两路 NDI 视频 | Outside Stream（门外）、Inside Stream（餐区），每帧带时间元数据 | NDI 源；名称与说明 `GET /api/v2/cameras` | ✓ | ✗ | 进店率、翻台率从这里自己统计 |
| 营业倍速 | 1× / 2× / 3× / 4× / 8× / 16× / 32×，所有模式默认 1×、可调整 | `GET` / `POST /api/v2/control/speed`；Dashboard 按钮；Unity 左上角面板 | ✓ | ✓ 仅倍速 | 只改变节奏，不改变规则 |
| 运营方案通道 | `Plan` v2：`chairs`、`robots`、`menu_available`、`purchase` | 你的后台响应 `POST /ops/v2/plan`（每个营业日开门前一次） | ✓（请求带 `history` 与 `inventory`） | ✓ 仅以应答方式写入 | 不合法即整份拒绝、回退基线 |
| ROS 话题 | 见 5.2 | compose 网络，域 45 | 分类见 5.2 | 只写自己的输出话题（骨架发布 4 个必需 + 3 个辅助，见 5.2） | — |
| 先验地图与标定 | JSON + ArUco 图案 PNG，见 5.3 | `TeachingKit/student/ros2/prior/`（容器内 `/prior/`，仅题一）；相机标定 `TeachingKit/student/ros2/sensors/`（容器内 `/sensors/`，两题） | ✓（题二只读 `sensors/`） | ✗ | Unity 也读取并校验 `prior/` 里的文件（相机标定、桌集合），改动会导致附身狗不发图或不发布会话 |
| Unity 源码与场景 | C#、场景、资源 | `Assets/` | ✓ | ✗ | 文档要求不修改，评估以原样工程为准；为本地实验做临时修改是否允许：【待任课教师填写】 |
| 你的代码 | Python / 固件 | `decision.py`（以及你自己的界面、优化程序）；`restaurant_delivery_student/`（含 `config/delivery.yaml`、测试）；自建 RDK X5 工业质检边缘程序和后台 | ✓ | ✓ | `contract.py` 除外 |

`layout.json` 的桌位坐标是 Unity 世界坐标。线 A 可以使用；线 B 两道题都不能用（契约 §8.2），两道题各自允许的输入见契约 §8，报告中披露实际输入。

### 5.2 ROS 话题分类（线 B）

| 类别 | 话题 | 你能做什么 |
| --- | --- | --- |
| 传感器输入 | `/go2/training/camera/image_raw`（rgb8，运营场景 960×960、5 Hz）、`/go2/training/camera/camera_info`、`/clock`（与相机同帧）、`/go2/training/lidar/attitude`（仅 roll/pitch）：两题都可订阅。`/go2/training/lidar/ranges`（32FC1，9×480）、`/utlidar/cloud`、`/go2/training/lidar/status`：仅题一可订阅（契约 §8） | 订阅，可作导航输入 |
| 运动就绪标志 | `/go2/simulation/motion_status`、`/go2/simulation/navigation_status` | 订阅（只有标志，没有位姿） |
| 任务协议（输入） | `/go2/training/mission`、`/go2/training/reset`、`/go2/training/layout/session` 与 `/go2/training/layout/ready`（会话握手，两题都要）、`/go2/training/evaluation`（**只能用于记账和自查，禁止作导航输入**） | 订阅 |
| 任务协议（输出） | 必需：`/go2/training/task`、`/go2/training/status`、`/go2/training/mission/status`、`/go2/training/layout/navigation_status`（会话握手，契约 §5.5）；辅助：`/go2/training/control_status`、`/go2/training/cmd_vel`（仅供 Dashboard 展示）、`/go2/training/navigation/cancel` | 发布（骨架已接好） |
| 网关指令通路 | `/go2/simulation/command`（由网关发布）、`/go2/simulation/control`（Unity 下发会话） | **不要直接发布**；通过 `status` 中的 `linear_mps` / `angular_rps` 提出速度请求 |
| 禁用 | `/go2/simulation/render_state`、`/go2/simulation/joint_states`、`/go2/simulation/imu`、`/go2/simulation/control` 中的 `initial_position` / `world`、`/go2/simulation/world_update`、`/go2/simulation/layout/*`，以及 §8 列出的其余内容 | Dashboard 上能看到，**不得接入算法** |

### 5.3 先验知识

| 目录 | 内容 | 用途 |
| --- | --- | --- |
| `sensors/` | `camera_mount.json`（与 `prior/restaurant_prior_v4/camera_mount.json` 相同） | 相机标定，**两题都可用**；题二只有这个目录 |
| `prior/restaurant_prior_v4/`（仅题一） | `map.json`（边界、可行走区、障碍、标记角点、停靠点 `stops`、走廊、`table_id_to_marker_id`、规划包络）、`camera_mount.json`、`localization_landmarks.json`（ArUco 18–21）、`furniture_ownership.json`、`map_identity.json`、`manifest.json`、`aruco_4x4_50_18…21.png` | **运营场景附身狗使用**：17 张桌，`stops.tables` 覆盖 0..16 |
| `prior/restaurant_front_lidar_v1/`（仅题一） | `lidar.json`、`identity.json` | 相机与 LiDAR profile（量程 0.05–20 m、波束布局） |

桌号标记 0..16、厨房标记 49 用 `DICT_4X4_50` 字典。先验地图不是真值：现场椅子和人群可能与地图不同。

### 5.4 假数据、占位与空位

| 项目 | 说明 |
| --- | --- |
| 全部数据集 | 公开的课程假数据（不是真实餐厅数据） |
| `operations_baseline.json` | 假运营方案（Plan v2 形状），没有你的后台或你的方案被拒时使用；"合理但未调优"的起点 |
| `personas.json` | 默认顾客类型与喜好，明文公开，可读可替换；也可经 HTTP 读取（数据目录只有 `personas.blob` 时该接口返回 404）。教师可另给实验数据 |
| `evaluation.arrival_distance_m` | 学生版 Unity 一律发 `-1`，你只能从 `success` 得知结果 |
| `status.model_loaded` | 沿用的旧字段名，含义是"感知链路已就绪"，必须为 `true`（骨架取自 `sensing.perceive()` 返回的 `Percept.ready`，默认 `False`）；以后是否改名：契约 §11 第 5 项，**【待确认】** |
| ROS2 Dashboard 中的 people / surround 条目 | 本作业没有发布者，显示"无发布者"属正常（`layout_navigation` 条目由你的节点发布，是会话握手状态） |
| 留给你的空位 | `make_plan`；`perceive`、`estimate_pose`、`plan`、`track`；自建 RDK X5 工业质检边缘程序和后台 |

---

## 6. 环境要求与常见问题

### 6.1 环境

| 需要 | 版本 / 说明 | 哪条线 |
| --- | --- | --- |
| Unity | 6000.3.28f1，HDRP | A、B |
| Python | 3.9 及以上（数据服务与运营后台） | A、B |
| pytest | 运行 `TeachingKit/tests` 与 ROS 骨架自测时需要 | 可选 |
| Docker | Docker Desktop 或 Docker Engine，含 `docker compose`；两个镜像各约 1.7–1.8 GB | B |
| ROS 2 | Jazzy，在镜像内，无需在宿主机安装 | B |
| 开发板、开发框架和连接方式 | [RDK X5](https://d-robotics.github.io/rdk_x_doc/Quick_start/hardware_introduction/rdk_x5/)；开发框架、界面和连接实现由学生设计 | C |
| 工程获取方式与 Unity 许可 | 【待任课教师填写】 | 全部 |

### 6.2 常见问题

| 现象 | 先查 |
| --- | --- |
| 回执 `status` 一直是 `backend_error`、`errors` 含 `HTTP 501` | `decision.py` 还没实现，或抛了 `NotImplementedError` |
| 回执 `status` 一直是 `no_backend` | 数据服务启动时没有加 `--ops-backend http://127.0.0.1:18150` |
| 回执 `status` 是 `backend_error`、`errors` 含 `timeout` | `make_plan` 超过 2 秒；把耗时计算挪到两日之间预先做好 |
| 回执 `status` 是 `rejected` | 看回执 `errors`；用 `validate_datasets.py --plan` 离线校验；检查四个字段是否齐全、`chairs` / `robots` 是否为整数且在范围内、id 是否存在、鸡蛋等 `integer_qty` 食材是否为整数（旧字段 `prep` / `tables_open` 只会写进 `warnings`，不会导致拒绝） |
| 方案被采纳但 Dashboard 没有订单 | `GET /api/v2/status` 看 `unity_online`、`is_open`；Unity 是否在运营场景 Play |
| 倍速按钮不起作用 / `POST /api/v2/control/speed` 返回 503 | Unity 没有运行或心跳中断（`unity_online: false`）；返回 403 `invalid_host` → 用了 IP、`localhost`、本机主机名以外的域名访问，请改用 IP，或让运行数据服务的同学加 `--allow-host` 该名字；返回 403 `cross_origin` → 请求来自其他网站的页面 |
| 订单、满意度突然清空 | Unity 重新进入 Play 开始了新一轮（新 `run_id`），或数据服务重启；数据只在内存中，需要保留请自己定期拉取保存 |
| 端口被占用（`Address already in use`） | 有旧进程没退出；结束它，或换端口并同步 Unity 设置 |
| 机器狗不动 | `status.state` 是否为 `not_implemented` / `error`；`status.model_loaded` 是否为 true：它取自你的 `sensing.perceive()` 返回的 `Percept.ready`（默认 `False`），只有设为 `True`，网关才认为视觉新鲜并放行速度；`motion_status` 的 `control_ready` / `standing` 是否为 true（刚启动约 2 s 站稳）；Dashboard `runtime` 的 `vision_fresh` / `planning_fresh` / `motion_fresh` 和 `error` |
| 状态不被接受 | `request_id` / `marker_id` 必须与当前 task 一致；JSON 不超过 4096 字符 |
| 到了却判失败 | Unity 用真值距离判定（≤0.85 m），说明定位有偏差或过早上报 `arrived` |
| 附身狗一直不接单 | Unity 面板是否显示 ROS 已连接、MuJoCo 就绪；compose 端口是否为 12100；`docker compose ps` 是否五个服务都在运行；ROS2 Dashboard 的 `layout_navigation` 是否 `startup_ready:true`（会话握手，契约 §5.5） |
| ROS 域 | 固定为 45（运动容器强制要求），靠 compose 独立网络隔离；不要把其他 ROS2 容器接入该网络 |

更多见 [`student/ros2/README.md`](../../../HBUT-RESTAURANT/TeachingKit/student/ros2/README.md) 的"常见问题"。

---

## 7. 已知限制

1. **线 B 联调范围**：Windows FF11 已验证默认融合配置的会话握手、Unity 派单、学生节点接单和传感器更新。骨架从感知阶段开始由学生实现。纯视觉挑战请按契约独立联调。送达与返航按契约验收。
2. **首次构建运动镜像**：在 `TeachingKit/student/ros2/` 先执行 `docker compose build unity-bridge`，再执行 `docker compose build motion`。如任课教师另发离线镜像，可导入后启动。首次构建需要访问 Docker、ROS 及 Python 的依赖源。
3. **先验与节点参数**：骨架 `config/delivery.yaml` 的 `scheme` 默认 `prior_lidar`（题一），`prior_map_path` 默认是 `/prior/restaurant_prior_v4/map.json`（桌 0..16，与运营场景附身狗一致，仅题一读取）。这个文件以 `--params-file /overlay/config/delivery.yaml` 加载，改后 `docker compose restart student` 即可，没有环境变量开关；题二的 `compose.vision-only.yaml` 用 `-p scheme:=vision_only` 覆盖 `scheme`。`compose.yaml` 把 `TeachingKit/student/ros2/prior/` 只读挂载到 `motion` 和 `student` 两个容器的 `/prior/`，把 `sensors/` 挂载到 `student` 的 `/sensors/`；题二的 `student` 只挂载 `sensors/`。`camera_mount_path`、`lidar_profile_path` 两个参数节点不读取，留给你的代码自行使用。
4. **先验地图是静态文件，没有更新机制**：附身狗持有运动会话期间，Unity 拒绝桌位启停和布局变更（契约 §2）；其他时候如果现场桌集合与 `map_identity.json` 的 `active_table_ids` 不一致，Unity 面板显示"先验地图会话未发布（原因）"，附身狗不能工作（这是 Unity 对场景的校验，两道题都受影响）。
5. LiDAR 是理想射线仿真，不是真机 L1 的扫描图样；人物是胶囊碰撞代理体。
6. 路线 C 的采集性能和推理延时取决于所用板卡、相机和模型。记录测试环境、帧率和延迟。
7. 少数文件仍提到学生版没有包含的目录或场景：`Docs/ArtDirection/README.md`（`Validation/`）、先验文件 `prior/restaurant_prior_v4/` 里的来源字段、`Assets/ROS2Training/Resources/PossessedGo2Settings.asset` 的 `priorMapDirectory`（Unity 会自动改用学生目录，见 2.1）。场景以本文和 `TeachingKit/README.md` 列出的运营场景为准。

---

## 8. 第一天建议做的事

1. 读 [`TeachingKit/README.md`](../../../HBUT-RESTAURANT/TeachingKit/README.md)，打开运营场景运行一次，看左上角"运行模式"面板。
2. 启动数据服务，在 Dashboard 上看一个营业日的方案回执、订单、库存流水、满意度和每日汇总；用 NDI 接收端打开 Outside Stream 与 Inside Stream 两路视频。一个营业日在 1× 下约 3600 秒；想快一点，用 Unity 左上角"营业倍速"面板、Dashboard 倍速按钮或 `POST /api/v2/control/speed` 切到 2×–8×（所有模式默认 1×、可调整）。倍速乘在 Inspector 的 `RestaurantSimulator.timeScale`（场景默认 1）之上，评估默认它保持 1。
3. 读你那条线的契约：A → `OPS_BACKEND_API.md`；B → `ROS2_DELIVERY_CONTRACT.md`（特别是 §2、§5、§7、§8，§8 决定你选的那道题能用哪些输入）；C → [路线 C 工业视觉质检项目任务书](TRACK_C_INDUSTRIAL_INSPECTION.md)。
4. 跑通骨架：A 看到回执 `status:"backend_error"`、`errors` 含 `HTTP 501`、当日用基线；再让 `make_plan` 先原样返回 `operations_baseline` 的四个字段，确认回执变成 `adopted`；B 不开 Unity，按 [`student/ros2/README.md`](../../../HBUT-RESTAURANT/TeachingKit/student/ros2/README.md)「不用 Unity 先检查连通性」手工发一个任务（没有任务时 `state` 是 `idle`），看到 `status` 里 `state:"not_implemented"`、`request_id` 为 `demo.mission-1.1.pickup`；C 在独立的 RDK X5 环境验证至少一次相机出流或文件读取。
5. 再开始写你的第一个函数。
