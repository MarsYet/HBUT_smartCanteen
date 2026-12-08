# B 线：Unity 运行态关闭自动下单/自动派单 核查报告

时间：2026-12-07 11:1x（本地）｜工程：HBUT-RESTAURANT（Unity 6000.3.28f1）｜运行态：Play + Ros2Simulation，ROS 12100 已连接

## 一、结论

**未能关闭，且在当前约束下（不改脚本、不改/不保存场景）无法从 Unity 运行态关闭。**

- 自动下单仍在持续：session `08b5e70277624513bcda1e46946b593c`，两分钟内 `generation` 15 → 16，`mission-16` 已下发（stage=cancelled）。
- 关闭后 navigation_status 状态：任务未达成，因此不存在"关闭后的状态"；当前为持续派单/取消循环。
- 关闭入口缺失的原因见第四节：派单不是定时器，而是"顾客点餐成功即派单"，且业务准入开关被硬编码。

## 二、Play 运行态 UI 逐项核查（第一步）

源码级穷举了工程内全部运行态 UI 入口：`void OnGUI` 共 15 处，全部交互控件调用（`Button(` / `Toggle(` / `LabelButtons(`）共 10 处。结论：**没有任何"自动下单 / 自动派单 / 暂停仿真 / 停止业务 / 清空订单"类开关**。

| 面板 | 位置 | 实际内容 | 是否含停单开关 |
|---|---|---|---|
| 运行模式 | 左上 | 三个 Toggle：自动运营模式 / ROS2 仿真模式 / 嵌入式仿真模式 | 否（切模式反而会断开 ROS2 绑定） |
| 营业倍速 | 左上 | 1/2/3/4/8/16/32× 按钮，仅有加速档 | 否（无 0× / 暂停档） |
| Go2 自动送餐车队 | 左上 | 纯状态显示："数量上限 N 台 · 按当日运营方案（营业中不可改）"、工作数/可用数 | 否（无按钮，营业中不可改） |
| 模拟设置（演示设置） | 左侧 | 相机机位、时间/日光、自由观察速度、鼠标灵敏度 | 否（纯演示项） |
| 模式状态与操作 | 右上 | ROS2 模式下仅提示"全部自动运行及各路线建议"；"再来一位顾客 / 打开点餐窗口"仅在嵌入式顾客模式出现 | 否 |
| 日状态 HUD | — | 只显示营业状态文案（营业中 / 停止进店 / 已打烊） | 否 |
| 日终报告 | — | 仅在日终弹出，按钮为进入下一天 / 调整参数等 | 否 |
| B 线 HUD | 底部 | 视角切换；"上一桌− / 下一桌+ / 直达送餐 / 完整往返 / 取消本次任务"。后四个仅 `TeacherDemoMode` 时出现，而该模式硬编码 false，当前不显示 | 否 |

## 三、暂停 / 订单队列（第二步）

- 无任何"暂停仿真 / 停止业务"按钮或菜单：工程内 `MenuItem` 穷举结果只有 Run Mode/Log Status、ROS2/Prior route/* 、数据集导出、外观重建等，无停单项。
- 订单队列容量未在 UI 暴露，只在 Hierarchy 的 `Restaurant Simulator` 对象上作为 Inspector 字面字段存在：
  - `maxQueueSize: 10`、`maxActiveCustomers: 30`、`go2RobotLimit: 5`、`go2GuestsPerRobot: 6`、`baseTimeScale: 1`
- 这两个字段**运行态修改无效且有害**：
  - `RestaurantSimulator.cs:570-571` 仅在配置初始化时用数据集重算它们（`maxQueueSize = data.Arrivals.entry.queue_cap`），进店判定用的是 `RestaurantOperationsRuntime.QueueCapacityOverride => Model.Arrivals.entry.queue_cap`（数据集值），Inspector 运行态改值不参与进店判定。
  - `maxActiveCustomers` 同时参与 MuJoCo 世界导出（动态代理 `Go2PatronProxyPool` 容量与此绑定），运行态改动会破坏 `world_bound/physics_valid`，导致 motion 失效，故不可用。
- `baseTimeScale` 为 int（最小 1），设 0 会把 `Time.timeScale` 归零，物理与 ROS 桥一起冻结，不能用于测试。

## 四、Scene 层级（第三步）与触发链路（第四步）

Hierarchy 中与订单/派单相关的唯一根对象是 `Restaurant Simulator`（挂 `RestaurantSimulator` + `ModularPersonFactory`）。派单不在该组件的可调字段里，而是由运行时组合对象 `PossessedDeliveryRouter` 承担（普通类，非 MonoBehaviour，Inspector 不可见、不可禁用）。

自动下单的完整触发链：

1. A 线餐厅运营持续让顾客进店（`RestaurantOperationsRuntime` 的 arrivals，受数据集 `open_hour ~ last_entry_hour ~ close_hour` 门控，`RestaurantOperationsRuntime.cs:439-448`）。
2. 顾客入座后自动点餐（`CustomerAgent.cs:681`，`autoOrderResolved == false` 分支）。
3. 订单走交付接口 → `PossessedDeliveryRouter.RequestDelivery`（`PossessedDeliveryRouter.cs:164-181`），入 `pending` 队列。
4. 每帧 `Tick()`（`PossessedDeliveryRouter.cs:209-236`）调用 `TryStartNext()`（同文件 245 起），取队首桌号 → `StartMission(tableId)` → `bridge.StartMission`。
5. `RestaurantPossessedGo2.StartMission/BeginMission`（`RestaurantPossessedGo2.cs:329-344`）→ 发布 `/go2/training/mission`（同文件 594-608），`mission_id = <session>.g<generation>.mission-<serial>`。

准入条件（关键）：`AcceptsBusinessMissions = bound && !TeacherDemoMode && missionTable == null`（`RestaurantPossessedGo2.cs:88`）。而 `TeacherDemoMode => RestaurantRobotModeContract.TeacherRos2DemoEnabled && ...`，其中 `TeacherRos2DemoEnabled` 在 `RestaurantRobotModeContract.cs:21-27` **硬编码 `return false`**，没有任何 EditorPrefs / 配置键可切换。因此只要机械狗已绑定且有顾客订单，就必然持续派单。

派单时机：不是定时器，而是"顾客点餐成功即入队、下一帧立刻派单"；上一单结束（成功或失败）后立即接下一单。表面上约 4 分钟的间隔，实际是 delivery 腿跑满 240 s `leg_timeout` 造成的，空窗不足 2 s。

Game 视图之外的入口：**不存在**。运行态配置可读键只有 `RosPort / DeviceUrl / DataDir / RuntimeJsonFile / DayAutoAdvanceSeconds / CommandLineFlag`，无停单键；`DataDir` 改指空数据集需改配置并重启 Play，且会连带破坏路线资源。18190 dashboard 只读；`/go2/training/navigation/cancel` 只能取消当前单（且需未被处理过的 request_id），不能关派单。

## 五、可行替代方案

**方案 A（推荐，仅 1 行代码改动，不动场景与资产）**
把 `Assets/Scripts/Core/RestaurantRobotModeContract.cs` 第 25 行 `return false;` 改为 `return true;`（即启用仓库自带的"教师 B 线：空场 Go2"模式）。效果：
- `AcceptsBusinessMissions = false` → `TryStartNext()` 直接 return，业务派单彻底停止；
- 顾客不进店（该模式即空场），`pending` 队列保持空；
- 机械狗仍绑定 ROS2 通道，手动 `cmd_vel` 可正常下发，正好满足纯转向测试。
代价：需 Stop Play → 改一行 → 重新 Play → 运行态切 ROS2 → 重新 acquire（约 3-5 分钟）。这属于修改脚本，需你授权。

**方案 B（零改动，不可行，已排除）**
利用两单之间的空窗做 15 s 纯转向。实测每单 240 s 超时后立即接下一单，空窗 < 2 s，无法获得干净数据。

**方案 C（零改动，不可行，已排除）**
停 A 线数据服务以阻断进店方案。当前 18140（dataserviceUrl）、18132（嵌入式设备）均无监听，进店方案走本地数据集回退，停服无效。

## 六、当前实测状态（作为后续对照基线）

- session_id `08b5e70277624513bcda1e46946b593c`，map_sha256 `8a4e5825ea7c56f281d96a0ff68b28b4ecb6c8eb6767373557ce42243afc7203`（与既有稳定值一致）
- `generation` 15 → 16（2 分钟内），`mission-16` stage=`cancelled`
- 自动派单累计已到 mission-16（上一轮观测止于 mission-8），全部 delivery 腿超时