# AI 实验执行记录（A 线已启动）— 2026-12-05

> 依据《AI实验规范（2026-12-05）》执行。本记录只写已发生、有证据的事实；无证据的判断一律标注"待验证"。

## 1. 规范落地状态（门禁 G-01）

| 项 | 要求 | 实际 | 结论 |
| --- | --- | --- | --- |
| `evidence/` 目录树 | A/B/C1/C2/_index/_ai/_templates | 已在 `HBUT-RESTAURANT\evidence` 建立 | 通过 |
| 证据索引 | `_index/evidence_index.csv`，22 条计划记录 | 已建立，A-01、A-02 已回填实测 | 通过 |
| AI 使用登记 | `_ai/ai_usage_log.csv` | 已登记 2 条（AX-01 Unity 自动化、AX-01 make_plan 起草） | 通过 |
| 复现命令模板 | `_templates/repro_A-01.cmd.md` | 已建立 | 通过 |

## 2. A 线执行结果

### 2.1 环境与链路

| 组件 | 状态 | 证据 |
| --- | --- | --- |
| 数据服务 18140 | 启动（`python -m data_service --ops-backend http://127.0.0.1:18150`） | `evidence/A/_bootstrap/status*.json` |
| 运营后台 18150 | 启动（`python -m ops_backend`） | `evidence/A/_bootstrap/ops_backend_day0.json` |
| Unity 场景 | Play 运行，自动运营模式，day0 phase=Open | `output/unity_autops_replay.png` |

### 2.2 A-01 数据服务与 run_id（状态：通过）

- `/api/v2/status` 返回 200；Unity 进入运行后 `run_id` 由 `null` 变为实际值，`unity_online=true`。
- 首轮（后台未接）：`run_id=9e6f9b97…`，`plan_status=no_backend`，回执 `source=baseline`。
- 复核轮（后台已接）：`run_id=1f589e0a85624e2bb19c5d67a3c381cb`，`plan_status=adopted`，`chairs_applied=26`。

### 2.3 A-02 方案被采纳（状态：通过）

| 项 | 结果 |
| --- | --- |
| 触发 | `POST /api/v2/sim/plan?run_id=probeA02&day=0`（`X-HBUT-Simulation: 1`） |
| 回执 | `status=adopted`，`source=backend`，`errors=[]`，`warnings=[]` |
| 后台时延 | `backend_latency_ms=32`（探针）／`16`（Unity 真实轮），均远小于 2 s |
| 生效方案 | `chairs=26`、`robots=2`、6 道菜全开、15 类食材采购（蛋 111 枚整数） |
| 椅子分配 | 7 桌共 26 椅（按 `chair_order` 固定规则） |
| 复现 | 离线 `validate_datasets.py` 校验 Plan 合法；18150 直连 200 / 492 ms |

### 2.4 make_plan 算法口径（AI 起草 v1，待本人逐行复核）

1. 需求：`Σ arrivals.passers_by_per_hour(10..20) × enter_probability(0.9)` = 220.5 人，再用"椅子数 × 可进店窗口 660 min ÷ 单客占用 40 min"封顶。
2. 椅子：峰值小时进店率 43×0.9≈38.7 人/h × 40 min ÷ 60 = 25.8 → 取 26（椅子不计成本，但多开只会放大缺菜风险）。
3. 菜单与采购：菜单全开提高偏好命中；份数按历史 `dishes_ordered` 比例分摊，首日均分（220.5÷6≈36.8 份/道）；食材需求 = Σ份数×配方 − `usable_today`，非整数食材向上取到 0.05 kg，`integer_qty` 取整；采购为 0 的菜自动从菜单剔除。
4. 机器狗：峰值出餐率 × 单趟耗时（2×20 m÷1.5 m/s + 1.5 s 取货 + 2 s 交接 ≈ 30 s）→ 理论 0.45 只，取 ceil+1 = 2 只，成本 100 元/日。

需复核常量：`AVG_TRIP_ONE_WAY_M=20`、`DWELL_OVERHEAD_MIN=5`、历史融合权重 0.6/0.4、采购粒度 0.05 kg、robots 余量 +1。

## 3. 代码与文件改动（须在个人报告中披露）

| 文件 | 改动 | 性质 |
| --- | --- | --- |
| `TeachingKit\student\ops_backend\decision.py` | 实现 `make_plan`（约 190 行） | AI 起草，待本人复核，已在 `ai_usage_log.csv` 登记 AX-01 |
| `Assets\Editor\EdamAutoRunBootstrap.cs` | 新增一次性编辑器脚本，自动 Play 并切自动运营 | AI 生成，答辩前可删除并改手动操作 |
| `Assets\Editor\EdamRestartPlay.cs` | 新增后已置空，仅用于重启 Play | 需删除 |

## 4. 下一步（按规范顺序）

| 编号 | 实验单元 | 待办 |
| --- | --- | --- |
| A-03 | 一日运营数据采集 | day0 打烊后取 `/api/v2/summary`，记录 orders、revenue、满意度均值、waste |
| A-04 | 缺菜与损耗诊断 | 用 `no_dish` 计分与 `waste_cost_fen` 反向校准采购系数 |
| A-05 | 方案对比 | 至少两版方案（基线 vs 本算法）同日重复对照，固定 seed 20261102 |
| AX-02 | 两路 NDI 视觉统计 | 工程内无骨架，需自研；当前未启动 |
| B 线 | 机器人送餐 | 四模块未实现，待 A 线 day0 数据落定后启动 |
| C-1 | 桌边点餐与前台结账 | 18132 面板与终端应用未就绪 |

## 5. 未完成与风险

- day0 完整营业数据尚未取得（Unity 正在 8× 倍速运行中）。
- 规范中"本人复核"环节尚未签字，`ai_usage_log.csv` 的 `reviewer` 字段为空。
- Unity 端两个编辑器辅助脚本仍在工程内，属于提交前清理项。
