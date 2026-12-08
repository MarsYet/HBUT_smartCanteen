# A 路线（运营管理）证据目录

主 run_id：`93e0dfece6c74dccbd99ed20c41fccc4`（day0–day3 连续四日）

| 目录 | 实验 | 入口文件 |
|---|---|---|
| `_bootstrap` | A-01 数据服务与运营后台联调取证 | `receipt_probeA02_day0.json`、`status.json`、`cameras.json` |
| `A-02_vision` | A-02 双路 NDI AI 视觉识别与误差统计 | `A-02_双路AI视觉识别与误差统计.md`、`a02_error_stats.csv`、`ground_truth_by_round.json` |
| `A-03_day0` / `A-03_day1` / `A-03_day2` | A-03 四日经营归因分析 | `A-03_day2/A-03_四日经营归因分析.md`、`summary_all_days_run2.json`、`sat_decomp.json`、`peak_analysis.json` |
| `A-04_diagnosis` | A-04 采购与损耗校准 | `A-04_采购与损耗校准.md`、`ledger_day0/1.json`、`inventory_now.json` |
| `A-05_compare` | A-05 v1/v2 策略对比 | `A-05_策略方案对比.md`、`controlled_compare_day1_3.json`、`versions/decision_v1.py`、`versions/decision_v2.py` |
| `A-05_visual` | A-02 前置：NDI 接收探针脚本 | `ndi_capture.py` |

索引与登记：

- 证据总索引 `evidence/_index/evidence_index.csv`
- AI 使用登记 `evidence/_ai/ai_usage_log.csv`

最终交付文档：`A路线执行记录.docx`（工程 output 目录）。

## 口径提示

- 餐区真值 `in_seat` 由 `guest_seated − guest_left` 差分得到，开放餐椅口径为 `chairs_applied`（day0–2 为 26，day3 为 30）。
- NDI 元数据 `seats`（56，可见 37）为视野内模型座位，不等同于业务开放餐椅，报告中须分开表述。
- AI 视觉计数仅作观测校验通道，不参与控制决策。
