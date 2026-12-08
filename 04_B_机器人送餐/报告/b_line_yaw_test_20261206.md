---
AIGC:
    Label: "1"
    ContentProducer: 001191440300708461136T1XGW3
    ProduceID: 080a5c06cc96251482179d79e2cb80a0_d4b307acf18111f1913e525400dc9a98
    ReservedCode1: GigbogYWOh9ziDCjpOfcHohTTGn/5Eu5TKVYb7iM+QUcQYWoGkWaZ9mGTo1vcO6eLw21wPoM8nJTYy60FhOa6Xxlo608bNqJGln0psB+ll/fP/ime2fSu3CfmGfMR72tAFY9BgCFbuni0wqnJ0V6vRfds1LgChrrLoFP4riJBja/ZE0/DfZa/tvemL8=
    ContentPropagator: 001191440300708461136T1XGW3
    PropagateID: 080a5c06cc96251482179d79e2cb80a0_d4b307acf18111f1913e525400dc9a98
    ReservedCode2: GigbogYWOh9ziDCjpOfcHohTTGn/5Eu5TKVYb7iM+QUcQYWoGkWaZ9mGTo1vcO6eLw21wPoM8nJTYy60FhOa6Xxlo608bNqJGln0psB+ll/fP/ime2fSu3CfmGfMR72tAFY9BgCFbuni0wqnJ0V6vRfds1LgChrrLoFP4riJBja/ZE0/DfZa/tvemL8=
---

﻿# B 线纯转向实测记录（第一次尝试，未通过）

时间：2026-12-06 22:5x，限时 8 分钟实际超时约 6 分钟后中止。
约束遵守：未改代码、未重启容器、未关闭 Unity。

## 1. 环境就绪确认

| 字段 | 值 |
|---|---|
| session_id | 885d5a168b5b402aa6687db34900b290 |
| generation / robot_id | 1 / go2-ros |
| world_bound / dynamic_world_bound | true / true |
| physics_valid / physics_time | true / 73.6~80 s |
| standing / control_ready | true / true（测试前） |
| fault_latched / error | false / "" |
| controller_qualified | false（参数修改后的已知状态） |
| base_height 实测 | 0.2800 ~ 0.2984 m（站立 0.2984，测试期间 0.2802~0.2910） |
| foot_contact_count / nonfoot_contact_count | 4 / 0 |
| rejected_messages（测试前） | 17 |

base_height 在 0.28~0.5 允许区间内，nonfoot_contacts=0，满足站立与足端接触判据。

## 2. 命令注入尝试

向 /go2/simulation/command 发布带 identity tag（session_id / generation / robot_id / sequence / request_id / vx / vy / wz）的 JSON 命令：
- 段1：wz=+0.2、vx=0，持续 5 s
- 段2：wz=-0.2、vx=0，持续 4.92 s
- 段3：wz=0，1.5 s

## 3. 实测结果

| 段 | Δyaw | 时长 | 平均偏航速率 | 机身净位移 | rejected 增量 | wz 实际生效帧 |
|---|---|---|---|---|---|---|
| +0.2 | -0.15° (-0.0026 rad) | 5.00 s | -0.0005 rad/s | 0.0089 m | +97 | 13/101 |
| -0.2 | -0.30° (-0.0052 rad) | 4.92 s | -0.0011 rad/s | 0.0155 m | +93 | 14/100 |
| 停止 | +0.67° | 1.50 s | 0.0077 rad/s | 0.0057 m | +26 | 4/30 |

- fault_latched 全程 false，error 为空，nonfoot_contacts 全程 0。
- 命令基本未被采纳：applied_velocity_command 中 |wz|>0.05 的帧占比仅约 13%，rejected_messages 由 17 增至 237（+220）。

## 4. 失败原因

render_state 的 last_rejection = `command sequence replay`。

外部 publisher 从 sequence=1 开始注入，而 Unity 会话已消费到约 1500+ 序号，SessionGate 判定为序号回放并拒绝，命令未进入控制器。因此本轮数据反映的是"命令未下发"，不能作为步态转向能力结论。

## 5. 恢复动作

测试结束后补发零速命令（sequence 从 1000000 起）恢复会话：control_ready=True、standing=True、applied=[0,0,0]、error 为空；rejected_messages 累计 293，fault_latched 仍为 false。Unity 会话与 world 绑定未被破坏。

## 6. 下一轮正确做法

1. 先订阅 /go2/simulation/command 读取 Unity 当前 sequence 与 request_id，从 sequence+1 续发同 tag 命令，避免 replay 判定。
2. 或改走 /go2/training/cmd_vel 由 gateway 生成带正确序号的命令（Unity 派单链路），再以 applied_velocity_command 与 yaw 折算偏航速率。
3. 判据仍为：平均偏航速率 >= 0.1 rad/s、机身净位移 <= 0.1 m、nonfoot_contacts=0、rejected 增量 <= 10。
*（内容由AI生成，仅供参考）*
