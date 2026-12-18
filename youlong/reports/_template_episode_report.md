# Episode 复盘报告模板

> 复制为 `reports/<date>_<episode-id>_report.md` 填写。数值必须来自同 episode 的
> `summary.json` / `decisions.jsonl`，不要凭记忆写。

## 1. 基本信息

| 项 | 值 |
|---|---|
| Episode | `<episode-id>` |
| 时间 | `<started_at>` → `<ended_at>` |
| Mission | `<goal>` |
| 后端/模型 | `<cloud/local>` / `<model>` |
| 影子模式 | `<true/false>`；`actuation_enabled=<true/false>` |
| 环境 | `sim` / `real(AGX)`；git `<sha>` |

## 2. 结果

- 任务结果：`success / partial / failed / aborted`（对应 `summary.json.task_success`）
- 技能序列：`start → go_to → align_to_class → …`
- 关键指标：决策数 / 非法动作数 / 决策 P95 延迟 / 技能失败数 / 人工干预次数
- 安全事件：`estop` 次数、越界拒绝次数、超时次数

## 3. 过程（时间线）

| 时间 | 决策/技能 | 观察摘要 | 结果 | 备注 |
|---|---|---|---|---|
| … | … | … | … | … |

## 4. 失败与异常分析

- 每个失败：是**感知**（没看到/看错）、**决策**（选错技能/参数）、**执行**（超时/被拒）
  还是**环境**（水流/遮挡/出界）？
- 可复现性：同 bag 回放是否重现？
- 是否触发安全兜底？兜底是否及时/正确？

## 5. 改进项（按优先级）

| # | 改进 | 类型（prompt/skill/参数/安全/数据） | 验证方式 |
|---|---|---|---|
| 1 | … | … | … |

## 6. 数据留存

- `decisions.jsonl` 路径 / 行数：
- bag 路径（如有）：
- 采样图目录（如有）：
