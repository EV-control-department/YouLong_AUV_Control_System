# youlong —— 游龙（AUV Agent）运行数据目录

> **这是什么**：`uv_agent`（代号「游龙 / YouLong」，Agent 暂时名字）在调试与比赛期间的
> **日志、报告、记忆**的落盘根目录。**不是代码、不是配置、不是数据集的替代品**。
>
> **代码/配置在哪**：`workspace_auv/src/uv_agent/`（代码、prompt、技能 schema）与
> `workspace_auv/src/uv_agent/config/`（后端、安全上限、宏库模板）。
> 本目录只放**运行产物**：一次运行一个 episode、跨运行的小体量记忆、可读报告、调试日志。
>
> **设计原则**：
> 1. **一切可复盘**：每个 decision 都能回答"看到了什么 → 为什么这么决策 → 技能结果如何"。
> 2. **机器可读优先**：`.jsonl` / `.json` 是事实，`.md` 是给人看的摘要。
> 3. **小体量入库、大体量忽略**：`memory/` 是 KB 级；`episodes/`、`logs/`、`tmp/` 默认不入库。
> 4. **不存密钥、不存不必要的图像**：日志里禁止出现 API key；图像默认只在 episode 里采样保存。

---

## 1. 目录结构

```
youlong/
├── README.md                     # 本文件（入库）
├── .gitignore                    # 运行数据忽略规则（入库）
├── episodes/                     # 每次运行一个目录（默认不入库，保留最近 N 个）
│   └── 2026-10-20T18-30-00_sauvc-run1/
│       ├── meta.json             # episode 元信息 + 结果 + 统计
│       ├── decisions.jsonl       # 每个决策一行（事实源）
│       ├── summary.json          # 从 decisions 聚合的指标（可对比历史 run）
│       ├── report.md             # 人看的复盘报告（可自动生成）
│       ├── notes.md              # 人工/复盘备注（可选）
│       ├── images/               # 采样帧（可选，默认关闭；只存给 VLM 的图）
│       ├── llm_raw.jsonl         # 后端原始请求/响应（可选 debug，已脱敏）
│       └── bag/                  # 可选 mcap 录包（大；通常另存他处，这里只放指针）
├── memory/                       # 跨 episode 小体量记忆（默认入库，KB 级）
│   ├── object_registry.json      # 物体记忆（带 last_seen / origin_generation）
│   ├── speed_model.json          # 实测速度模型（timeout 自校准用）
│   ├── mission_history.jsonl     # mission 历史摘要
│   ├── class_map.json            # 权威类别表快照（与权重绑定）
│   ├── skills/                   # 宏库（MacroSpec JSON，人工审阅后入库）
│   └── notes.md                  # 人类维护的现场经验（可选）
├── reports/                      # 评测/复盘/事故报告（Markdown + JSON，入库）
│   ├── _template_episode_report.md
│   └── 2026-10-20_eval_qwen4b_vs_cloud.md
├── logs/                         # 运行日志（滚动、默认不入库）
├── tmp/                          # 临时文件（可随时清空）
└── .gitkeep 等占位文件
```

> `episodes/`、`logs/`、`tmp/` 由 `.gitignore` 忽略；`memory/` 与 `reports/` 默认入库
> （memory 会在 `.gitignore` 里只放行 `*.json` / `*.jsonl` / `skills/*.json` 与 `notes.md`，
> 现场设备相关的临时文件仍被忽略）。

---

## 2. 路径与配置

| 项 | 约定 |
|---|---|
| **默认根** | `<仓库根>/youlong`（从 `uv_agent` 源码逐级向上找 `.git`，**不要按 `__file__` 层数**，同 `vision._find_repo_root` 的教训） |
| **ROS 参数** | `youlong_root`（str，默认 `''` = 自动）；`store_images`（bool，默认 false）；`debug_llm_raw`（bool，默认 false） |
| **环境变量** | `YOULONG_DATA_DIR`（优先级高于参数自动值，便于比赛现场指到大盘） |
| **实机 fallback** | 找不到仓库根 → `~/.ros/youlong`；目录不可写 → 只打 ROS 日志，**不影响运动/安全** |
| **清理** | `logs/` 滚动（单文件 20 MB × 5）；`episodes/` 保留最近 30 个或 2 GB（可配）；`tmp/` 启动时可清空 |

---

## 3. 文件格式（第一版，schema_version=1）

### 3.1 `episodes/<id>/meta.json`

```jsonc
{
  "schema_version": 1,
  "episode_id": "2026-10-20T18-30-00_sauvc-run1",
  "started_at": "2026-10-20T18:30:00+08:00",
  "ended_at": "2026-10-20T18:36:12+08:00",
  "mission": {"goal": "从起点过门，巡线并投放信标", "rules": "SAUVC 2026", "source": "human"},
  "backend": {"kind": "cloud", "provider": "deepseek", "model": "deepseek-flash"},
  "flags": {"actuation_enabled": true, "sim_mode": true, "shadow": false},
  "environment": {"repo_git": "<sha>", "ros_distro": "jazzy", "robot": "xunyun"},
  "result": {"status": "success", "summary": "完成 4/5 个技能，最后自动收船"},
  "stats": {
    "decisions": 37, "skill_calls": 21, "invalid_actions": 0,
    "estop_count": 0, "interventions": 0, "duration_s": 372
  }
}
```

### 3.2 `episodes/<id>/decisions.jsonl`（每行一个 JSON）

```jsonc
{
  "seq": 17, "ts": "2026-10-20T18:32:03.412+08:00", "mission_step": 3,
  "observation_digest": {
    "pose": [1.2, -0.4, 1.0, -12.0],
    "objects": 2, "front_image": "images/00017_front.jpg",
    "stale": {"pose_age_s": 0.12, "objects_age_s": 0.4}
  },
  "backend": {"kind": "cloud", "model": "deepseek-flash", "latency_ms": 2410,
              "prompt_tokens": 1824, "image_tokens": 1024},
  "llm_output": "{\"thought\":\"...\",\"skill\":\"go_to\",\"params\":{...}}",
  "parsed_action": {"skill": "go_to", "params": {"x": 3.0, "y": 0.5, "z": 1.0, "yaw": 0.0}},
  "validation": {"ok": true, "reason": ""},
  "skill_call": {"goal_id": "…", "timeout_s": 18.0},
  "skill_result": {"success": true, "message": "", "elapsed_s": 11.4,
                   "data": {"final_pose": [3.02, 0.48, 1.01, 0.2]}}
}
```

### 3.3 `episodes/<id>/summary.json`

```jsonc
{
  "schema_version": 1, "episode_id": "…",
  "task_success": true,
  "skill_sequence": ["start", "go_to", "align_to_class", "run_task:follow_line", "finish"],
  "metrics": {"decisions": 37, "invalid_json_rate": 0.0, "tool_call_valid_rate": 1.0,
              "latency_p50_ms": 2300, "latency_p95_ms": 5100,
              "prompt_tokens": 68000, "completion_tokens": 3100,
              "distance_travelled_m": 12.4},
  "safety": {"estop_count": 0, "rejected_actions": 0, "interventions": 0},
  "notes": ["align 第一次超时，第二次成功后继续"]
}
```

### 3.4 `memory/object_registry.json`

```jsonc
{
  "schema_version": 1,
  "updated_at": "2026-10-20T18:35:00+08:00",
  "origin_generation": 3,          // 每次 START +1；旧 generation 的条目一律不可信
  "ttl_s": 120,
  "objects": [
    {"class_id": 3, "class_name": "arrow", "instance_id": 0,
     "world": [2.1, -1.4, 2.0], "confidence": 0.83, "num_obs": 14,
     "first_seen": "…", "last_seen": "…", "mission_id": "…"}
  ]
}
```

### 3.5 `memory/speed_model.json`（timeout 自校准）

```jsonc
{
  "schema_version": 1,
  "updated_at": "…",
  "samples": 42,
  "v_xy_p20_mps": 0.22,            // 实测横向速度的 20 分位（保守值）
  "v_z_p20_mps": 0.13,
  "omega_yaw_p20_dps": 14.0,
  "timeout_scale": 1.0,            // 现场调大/调小的倍率（人工可改）
  "source_episodes": ["…"]
}
```

### 3.6 `memory/skills/<name>.json`（宏库）

宏格式见计划书 §8.1；本目录只存放在 sim/回放里验证过、且人工审阅过的宏。
`memory/skills/index.json` 记录名称 → 文件、`approved`、`last_verified`。

### 3.7 `reports/*.md`

- 每次 episode 自动生成/人工补一份 `report.md`：目标、技能序列、失败原因、关键决策、改进项；
- 模型/后端对比、评测报告放 `reports/`，与 `summary.json` 的指标对齐；
- 模板见 `reports/_template_episode_report.md`。

---

## 4. 写入者与规则

| 路径 | 谁写 | 规则 |
|---|---|---|
| `episodes/` | `agent` / `supervisor` | 一次运行一个目录；**append-only**（`decisions.jsonl` 不覆盖）；异常退出也要留 meta/summary（降级写） |
| `memory/object_registry.json` | `agent` | 原子写（tmp+rename）；每 START 清空/换代；TTL 过滤后再给 LLM |
| `memory/speed_model.json` | `agent` | 只从成功技能样本更新；有上限/平滑，避免被一次异常带偏 |
| `memory/skills/` | `agent` 提议 + **人工审阅**入目录 | 未 approved 的宏不得在真机执行 |
| `reports/` | `agent` 生成 + 人补 | 报告中的数值必须来自同 episode 的 summary.json |
| `logs/` | 所有节点 | 滚动；不得含 API key；`debug_llm_raw` 默认关 |
| `tmp/` | 任意 | 可随时清空；不得作为唯一存储 |

**硬规则**：

1. **不写密钥**：任何文件不得包含 `DEEPSEEK_API_KEY` 等真实密钥；日志里 `Authorization` 一律脱敏。
2. **不写原始图像除非显式开启**：`store_images:=false`（默认）时只记录图像是否存在/尺寸/哈希，
   不落盘像素；开启时只存**送给 VLM 的那一帧**（已降采样），不存原始 4K 图。
3. **记忆不冒充事实**：`memory/` 只用于"加速/减少搜索"，任何运动决策前必须用当前 observation 核对；
   过期物体（超过 TTL 或 generation 不同）不得直接当目标。
4. **可删除**：删掉 `episodes/`/`logs/`/`tmp/` 不影响系统运行；`memory/` 删掉后 Agent 从零学习。
5. **不做数据库**：JSON/JSONL 够用；要查询时用 `jq`/Python，不要引入服务依赖。

---

## 5. 与其他数据目录的分工

| 目录 | 内容 | 生命周期 |
|---|---|---|
| `youlong/`（本目录） | Agent 决策/日志/记忆/报告 | 调试与比赛全程 |
| `datasets/`（仓库根，gitignore） | `vision save_dataset` 采集的整幅拼接帧（训练/评测原始图） | 采集期 |
| `workspace_auv/uv_recordings/` | 历史 bag 目录（当前为空，未纳入 schema） | 按需 |
| `docs/agent/` | 计划/调研/接口文档（入库） | 长期 |
| `workspace_auv/src/uv_agent/config/` | 配置与宏模板（入库，代码的一部分） | 长期 |

> 本目录的 `memory/skills/` 与 `config/skills/` 的区别：
> **config 是随代码发布的模板/默认宏；memory 是本机运行中沉淀、经审阅的宏。**
> 比赛部署时把验证过的宏从 memory 提升（人工复制）到 config，随版本走。

---

## 6. 与 `uv_mapping` 的先例对齐

`uv_mapping` 已经确立了仓库里的"黑匣子"口径（devlog 2026-10-13）：

- 原始数据用 `ros2 bag record`（不发明自定义落盘格式）；
- 指标用 `metrics.json`（机器可读、可对比历史 run）；
- 记录期只做 QA，分析事后做（`map_replay`）。

本目录沿用同一套：**decisions.jsonl 是事实、summary.json 是指标、report.md 是解读**，
bag 交给 `ros2 bag record`（episode 目录里只记路径/哈希，不搬大文件）。
