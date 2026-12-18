# Agent E2E helpers (MVP)

统一入口（默认三色flare在门两侧、门洞和进出通道留空的布局）：仓库根目录运行`./start.sh`。
当前端口已运行时会给出面板地址；`./start.sh --restart`在所选ROS域中重新启动
本项目的仿真、感知、在线agent和面板。Ctrl+C按本次运行的独立标记清理所有节点，
包括ROS launch另建会话的仿真器/子进程；未退出的进程依次收到INT、TERM、KILL。
`./start.sh --stop`可清理旧启动器遗留的本项目节点，默认仅处理域44。
其他域通过`YOULONG_ROS_DOMAIN_ID=...`显式选择。日志位于
`youlong/runs/`。密钥应已在终端环境中，脚本不会打印密钥。

当前默认场景和全艇扫掠体积证明见[新布局说明](../../docs/agent/clear_gate_layout.md)。
旧版门洞内布杆的hard场景及失败日志仅保留为历史，不再作为默认场景。

- `run_mock_headless.sh` — 无 key、无 GPU 的最小闭环：headless SIL + `uv_agent` mock 后端，
  默认脚本 `start → move_to_point(1,0,0,0) → hold → final`；输出 episode 在 `youlong/episodes/`。
- `fake_openai_server.py` — 本地 OpenAI 兼容 stub（127.0.0.1:18080），用于验证
  `backend:=online` 的 HTTP/JSON 路径（**不是**真实模型）。
- `mock_task_script.json` — 包含 `run_task` 的 mock 决策脚本（配合 `llm_mock_script_file`）。

真实在线模型只需设置 `AGENT_LLM_BASE_URL/MODEL/API_KEY`，见 `docs/agent/mvp_status.md` §3。

## SAUVC guarded simulation

Use three terminals from the repository root, all in ROS domain42. The agent
terminal must already have the online credentials in its environment.

```bash
# 1. Simulation, control and YOLO (default: original agent_test layout)
bash scripts/agent_e2e/run_sauvc_sim.sh
# 2. Dashboard
SCENE="$PWD/workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_agent_test.scn" ROS_DOMAIN_ID=42 bash visualization/run_dashboard.sh
# 3. Online agent, with phase constraints and a static rounded survey
bash scripts/agent_e2e/run_guarded_sauvc.sh
```

For the relocated layout, stop the previous simulation/agent and select matching
scene and survey before restarting. Do not reuse the original survey:

```bash
# Terminal 1
SCENARIO=sauvc_2026_finals_agent_relocated.scn bash scripts/agent_e2e/run_sauvc_sim.sh
# Terminal 2
SCENE="$PWD/workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_agent_relocated.scn" ROS_DOMAIN_ID=42 bash visualization/run_dashboard.sh
# Terminal 3
MISSION_PROFILE="$PWD/workspace_auv/src/uv_agent/config/sauvc_finals_relocated_profile.yaml" bash scripts/agent_e2e/run_guarded_sauvc.sh
```

The English mission is shared across layouts. `MISSION_FILE` can select another
mission; `MISSION_PROFILE` selects the pre-launch survey. The agent never reads a
scene file. Dashboard: <http://127.0.0.1:8099/>.

Independent verification is optional and separate from agent inputs. Source ROS
and `workspace_auv/install/setup.bash`, set `ROS_DOMAIN_ID=42`, then start recording
before launching the agent. Choose a fresh output path; existing data is never
appended to another attempt:

```bash
python3 scripts/agent_e2e/record_gate_audit.py --output /tmp/attempt-poses.jsonl
python3 scripts/agent_e2e/verify_gate_audit.py \
 --scene workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_agent_relocated.scn \
 --poses /tmp/attempt-poses.jsonl --report /tmp/attempt-report.json
```

The offline verifier checks the recorded vehicle envelope against the selected
gate, full forward clearance and post-departure surfacing. Its scene truth is
never sent to the agent and is not an official competition collision referee.
