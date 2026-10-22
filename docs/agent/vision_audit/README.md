# 视觉 3D 定位审计（2026-10-21）—— 为什么"定位效果远低于应有不确定度"

**问题**：`/perception/objects` 的对象世界坐标误差达 7–24 m，鬼影贴着车走、实例数涨到几百，
`position`/`navigator`/`uv_agent` 都在用这些坐标。

**结论（一句话）**：`position.py` 的前视相机外参（`optical_to_body`）比场景多转了 180°，
把每个前视检测当成像素 `(1-u, 1-v)` 反投影；退化的 3D 最小二乘回退又无条件接受这种镜像射线，
于是"车旁/车后鬼影"被当成真实目标发布。**同一批录像数据，只把外参改对，三角化误差从
2.5–17 m 降到 0.03–0.18 m。**

审计用的数据是 2026-10-21T16-06-10 那次仿真 run（`sauvc_2026_finals_flare_center.scn`，
`SAUVC_sim52.pt`，45 个决策点、24 m 航程）；三份分项报告在本目录：

| 文档 | 内容 |
|---|---|
| `cam_convention.md` | 相机光学系：Stonefish 引擎 → `.scn` rpy → `position.py` 矩阵 → 实拍 bbox 四假设检验 |
| `pixel_pipeline.md` | 像素空间/分辨率/letterbox/类别 id、down 相机与 `camera_ok`、bbox 中心的高度偏差 |
| `estimator_bugs.md` | `position.py` 估计器 D0–D8 缺陷、数值复现、最小补丁与 A/B 实测 |

---

## 1. 根因 D0（主因）：前视 `optical_to_body` 多了 180°

场景 `xunyun_fixed.scn` 前视相机 `<origin rpy="1.5708 0 1.5708">` 严格导出

```
R_b_c(前视) = [[0,0,1],[1,0,0],[0,1,0]]     ← 正确
position.py  = [[0,0,1],[-1,0,0],[0,-1,0]]  ← 再绕光轴转 180°，等价像素 (u,v)→(1-u,1-v)
```

- **引擎侧**：Stonefish `Camera::UpdateTransform`（`Library/src/sensors/vision/Camera.cpp:72-78`）
  取传感器系第 2 列作视线、**取 -第 1 列作 image up**；`OpenGLRealCamera::DrawLDR`
  （`:169-191`）在 `glGetTexImage` 前做 `verticalFlip`。所以发布的 ROS 图就是标准光学约定
  （u 右、v 下），相机系 = 光学系，`optical_to_body` 必须等于场景 `R_b_c`。
- **录像侧**：用 193 个 `front_left` 检测对场景真值做四假设检验，像素残差中位数：
  **H1 直立 8.5 px**（干净子集 4.1 px）/ H2 180°（= 现在的旧矩阵）**410.8 px** /
  H3 水平镜像 391.6 px / H4 垂直翻转 68.3 px。即图像是"直立未镜像"的，错的是代码。
- **为什么一直没被发现**：`test_frames_geometry.py:229` 从场景推出的矩阵是**对的**，但
  `:328` 那个"position.py 一致性"测试只匹配源码字面量；`docs/frames/frame_convention.md §7`
  和 `docs/agent/research/perception.md` 又把错值抄了一遍 → 自证一致。

### 用真实检测数据做的对照（同一批 bbox + 位姿）

`docs/agent/vision_audit/` 下的复现脚本把 45 个决策点的检测按两种矩阵反投影：

| | 射线方向误差（vs 真值） | 多帧三角化误差 |
|---|---|---|
| 旧矩阵（现状） | 中位 **24.3°**，p90 48.5° | 2.5–17.1 m |
| 场景正确矩阵 | 中位 **0.23°**，p90 0.87° | **0.03–0.18 m**（鼓/门柱全 <0.2 m） |

录到的发布值（旧矩阵）：`blue_drump` 中位误差 19.9 m（n=133）、`red_drump` 10.2 m（n=353）、
`gate_red_stick` 13.6 m；16:06 那次 run 里 9 个已发布红鼓实例全部是**距车 0.09–0.38 m 的鬼影**。

> **给"不确定度"的答案**：`ObjectPosition` 里根本没有几何不确定度字段——只有 YOLO
> `confidence` 和 `num_observations`（= 被裁剪的射线数，30 就饱和）。所以下游看到的"高置信度"
> 与几何质量无关。这也是"实际误差远大于应有不确定度"的直接原因：节点从未表达自己的不确定度。

---

## 2. 根因 D1：退化的 3D 最小二乘回退绕过了视差门限

`_intersect_rays_pairwise` 要求视差 ≥ 20°（正确设计），但一对都没通过时会落到
`_intersect_rays_3d`：旧代码只检查 `cond(A) < 1e5`（≈0.2–1° 方向张角）且**没有前向约束**。

- 3 射线束 100% 走到这个回退；日志里 19 246 次交会只有 2 次返回 None（0.01%）。
- 蒙特卡洛：3 射线束、10 Hz、1–3 px 抖动 → 16 m 处深度误差中位 2.0–7.3 m，20 m 处 5.7–11.4 m，
  其中 12–76% 被 `MAX_DISTANCE=50`（对称欧氏距离，不是沿射线距离）放行发布。
- 旧矩阵下更糟：**71.9% 的解存在 t≤0（在相机后面）**，39.1% 落在离某帧车位 <1 m 的地方。

## 3. 根因 D2：多实例关联失控（610 个红鼓实例）

`angle_match_threshold=50°` + "填最少射线的实例" + 无上限新建：三只红鼓在 3–10 m 处张角
25–47°，50° 分不开；鬼影恰在射线上（cos≈1）抢走射线。实测：**610 个红鼓实例，88% 只存 3 条射线，
行驶中 1.6 个/s、约 23 个/m 的速度增长**。EMA（alpha=0.3、永不作废）再把鬼影固化：
24 m 的正确估计被一次鬼影更新拖到 16.9 m，三次到 8.4 m。

---

## 4. 已做的修复

| 文件 | 改动 |
|---|---|
| `workspace_auv/src/uv_perception/uv_perception/position.py` | ① 前视 `optical_to_body` 改为 `[[0,0,1],[1,0,0],[0,1,0]]`（下视本来就对）；② `_intersect_rays_3d` 加 `min_parallax_deg` 同款条件（cond ≤ 1e3）+ 每束射线 `0 < t < MAX_DISTANCE` 前向约束；③ `_associate_ray` 阈值 50°→10°、新增 `max_instances_json`（默认 `{"4":3}`）卡住实例数、匹配不上就丢射线；④ EMA 创新门限（跳变 > 1 m + 25% 距离拒绝）；⑤ `MAX_DISTANCE` 改为沿射线距离；⑥ DEBUG 加 `dropped_unassoc` |
| `workspace_sim/src/uv_sim/test/test_frames_geometry.py` | 把"匹配源码字面量"的一致性测试改成**从场景 `<origin rpy>`/`<specs>` 现算并逐元素对拍**（矩阵、offset、分辨率、hfov），并显式拒绝 180° 翻滚值。已做变异验证：把旧矩阵改回去该测试立刻失败 |
| `docs/frames/frame_convention.md` | §7 矩阵/含义改正（并说明为什么光学系=传感器系）；§8 新增 N4 记录本次修复 |
| `docs/node_parameters.md` | `angle_match_threshold` 默认值、新增 `max_instances_json`、补记估计器门限 |
| `docs/agent/research/perception.md` | 前视矩阵字面量改正 |
| `docs/agent/vision_audit/` | 本次三份分项报告 + 复现脚本（`scratch/`，含旧/新 `position.py` A/B 副本与 harness） |

**验证**（本次改动后实跑）：

```
python3 -m pytest workspace_sim/src/uv_sim/test/test_frames_geometry.py -q   # 23 passed
python3 scripts/check_docs_contract.py --check                              # 全绿
```

合成回放（`scratch/harness.py` + 正确外参，10 Hz、双侧相机）：

| 场景 | 修复后 |
|---|---|
| 直行接近（无横向视差） | 30 条射线、1 个实例、**不发布**（旧代码：凭空给出鬼影坐标） |
| 直行 + 3.5 m 横移 | 发布位置与真值误差 **0.00 m** |
| 同一类别 8 条互不相干的射线 | 实例数封顶 3，不再无界增长 |

分项报告的 A/B（`estimator_bugs.md §5.1`）：旧代码 30 个实例 / 20.9% 鬼影 / 中位 8.1 m；
只修外参 1 个实例 / 0 鬼影 / 0.07 m；外参+补丁后直行**拒绝发布**、横移后 0.01 m。

## 5. 需要你决定/注意的

1. **重启栈才生效**：`uv_perception` 是 symlink install（`install/.../uv-perception.egg-link`），
   不用 `colcon build`，但正在跑的 `position` 进程仍是旧模块；重跑仿真/launch 即可。验证看
   `[DEBUG] ... dropped_unassoc=` 与 `objects=`（不再几百个）。
2. **实机前视相机方向必须复核**：代码是 sim/real 共用。若实车前视相机模块物理上是倒装的，
   正确做法是给实机路径单独一个"roll 180°"配置（或把相机装正），**不要**把矩阵改回去。
   用一帧实拍图判断：池底应在图像下半部、红色门柱在绿色门柱左侧。
3. **行为变化**：直行时（无横向基线）现在**不再输出**远物坐标——这是 `MIN_PARALLAX_DEG`
   本来就想表达的设计意图。任务侧必须真的做 2.5–3.5 m 横移（ACQUIRE 阶段已有，但要在
   指向鼓之前完成）才会得到毫米级坐标。
4. **建议下一步**（本次未做，需要改消息契约）：
   - `ObjectPosition` 增加几何不确定度（如 `float32 sigma_m` 或 3×3 协方差），由交会条件数 +
     bbox 噪声估计；`navigator`/`uv_agent` 按不确定度而非 YOLO confidence 决策。
   - 多实例关联改成**重投影门控**（把已知实例投到当前图像、按像素距离匹配），角度门控在
     远距离本质上分不开同类多目标。
   - `vision.py` 的 `PIPE_CLASS_ID=3` 与 SAUVC 模型的 `gate_red_stick(3)` 冲突：红门柱被 0.7
     置信度额外过滤，且 detect-only 模型没有 mask，line 通道实际是死的——把类别 id 参数化。
   - `uv_agent/agent_node.py` 把 `camera_ok.down` 写死 `False`（:719-722），down 相机状态不可见。
   - `MIN_BASELINE=0.1 m` 正好等于双目基线：约 23% 的姿态下左右目射线被当"太近"丢掉；应降到
     ~0.02 m 或总是保留对侧目。
   - bbox 中心的高度偏差：通信杆 −0.40 m、橙 flare −0.80 m、门柱 −0.50 m、鼓 −0.15/−0.30 m；
     发布的是"bbox 中心点"，不是物体底部。下游按底部使用时必须补偿。

## 6. 复盘要点（给以后的自己）

- **别再让测试只匹配字面量**：外参这种"数值事实"必须从场景/标定现算对拍。
- **"宁可没有估计"要靠一条路径统一实现**：门限写在 pairwise 分支、回退分支没有 → 等于没写。
- **录数据时要存"输入"**：这次能定量定位，靠的是 episode 里存了 pose + 归一化 bbox；
  以后调试感知优先存这两样（`youlong/episodes/*/decisions.jsonl`）。
