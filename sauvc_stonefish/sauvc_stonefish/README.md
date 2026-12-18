# SAUVC 2026 — Stonefish / ROS 2 场景包

本包在 Mac 上制作模型，在 Linux 上运行 Stonefish。**Linux 不需要 Blender**，也不需要运行建模脚本：已包含全部 OBJ、PNG 和 `.scn` 文件。`colcon build` 只安装资源。

面向 Stonefish 官方 1.6 文档及 `stonefish_ros2` 官方启动接口制作。Stonefish 库与 ROS 2 接口应使用彼此匹配的版本。当前 Mac 上没有执行 Stonefish/ROS 2；详见 `data/validation_report.json` 的验证边界。

## Linux 安装与启动

先在 Linux 上准备现有的 ROS 2、Stonefish 和与其版本匹配的 `stonefish_ros2`。把整个 `sauvc_stonefish` 目录复制到 ROS 2 工作区 `src/` 下，然后在工作区根目录运行：

```bash
# 先 source 你实际使用的 ROS 2 发行版与已有 Stonefish 工作区环境。
colcon build --packages-select sauvc_stonefish
source install/setup.bash
ros2 launch sauvc_stonefish arena.launch.py
```

其他场景：

```bash
ros2 launch sauvc_stonefish arena.launch.py scene:=qualification
ros2 launch sauvc_stonefish arena.launch.py scene:=drop_test
```

`drop_test` 会在蓝桶正上方放置一颗直径 40mm、质量 50g 的动态球。Linux 运行时应确认其下沉、穿过桶口，并停在内底；它不是自动化运行测试或机器人投球动作。

默认物理频率 240 Hz，可用 `simulation_rate:=240.0` 调整。实际接入 AUV 后，要结合艇速、细杆尺寸与碰撞穿透情况确认步长。ROS 2 界面启动文件沿用官方节点的六个位置参数，没有自行猜测另一套参数接口。

## 本仓库的 YOLO11n-seg 识别入口

本仓库新增了自动采集、实例分割标注、训练与 AUV 仿真识别脚本，详见
[`scripts/sauvc_dataset/README.md`](../../scripts/sauvc_dataset/README.md)。
完成训练后，在仓库根目录执行：

```bash
bash scripts/sauvc_dataset/run_sim.sh
```

此入口组合精细场地与现有 AUV，使用避免机身遮挡的下视相机；
红、绿门柱分别识别，全部道具显示实例 mask。它不启动自主任务。

## 接入自己的机器人

默认入口只加载场地，**没有替你编造 AUV 模型或传感器配置**。场地文件已经拆分：

- `data/scenarios/finals.scn`：决赛入口。
- `finals_environment.scn`：水体、物理材质、照明，并 include 决赛资源。
- `finals_assets.scn`：外观、池体、道具与动态高尔夫球。
- `qualification*.scn`：独立资格赛配置。

在你自己的组合场景中 include 场地环境和机器人定义，例如：

```xml
<?xml version="1.0"?>
<scenario>
  <include file="scenarios/finals_environment.scn"/>
  <!-- 此路径请替换成你实际的机器人定义，建议绝对路径 -->
  <include file="/absolute/path/to/your_robot.scn"/>
</scenario>
```

然后传入组合场景的绝对路径：

```bash
ros2 launch sauvc_stonefish arena.launch.py \
  scenario_file:=/absolute/path/to/combined.scn
```

本启动器把 `simulation_data` 设为本包安装后的 `data/`。机器人文件内部的相对网格路径也会相对于这个数据目录解析，**不会相对于机器人 XML 所在目录解析**；机器人网格/纹理请使用绝对路径或 `stonefish_ros2` 支持的 `$(find your_package)/...`。如果你的主场景已经定义 `<environment>` / `<materials>`，请只 include `finals_assets.scn`，并将本包环境文件中的 `sauvc_*` 物理材料及摩擦表合并到你的唯一材料表，避免重复环境。

所有场地材质/外观均以 `sauvc_` 开头，减少与机器人命名冲突。参考出生位置是 NED `(0.7, 0, 0.45)`，机器人前向 +X。该值是艇中心位置建议；需按艇长、艇宽和艇高确认不穿墙、不触底且位于起始区。

## 坐标、模型与仿真细节

- Blender / JSON：X 从起始池壁 0 指向目标端 25m，Y 在 `[-8,8]`，Z 向上，水面 Z=0。
- Stonefish OBJ / SCN：`(x, y, z) = (X, -Y, -Z)`，采用绕 X 轴旋转 180°，保持右手系和外法线。不要只反转 Z。其 X/Y 是场地选定方向；地理 NED 原点 `(0,0)` 是占位值。
- 所有 OBJ 均为米制、局部坐标、三角面、带 UV 和法线；世界位置由 XML `world_transform` 指定，scale=1。原点和 NED 位姿可在 `data/manifest.json` 查询。
- 池底为两个闭合凸楔体；池壁、平台、扶梯独立碰撞。池内 25×16m，两端水深 1.2m，中间 1.6m。
- 导航门净开口按 1.5×1m 解释。彩色条纹使用纹理，物理网格不叠加带色薄片，不会产生层叠碰撞。
- 四桶为具有 15mm 壁厚与底厚的闭合碗形薄壳；物理网格使用 **convex=false**，桶口无遮挡，不能改成整桶凸包。外径 0.6m、沿桶轴深 0.3m，桶底随池底斜率放置。
- 三色杆直径 16mm，总高 0.8m，顶部球是独立 `dynamic sphere`，`physics="submerged"`。球半径 21.35mm、质量 45.93g 是示例物性，可在 JSON 修改。杆采用固定刚体近似，未模拟弯曲；球居中放在杆顶，没有隐藏固定关节或触发脚本。
- 动态球在狭窄杆顶的数值稳定性和碰撞后掉落行为必须在你的 Linux 运行环境验证。若只做感知训练，可把 `simulation.dynamic_golf_balls` 设为 false 后重生成固定球。
- 水体由 Stonefish `<ocean>` 计算，未导入 Blender 的透明水面。默认静水、无颗粒、淡水密度 997kg/m³、25°C、Jerlov=0。这是清水池近似，**不是对现场水质的标定**。Stonefish 的海洋介质仍是无限场，池壁提供几何边界，未创建局部 CFD 水域。
- 池砖和泳道线已制作成 PNG 并使用 UV，Stonefish 不需要识别 Blender 的程序节点或 MTL。泳道线根据现场照片近似；可用 JSON 的 `lane_markings` 关闭。
- 场地尺寸和道具按规则书；道具位置可变，当前为示例位置。建筑、座椅、扶梯、桶壁厚、底座、物理材质、摩擦和室内灯参数为建模假设。
- `pinger_housing` 只有几何与碰撞，manifest 中的 45kHz 是规则元数据；**没有伪装为已实现的声学发射器**。需结合你的 USBL/声学接收器或 Stonefish 扩展实现信号、时延和噪声。
- 未实现评分器、碰杆顺序判定、抓取器和机器人掉球释放逻辑；语义 ID、碰撞体名称及目标位姿已独立给出，便于任务节点接入。

## 修改布置和重生成（可选，不需要 Blender）

```bash
python3 tools/generate_scene.py
python3 tools/validate_assets.py
```

JSON 是布局的权威来源。修改 `config/arena.json` 后在源包执行生成，再重新 `colcon build`。如果改变泳道线或泳池纹理相关选项，不能加 `--skip-textures`；该选项仅适用于只改道具位置/物性时。生成器只使用 Python 标准库，不依赖 Blender、NumPy、ROS 或外部网络。

Mac 上单独提供的 `build_sim_blend.py` 可重建 `.blend` 预览；在 Blender 中直接移动物体不会自动写回 JSON。默认 `.blend` 中包含原展示版，以及 `SIM_FINALS` / `SIM_QUALIFICATION`。每个道具有 `ROOT__` 原点、`VIS__` 视觉网格、`COL__` 隐藏碰撞网格；网格与本包的导出资产一致。

## 已做和未做的验证

离线检查覆盖闭合与法线方向、每个连通分量的正体积、三角面、NED 坐标、门洞无遮挡、桶口到内底的射线、纹理和 XML 引用路径、命名唯一性、材质解析引用以及两赛制隔离。它**不是** Stonefish 的实际加载或动力学测试。

Linux 首次运行应检查：两个场景是否无加载错误；四桶开口/门净空；drop_test 球是否落到底；杆顶球在选定步长下是否稳定；艇体碰撞；相机与声呐画面、光照和颜色。对控制器训练或 sim-to-real，需进一步校准传感器与水动力参数。

## 官方依据

- [SAUVC 2026 规则书](https://sauvc.org/rulebook/)
- [Stonefish 场景、坐标和几何准备](https://stonefish.readthedocs.io/en/latest/scenario.html)
- [环境、海洋和静态碰撞体](https://stonefish.readthedocs.io/en/latest/environment.html)
- [动态物体](https://stonefish.readthedocs.io/en/latest/bodies.html)
- [Stonefish ROS 2 官方启动示例](https://github.com/patrykcieslak/stonefish_ros2/blob/master/launch/stonefish_simulator.launch.py)

`package.xml` 中 maintainer 和许可为本项目占位值，公开发布前请替换为你的项目信息。
