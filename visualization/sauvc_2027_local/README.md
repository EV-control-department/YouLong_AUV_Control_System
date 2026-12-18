# SAUVC 2027 本机 Stonefish 预览

在 Ubuntu 图形桌面、已构建的 Jazzy 工作区，从项目根目录运行

```bash
./visualization/sauvc_2027_local/run.sh finals
./visualization/sauvc_2027_local/run.sh qualification
```

一次只启动一个场景。脚本仅启动 Stonefish，使用 ROS 域 147 和本机发现。关闭窗口即可退出。未启动实艇驱动和自主控制。

可将参数换成 lane（资格门）、nav（决赛门）、beacon（信标）、over（蓝桶下视）或 surface（上浮框）。这些场景只改变出生位姿，用于近景观察。前视话题为 /sim/front_cam/left/image_color，下视话题为 /sim/down_cam/left/image_color。

本目录使用 12 月 13 日本地场景，尚未与 MacBook 核对。Data 中的副本优先加载，其余资源沿用 workspace_sim/src/stonefish_ros2/Data。副本为 drum.obj 添加逐面法线，保留顶点和面序。为避开艇体遮挡，两台下视相机的局部 z 从 0.0645 m 调到 0.19 m，仅用于仿真预览。实艇标定不能据此推断。
