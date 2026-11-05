# Amphibious NX Workspace

统一工作空间：`/home/uav1/amphibious_ws`。运行环境为 ROS Noetic、Gazebo 11、PX4 SITL 和 MAVROS。

当前主线是 TABV 单实例混合规划与自动执行：机器人默认地面行驶，规划轨迹需要越障时自动请求起飞，跟踪空中段，随后自动降落并继续地面段。当前仿真使用 Gazebo 真值定位桥，不代表 FAST-LIO 实机闭环已经完成。

## 目录

```text
amphibious_ws/
├── src/
│   ├── bringup/        统一启动文件、参数、RViz 配置
│   ├── control/        地面控制、飞行控制、模式管理和混合执行器
│   ├── description/    模块化 Xacro、网格、场景和 PX4 兼容 SDF
│   ├── drivers/        MID360 和 D435i ROS 驱动
│   ├── interfaces/     公共 ROS 消息
│   ├── localization/   FAST-LIO 与 VINS-Fusion
│   ├── planning/       TABV、EGO-Planner 与规划适配层
│   └── simulation/     Gazebo ROS 与 Livox 仿真插件
├── vendor/PX4_Firmware NX 上已验证的 PX4 SITL runtime 和必要支持模型
├── tools/              环境、编译和验收脚本
├── docs/               使用说明、修改记录和验证结果
├── release/            机械结构生产文件
├── misc/               实物照片和设计参考图
├── build/              catkin 构建产物，可重新生成
├── devel/              catkin 开发空间，可重新生成
└── logs/               运行日志，可随时清空
```

详细职责和关键文件见 `docs/WORKSPACE_STRUCTURE.zh-CN.md`。

模型资源统一由 `src/description/amphibious_description` 管理。主模型是
`urdf/amphibious.urdf.xacro`，底盘、地面机构、MID360 和 D435i 分文件维护；
已经验证的 `models/amphibious_px4/amphibious_px4.sdf` 仅作为 PX4 SITL 兼容入口保留。
仓库中的 `vendor/PX4_Firmware` 只提交当前 NX 可运行的 SITL runtime 与 SDF 引用的
四个支持模型，不复制整套 PX4/NuttX 源码。

## 编译和环境

```bash
cd /home/uav1/amphibious_ws
bash tools/build.sh
source tools/env.sh
```

`tools/env.sh` 会先加载 `/opt/ros/noetic`，再加载本工作空间，并设置 PX4/Gazebo 模型和插件路径。不要同时 source 旧的 `catkin_ws`、`REAL_DRONE_400` 或 XTDrone 工作空间。

## 主线仿真

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup tabv_hybrid_execute_sim.launch known_flat_ground:=true
```

在 RViz 使用 `2D Nav Goal` 发布目标。执行器收到一条完整、通过校验的混合轨迹后，会按以下状态自动执行：

```text
WAIT_PLAN -> GROUND -> REQUEST_TAKEOFF -> AIR -> REQUEST_LAND -> GROUND -> COMPLETE
```

常用检查命令：

```bash
rostopic echo /tabv_hybrid/execution_status
rostopic echo /tabv_hybrid/status
rostopic echo /hybrid/status
rostopic echo /flight/status
rosservice call /tabv_hybrid/cancel "{}"
```

SSH 无界面验证：

```bash
roslaunch amphibious_bringup tabv_hybrid_execute_sim.launch \
  known_flat_ground:=true gui:=false rviz:=false
```

不要同时启动键盘控制、固定五段任务或其他 setpoint 发布器。更换 world 后，`known_flat_ground:=true` 只能用于已经核对过平面范围的场景。

## 其他入口

基础仿真和键盘飞行：

```bash
roslaunch amphibious_bringup simulation.launch
rosrun amphibious_control multirotor_communication.py iris 0
rosrun amphibious_control multirotor_keyboard_control.py iris 1 vel
```

FAST-LIO 单独查看定位和点云地图：

```bash
roslaunch amphibious_bringup simulation.launch
roslaunch amphibious_bringup fastlio_sim.launch
```

实物驱动入口默认全部关闭：

```bash
roslaunch amphibious_bringup hardware.launch
```

启用实物前必须核对 `config/hardware/MID360_config.json`、飞控串口、传感器外参、时间同步和 PX4 外部定位参数。

## 当前边界

- TABV 混合规划、地面控制、自动起飞、空中跟踪、自动降落和地面续行已在 `hybrid_arena.world` 跑通。
- 短时点云/地图波动已做路径保留和输入去抖，但偶发 `NO_PATH` 仍需继续定位根因。
- 当前混合闭环使用 Gazebo 真值定位桥；FAST-LIO 已能独立运行，但尚未替换主线执行定位。
- D435i、MID360 模型和 ROS 话题已经接入仿真；VINS 不是当前主线定位。
- 通过 SSH 无界面启动时，D435i 的 Gazebo 相机插件需要可用的图形上下文；NX 桌面已登录时先执行 `export DISPLAY=:0`。
- 当前 PX4 兼容 SDF 在 `Ctrl-C` 停止时，`gzserver` 会在插件卸载阶段报告一次段错误；运行期间稳定且退出后无残留进程，卸载问题仍需单独定位。
- 实物底盘串口/CAN 输出、真实起降安全确认和结构变形尚未完成。

验证记录见 `docs/validation/`。`logs/`、`build/`、`devel/` 和 Python 缓存都是生成内容，不属于源码。
