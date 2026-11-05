# 工作空间目录和模块说明

本文对应 `/home/uav1/amphibious_ws` 当前整理后的结构。

## 根目录

| 路径 | 内容 | 是否参与运行 |
| --- | --- | --- |
| `src/` | ROS 包和项目源码 | 是 |
| `vendor/PX4_Firmware/` | 已验证的 PX4 SITL runtime 和必要支持模型 | 是 |
| `tools/` | 环境、构建、工作空间检查和 SITL 验收脚本 | 是 |
| `docs/` | 设计说明、历史修改、验证报告 | 否 |
| `release/` | 3MF/STEP 等机械生产文件 | 否 |
| `misc/` | 实物照片、参数截图、结构参考图 | 否 |
| `build/`、`devel/` | catkin 生成目录 | 是，可重建 |
| `logs/` | catkin、ROS、PX4 和验收日志 | 否，可清空 |

## `src/bringup`

`amphibious_bringup` 是所有功能的统一入口，不在算法包中硬编码启动顺序。

- `launch/tabv_hybrid_execute_sim.launch`：当前推荐入口，启动仿真、混合 TABV、模式管理、地面控制、飞行控制和混合执行器。
- `launch/tabv_hybrid_shadow_sim.launch`：只生成混合规划并显示，不执行运动，适合调规划器。
- `launch/tabv_planner.launch`：TABV 原生规划器与项目适配层的公共组合。
- `launch/simulation.launch`：只启动 Gazebo、模型、PX4 SITL、MAVROS 和传感器 TF。
- `launch/fastlio_sim.launch`：单独运行 FAST-LIO 和 RViz。
- `launch/hardware.launch`：实物 MID360、D435i、MAVROS 入口，设备默认关闭。
- `config/common/`：传感器安装位姿、地面控制和模式参数。
- `config/sim/`：仿真 FAST-LIO、TABV、EGO 和任务参数。
- `config/real/`、`config/hardware/`：实物底盘和传感器连接参数。
- `rviz/`：各条链路的显示配置。

其他 `*_sim.launch` 是单模块回归和历史阶段入口，仍用于定位传感器、地面、空中或固定任务问题，不是默认主线。

## `src/control`

`amphibious_control` 负责把规划结果变成实际控制命令，并保证地面和飞行权限互斥。

- `scripts/tabv_hybrid_executor.py`：读取一条 TABV 混合 B 样条，识别地面/空中段，自动请求起飞和降落，协调全程执行。
- `scripts/mode_manager.py`：地面、起飞、空中、降落状态管理和控制权限切换。
- `scripts/ground_control.py`：将地面自动/手动速度命令送到 Gazebo 底盘插件。
- `scripts/ego_flight.py`：飞行轨迹跟踪、起飞、保持和降落，通过 MAVROS/PX4 执行。
- `scripts/tabv_sim_localization.py`：当前混合仿真的共享真值定位桥，仅限仿真。
- `scripts/tabv_sim_vision.py`：向 PX4 注入仿真外部视觉位姿，仅限仿真。
- `src/amphibious_control/`：可独立测试的地面、飞行、任务和轨迹核心逻辑。
- `tests/`、`test/`：Python 与 C++ 回归测试，属于正式代码，不是临时文件。
- `px4ctrl/`：REAL_DRONE_400 控制器参考，当前有 `CATKIN_IGNORE`，不参与主线编译。

## `src/planning`

- `tabv_planner/`：TABV 双层/空地混合规划器的工程源码，包括地图、搜索、B 样条优化和 FSM。
- `amphibious_tabv/scripts/tabv_preview.py`：连接定位、点云、RViz 目标和 TABV；发布地图、轨迹、模式及诊断话题。
- `amphibious_tabv/src/amphibious_tabv/`：点云数组、地面支撑和规划预览的可测试逻辑。
- `ego_planner/`：EGO-Planner 空中规划源码，保留用于单独空中链路和对照实验。

主线数据流：

```text
Gazebo odom + MID360 cloud
  -> tabv_sim_localization
  -> tabv_preview
  -> TABV map/search/B-spline
  -> tabv_hybrid_shadow_node
  -> tabv_hybrid_executor
  -> ground_control 或 ego_flight
  -> Gazebo chassis 或 MAVROS/PX4
```

## `src/localization`

- `FAST_LIO/`：MID360 激光惯性里程计，仿真可单独建图；当前未替换混合主线的真值定位。
- `VINS-Fusion/`：D435i 视觉惯性定位备选。`loop_fusion` 和 `global_fusion` 当前忽略编译。

实机目标数据流应把 `tabv_sim_localization` 替换为 FAST-LIO，并完成 `map/odom/body/PX4` 坐标、时间戳和外参对齐；不能只改话题名。

## `src/description`

`amphibious_description` 统一管理机器人模型及其直接依赖的仿真资源：

- `urdf/amphibious.urdf.xacro`：模块化主模型和唯一装配入口。
- `urdf/components/`：机体、机臂、地面机构和车轮。
- `urdf/sensors/`：MID360 与 D435i 的独立模型。
- `urdf/gazebo.xacro`：模块化模型的 Gazebo 材质和车轮接触参数。
- `config/sensor_mounts.yaml`：雷达和相机共用安装外参。
- `config/chassis.yaml`：仿真底盘尺寸、动力和停车参数。
- `models/amphibious_px4/amphibious_px4.sdf`：已经验证的 PX4 SITL 兼容模型，包含旋翼、MAVLink、IMU、相机、MID360 和地面驱动插件。
- `worlds/`：基础室内、迷宫、地面测试和混合规划场景。
- `launch/rviz.launch`：查看模块化 Xacro。
- `launch/gazebo.launch`：将模块化 Xacro 生成到 Gazebo，不启动 PX4。
- `launch/px4_sitl.launch`：使用 PX4 兼容 SDF 启动 Gazebo、PX4 和 MAVROS。
- `src/ground_drive.cpp`：地面驱动和停车物理插件。

主 Xacro 是后续复用和实物描述的基础；PX4 兼容 SDF 暂时保留，避免一次迁移旋翼、
飞控和传感器插件导致已经跑通的飞行链路回退。

## `src/simulation`

- `livox_laser_simulation/`：MID360 点云与仿真 IMU 插件。
- `gazebo_ros_pkgs/`：本工作空间使用的 Gazebo ROS 插件源码。

这里不再存放项目机器人模型或 world；这些资产已经合并进
`src/description/amphibious_description`。

## `src/drivers` 和 `src/interfaces`

- `livox_ros_driver2/`：实物 MID360 ROS1 驱动和 CustomMsg。
- `realsense-ros/`：D435i ROS1 驱动和相机描述。
- `quadrotor_msgs/`：EGO/控制器共享的轨迹和位置指令消息。

## 当前完成度

已完成：模型和传感器仿真、PX4 SITL、键盘飞行、FAST-LIO 独立建图、TABV 地面/空中单独规划、TABV 混合规划显示、地面/飞行模式互斥、自动起飞/跟踪/降落/续行、RViz 目标和轨迹显示。

仍需完成：彻底解决点云波动导致的偶发 `NO_PATH`、用 FAST-LIO 替换真值定位、实物底盘协议输出、实物 PX4 外部定位和安全保护、任意未知场景验证，以及最后的结构变形机构控制。
