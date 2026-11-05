# 文件目录与功能清单

本文对应 `/home/uav1/amphibious_ws`。只对项目自研或已经适配过的文件逐项说明；FAST-LIO、VINS、EGO、Gazebo ROS、Livox 和 RealSense 的上游源码按模块说明，不逐个解释上游仓库中的通用文件。

## 根目录

- `README.md`：当前工作空间入口、主线启动命令、完成度和限制。
- `.gitignore`：忽略 `build/devel/logs`、Python 缓存、编辑器残留和 FAST-LIO 运行输出。
- `.catkin_workspace`、`src/CMakeLists.txt`：Catkin 工作空间标记和顶层入口。
- `.vscode/c_cpp_properties.json`：ROS/C++ 头文件和编译器索引配置。
- `.vscode/settings.json`：VS Code ROS、Python 和 Catkin 开发空间路径。

## `src/bringup/amphibious_bringup`

该包只负责组合节点和加载参数，不实现规划算法。

### 包文件

- `CMakeLists.txt`：安装 launch、config、rviz 和 Python 工具。
- `package.xml`：声明 bringup 对控制、仿真、定位、规划、RViz 和 MAVROS 的运行依赖。

### `config/common`

- `ground_control.yaml`：地面最大线速度/角速度、加速度和命令超时。
- `modes.yaml`：停车确认、起飞、降落和定位刷新等待时间。

### `config/sim`

- `chassis.yaml`：仿真轮径、轮距、摩擦、转矩、停车制动和速度上限。
- `fastlio.yaml`：仿真 MID360/IMU 话题、预处理、噪声、外参和点云发布配置。
- `ego.yaml`：EGO 单独空中规划的地图、膨胀、速度和 B 样条参数。
- `ground_navigation.yaml`：早期二维地面探索栅格、障碍高度和超时参数。
- `ground_support.yaml`：地面支撑栅格的分辨率、有效期、落差和粗糙度阈值。
- `mission_ground.yaml`：早期纯地面分段任务示例。
- `mission_hybrid_example.yaml`：早期手工地面/起飞/空中/降落任务示例。
- `tabv.yaml`：TABV 主参数，包括 ESDF 地图、搜索、地空代价、优化、速度和高度限制。
- `tabv_hybrid_shadow.yaml`：开启 TABV 地空混合搜索、边界保持和有效轨迹保留。
- `tabv_hybrid_air.yaml`：固定任务空中实例的低速、加速度和轨迹连续性参数。
- `tabv_fixed_mission.yaml`：已经验收过的固定五阶段目标点和超时。
- `px4_hybrid_vision/px4-rc.params`：混合仿真专用 PX4 外部视觉定位参数，不用于实机。

### `config/hardware` 和 `config/real`

- `hardware/MID360_config.json`：实物 MID360 主机/雷达网络配置模板，使用前必须改成现场 IP。
- `hardware/README.md`：实物传感器和 MAVROS 启用前检查项。
- `real/chassis.yaml`：真实底盘串口协议占位配置，目前默认关闭，尚未实现正式硬件后端。

### `launch`

- `simulation.launch`：基础统一入口；启动 Gazebo、两栖模型、PX4 SITL、MAVROS、传感器和静态 TF，不启动自主控制。
- `simulation_maze.launch`：在 `ego_swarm.world` 中设置安全出生点的场景快捷入口。
- `fastlio_sim.launch`：启动 FAST-LIO 和定位 RViz；用于单独检查 `/Odometry` 和 `/cloud_registered`。
- `ego_sim.launch`：将 FAST-LIO 位姿/点云接入 EGO，只做规划和 RViz 显示。
- `ego_flight_sim.launch`：在 EGO 规划上增加起飞、轨迹跟踪、保持和降落控制。
- `hybrid_sim.launch`：早期统一地面控制、模式管理、FAST-LIO 和 EGO 的组合入口。
- `ground_sim.launch`：关闭飞行侧的纯地面测试快捷入口。
- `hybrid_navigation_sim.launch`：早期二维地面探索和 YAML 分段任务入口。
- `tabv_planner.launch`：TABV 公共组合；启动原生规划节点和 `tabv_preview.py`，统一话题前缀、地面支撑、输入超时和 RViz。
- `tabv_planning_sim.launch`：FAST-LIO + TABV 规划显示，不执行控制。
- `tabv_ground_sim.launch`：TABV 纯地面规划和地面跟踪调试。
- `tabv_flight_sim.launch`：TABV 纯空中规划和飞行跟踪调试，可选择仿真真值或 FAST-LIO。
- `tabv_fixed_hybrid_sim.launch`：两个独立 TABV 实例配合固定五阶段任务；已经完整验收，但不是当前自动混合主线。
- `tabv_hybrid_shadow_sim.launch`：单个 TABV 地空混合规划器，生成并检查混合路径，但不让机器人运动。
- `tabv_hybrid_execute_sim.launch`：当前主线；在 shadow 链路上加入模式管理、地面控制、飞控和自动混合执行器。
- `hardware.launch`：实物 MID360、D435i 和 MAVROS 入口；所有设备默认关闭。

### `scripts`

- `sensor_frames.py`：读取 `sensor_mounts.yaml`，发布机体到 MID360、D435i 和光学坐标系的静态 TF。
- `check_sensors.py`：检查仿真雷达、相机、IMU 和 MAVROS 话题是否在限定时间内收到数据。
- `planning_goal.py`：把 RViz `2D Nav Goal` 或坐标目标转换为 EGO 可接受的目标点，并设置飞行高度。

### `rviz`

- `sensors.rviz`：检查模型、相机、雷达和 TF。
- `fastlio.rviz`：显示 FAST-LIO 里程计、路径和注册点云。
- `ego.rviz`：显示 EGO 地图、目标和空中轨迹。
- `ground_navigation.rviz`：显示早期二维地面探索地图和路径。
- `tabv.rviz`：显示单个 TABV 的地图、搜索路径、优化轨迹和模式。
- `tabv_hybrid_shadow.rviz`：显示单实例混合搜索路径、地面/空中分段和诊断。
- `tabv_hybrid.rviz`：同时显示固定任务的地面和空中两套 TABV 路径。

## `src/control/amphibious_control`

### 当前主线脚本

- `tabv_hybrid_executor.py`：当前自动混合执行器。接收一条校验后的混合 B 样条，按模式样本分段，地面段输出速度，切换点请求起飞，空中段交给飞控，落地点请求降落，再继续地面段；包含地图、支撑、轨迹连续性和反馈超时保护。
- `mode_manager.py`：唯一的地面/飞行权限状态机，提供 `/hybrid/takeoff`、`/hybrid/land`，确认停车、PX4 状态、起飞、落地和上锁，防止地面与飞行控制同时生效。
- `ground_control.py`：手动/自动地面速度命令仲裁、限速、加速度限制和超时停车，输出给 Gazebo 底盘插件。
- `ego_flight.py`：飞行执行器。负责解锁、起飞、B 样条采样、MAVROS setpoint、保持、降落、飞行包线和定位一致性检查；名字保留自 EGO，但也执行 TABV 空中 B 样条。
- `tabv_sim_localization.py`：把 Gazebo 真值位姿和雷达点云变换到统一 `tabv_sim_world/tabv_map`，供当前混合仿真使用。
- `tabv_sim_vision.py`：把仿真真值位姿送入 PX4 外部视觉接口，避免无 GPS 场景下 EKF 漂移；严格限于仿真。

### 单模块和历史脚本

- `tabv_ground.py`：TABV 纯地面轨迹跟踪器，供 `tabv_ground_sim.launch` 和固定任务使用。
- `tabv_fixed_mission.py`：按 YAML 执行固定地面、起飞、空中、降落、地面五阶段任务。
- `tabv_hybrid_shadow.py`：早期 Python 混合轨迹分析实现；正式主线使用 C++ `tabv_hybrid_shadow_node`。
- `ground_navigation.py`：早期二维栅格地面导航和未知区域渐进探索。
- `segmented_mission.py`：读取 YAML，依次调用地面、起飞、空中和降落接口。
- `ground_keyboard.py`：地面手动键盘速度控制。
- `multirotor_communication.py`：从 XTDrone 保留的 MAVROS 多旋翼通信桥。
- `multirotor_keyboard_control.py`：从 XTDrone 保留的无人机键盘控制入口。

### Python 核心库 `src/amphibious_control`

- `ground_core.py`：地面命令仲裁、限幅、加速度约束和超时停车的纯逻辑。
- `ground_ros.py`：读取地面反馈、控制许可和状态话题的 ROS 封装。
- `flight_core.py`：飞行坐标对齐、B 样条采样和降落稳定判断。
- `hybrid_trajectory.py`：混合轨迹模式稳定、连续分段和合法性分析的 Python 实现。
- `navigation_core.py`：二维栅格、进度监测、前沿/目标接近点选择。
- `mission_core.py`：通用 YAML 分段任务状态机。
- `tabv_ground_core.py`：TABV 地面搜索轨迹的投影、连续性和跟踪辅助逻辑。
- `tabv_mission_core.py`：固定 TABV 五阶段任务的配置校验和段完成条件。
- `__init__.py`：Python 包入口。

### C++ 主线组件

- `include/amphibious_control/hybrid_trajectory.h`：混合轨迹点、模式段和分析结果的数据结构接口。
- `src/hybrid_trajectory.cpp`：对规划器模式序列去抖，合并过短模式段，验证地面-空中-地面结构。
- `src/tabv_hybrid_shadow_node.cpp`：订阅 TABV B 样条和模式，生成 `/validated_bspline`、搜索路径及 JSON 状态，是当前执行器前的轨迹验证节点。

### 测试

- `test/test_hybrid_trajectory.cpp`：C++ 混合模式分段单元测试。
- `tests/test_tabv_hybrid_executor.py`：当前自动执行器的地面、起飞、空中、降落、恢复和故障测试。
- `tests/test_hybrid_trajectory.py`：Python 混合分段逻辑测试。
- `tests/test_ground_core.py`、`test_landing.py`、`test_flight_authorization.py`：地面限幅、降落稳定和飞行权限保护测试。
- `tests/test_navigation.py`、`test_exploration.py`：早期二维导航与未知区域探索测试。
- `tests/test_tabv_ground.py`、`test_tabv_ground_projection.py`：地面轨迹跟踪和高度柱投影测试。
- `tests/test_tabv_air.py`：TABV 空中轨迹执行约束测试。
- `tests/test_tabv_fixed_mission.py`：固定五阶段任务状态测试。
- `tests/test_tabv_sim_vision.py`：仿真外部视觉位姿有效性测试。
- `tests/*_sitl.py`、`*_smoke.py`：需要 ROS/Gazebo/PX4 的集成或实跑验收脚本，不属于自动单元测试。

## `src/planning/amphibious_tabv`

- `scripts/tabv_preview.py`：TABV 项目适配层。接收定位、点云和 RViz 目标，生成规划输入、地面支撑、已知平地先验、TF 和可视化；对短时 `NO_PATH/WAIT_INPUT` 保留最近有效轨迹，并在持续输入失效后清空。
- `cloud_array.py`：高效体素点云缓存、去重和有效期处理。
- `ground_support.py`：从点云计算可行地面、落差、粗糙度和支撑状态。
- `ground_support_array.py`：地面支撑算法的数组化加速实现。
- `preview_core.py`：坐标变换、地面高度参考、B 样条采样和轨迹状态保留纯逻辑。
- `setup.py`、`CMakeLists.txt`、`package.xml`：Python/ROS 包安装和依赖声明。
- `tests/test_*.py`：点云、地面支撑、变换、样条和路径保留的 35 项单元测试。
- `tests/check_*.py`：ROS 节点、静态仿真和在线预览检查工具。

## `src/planning/tabv_planner`

这是 TABV 原生规划器及本项目修改后的正式源码。

- `tabv_plan_env/`：点云占据栅格、ESDF、射线更新和环境查询；增加地面支撑、高度柱碰撞、地图时间戳和起点退出区。
- `tabv_path_searching/`：A* 与 kinodynamic A*，同时搜索地面和空中状态，并计算飞行代价。
- `tabv_bspline/`：非均匀 B 样条表示、采样和时间调整；增加精确轨迹起点约束。
- `tabv_bspline_opt/`：平滑、碰撞、可行性、曲率和地空轨迹优化。
- `tabv_plan_manage/`：规划管理器和重规划 FSM；发布 `Bspline.msg`，支持保留仍安全的有效空中片段。
- `tabv_traj_utils/`：轨迹数学、根求解和 RViz 可视化工具。
- `tabv_uav_utils/`：坐标、几何、里程计和调试工具。
- 各包 `tests/`：地面碰撞、曲率和 B 样条精确起点 C++ 回归测试。
- `README.upstream.md`、`SOURCE.json`：上游来源和版本记录。

## `src/planning/ego_planner`

- `plan_env/`：EGO 占据地图与环境距离查询。
- `path_searching/`：EGO 路径搜索。
- `bspline_opt/`：EGO B 样条优化。
- `plan_manage/`：EGO 重规划 FSM 和节点入口。
- `traj_utils/`：轨迹消息和可视化工具。
- `drone_detect/`、`rosmsg_tcp_bridge/`：当前有 `CATKIN_IGNORE`，不参与主线编译。

EGO 已完成 FAST-LIO 输入和单独空中规划/执行适配，但当前自动空地混合主线使用 TABV，不使用 EGO 决定模式。

## `src/description/amphibious_description`

该包是项目模型、场景和模型专用仿真代码的唯一归属位置。

### 模块化模型

- `urdf/amphibious.urdf.xacro`：整机装配入口；读取安装参数并组合底盘、地面机构和传感器。
- `urdf/components/common.xacro`：网格 link 和固定传感器 joint 的公共宏。
- `urdf/components/chassis.xacro`：机身和四个机臂。
- `urdf/components/ground_module.xacro`：左右地面机构、四个车轮和对应关节。
- `urdf/sensors/mid360.xacro`：MID360 外形、惯量、碰撞体和安装关节。
- `urdf/sensors/d435i.xacro`：D435i 外形、惯量、碰撞体和深度/彩色光学坐标系。
- `urdf/gazebo.xacro`：模块化模型的 Gazebo 材质和车轮接触参数。
- `urdf/legacy/amphibious_solidworks.urdf`：原始 SolidWorks 导出模型，仅用于追溯。
- `urdf/README.md`：模型拆分原则、三个启动入口和 SDF 保留原因。
- `meshes/*.STL`：机身、四个机臂、左右地面机构和四个车轮网格。

### 配置和启动

- `config/sensor_mounts.yaml`：MID360、D435i 相对 `base_link` 的统一安装位姿；Xacro、SDF 渲染和静态 TF 共用。
- `config/chassis.yaml`：仿真轮径、轮距、摩擦、转矩、停车制动和速度限制。
- `launch/rviz.launch`：展开模块化 Xacro，启动关节状态、机器人状态和 RViz。
- `launch/gazebo.launch`：将模块化 Xacro 生成到 Gazebo，不启动 PX4；用于结构和接触检查。
- `launch/px4_sitl.launch`：使用已验证 SDF 启动 Gazebo、PX4 SITL 和 MAVROS。

### PX4 兼容模型与场景

- `models/amphibious_px4/amphibious_px4.sdf`：当前可飞、可地面移动的 PX4 仿真后端；包含旋翼、MAVLink、IMU、MID360、D435i、轮子碰撞和地面驱动插件。
- `models/amphibious_px4/model.config`：Gazebo 模型名称、版本和 SDF 入口。
- `models/cafe*`、`cinder_block_wide`、`coke_can`、`grey_tote`：场景障碍物模型、网格和纹理。
- `worlds/indoor1.world`：最早用于键盘飞行的室内基础场景。
- `worlds/ego_swarm.world`：墙体较多的 EGO/迷宫场景。
- `worlds/ground_test.world`：地面驱动、摩擦和转向测试场景。
- `worlds/hybrid_arena.world`：当前 TABV 空地混合主场景，包含平地、墙和不同高度障碍。

### 模型工具和插件

- `scripts/render_model.py`：读取统一安装位姿并解析 SDF 中的包路径、网格和插件参数，生成本机可用模型。
- `scripts/px4_sitl.py`：在指定工作目录和参数目录启动独立 PX4 SITL 实例。
- `src/ground_drive.cpp`：Gazebo 地面驱动插件；将线/角速度转换成轮速，处理转向摩擦、命令超时、落地制动和停车锁定。
- `include/amphibious_description/parking_policy.h`：停车/降落制动判定的可测试策略。
- `tests/parking_policy_test.cpp`、`check_parking_sim.py`：停车策略单元测试和 Gazebo 实跑检查。
- `CMakeLists.txt`、`package.xml`：构建地面驱动插件、声明依赖并安装全部模型资源。

模块化 Xacro 是后续结构复用和实物描述的主入口。PX4 SITL 暂时使用
`amphibious_px4.sdf`，因为旋翼、MAVLink 和仿真传感器插件已经完成飞行验证。

## 驱动、定位和接口

- `src/drivers/livox_ros_driver2/`：实物 MID360 驱动、SDK2、CustomMsg 和 launch；仿真时不直接运行它。
- `src/drivers/realsense-ros/realsense2_camera/`：D435i 图像、深度和 IMU 驱动。
- `src/drivers/realsense-ros/realsense2_description/`：RealSense URDF/xacro 和模型资源。
- `src/localization/FAST_LIO/src/preprocess.*`：Livox/其他雷达点云预处理。
- `src/localization/FAST_LIO/src/IMU_Processing.hpp`：IMU 初始化、去畸变和状态传播。
- `src/localization/FAST_LIO/src/laserMapping.cpp`：FAST-LIO 主节点、迭代滤波、地图更新和里程计/点云发布。
- `src/localization/FAST_LIO/config/`、`launch/`：不同雷达配置；本项目仿真实际由 bringup 的 `fastlio.yaml` 覆盖。
- `src/localization/VINS-Fusion/`：D435i 视觉惯性备选定位；目前未进入混合主线。
- `src/interfaces/quadrotor_msgs/msg/`：EGO、控制器和 PX4 控制共用的 B 样条、位置指令、起降、调试和轨迹消息。

## `vendor`、`tools`、`docs`、机械资料

- `vendor/PX4_Firmware/runtime/px4_sitl_default/`：当前 NX 已验证的 PX4 SITL 可执行文件、启动配置和 Gazebo 插件；它不是 Catkin 包。
- `vendor/PX4_Firmware/Tools/sitl_gazebo/models/`：只保留 SDF 引用的 `bumper_sensor_iris`、`gps`、`imu_gazebo` 和 `stereo_camera` 四个支持模型；整套 PX4/NuttX 源码不纳入本仓库。
- `tools/env.sh`：清除旧工作空间污染，加载 ROS、本工作空间、Gazebo 模型和 PX4 插件路径。
- `tools/build.sh`：从干净 ROS Noetic 环境以受限并行度执行 `catkin build`。
- `tools/check_workspace.py`：确认关键 ROS 包都解析到当前工作空间。
- `tools/verify_sim.sh`：基础仿真传感器和 MAVROS 验证。
- `tools/test_tabv_fixed_sitl.py`：固定五阶段任务完整 SITL 验收工具。
- `docs/*.zh-CN.md`：各阶段设计和使用说明。
- `docs/validation/`：机器可读结果、失败案例和最终验收报告；不是运行依赖。
- `docs/source_patches/`、`migration-sources.json`：第三方源码来源和迁移时的修改记录。
- `release/`：3MF、STEP 和生产结构文件，保留用于加工装配。
- `misc/`：实物照片、飞控烧录、参数截图和结构参考图。

## 生成目录

- `build/`：CMake/编译中间文件，删除后可由 `tools/build.sh` 重建。
- `devel/`：ROS 节点、库、消息和环境脚本的开发空间；当前运行依赖它，但可重建。
- `logs/`：ROS、Catkin 和 PX4 运行日志，可在停止仿真后清空。
- `.catkin_tools/`：Catkin Tools 配置和状态，可重建。

## 当前主线完成关系

```text
hybrid_arena.world + amphibious_px4.sdf
  -> tabv_sim_localization + tabv_sim_vision
  -> tabv_preview + tabv_plan_manage
  -> tabv_hybrid_shadow_node
  -> tabv_hybrid_executor
  -> mode_manager
  -> ground_control / ego_flight
  -> Gazebo ground_drive / MAVROS + PX4
```

这条链路已完成仿真空地混合规划和执行。仍未完成的是 FAST-LIO 替换真值定位、实物底盘通信、实物 PX4 外部定位与安全验证、未知场景稳定性和结构变形控制。
