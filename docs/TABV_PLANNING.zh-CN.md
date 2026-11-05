# TABV 两栖规划预览（不执行控制）

> 更新：已增加驻车、保守地面支撑层与规划检查；下文原始接入记录中的“未接支撑”描述已过时。最新用法和限制见 `GROUND_SUPPORT_AND_PARKING.zh-CN.md`。

## 本轮范围

接入 ZJU-FAST-Lab/Terrestrial-Aerial-Navigation 的混合搜索与 B 样条优化。
源码位于 `src/planning/tabv_planner`，基线记录在其 `SOURCE.json`。
包名和头文件路径使用 `tabv_` 前缀，与原 EGO 共存。
保留既有地面导航、模式切换、飞行控制入口，本入口不启动它们。

链路：Gazebo 雷达/IMU → FAST-LIO → 输入适配 → TABV 障碍地图 → 混合搜索 → 轨迹优化 → RViz。
当前没有轨迹执行器，不会根据目标自动行驶、解锁、起飞或降落。

## 运行

关闭旧的仿真入口，避免重复启动 Gazebo、PX4、MAVROS 和 FAST-LIO。

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup tabv_planning_sim.launch
```

默认继承 `amphibious_description/launch/px4_sitl.launch` 内的 world 和出生点，
不维护地图白名单。临时指定场景：

```bash
roslaunch amphibious_bringup tabv_planning_sim.launch world:=$(rospack find amphibious_description)/worlds/ego_swarm.world
```

若已独立启动基础仿真和 FAST-LIO，只启动规划叠加层：

```bash
roslaunch amphibious_bringup tabv_planner.launch
```

不要叠加在正在自动执行任务的 hybrid_sim 上；预览不接管或停止其他控制器。
RViz 的 Fixed Frame 为 `tabv_map`，点击 **2D Nav Goal** 设置地面终点。
工具发布 `/tabv/rviz_goal`，与原来的 `/move_base_simple/goal` 隔离。
指定三维终点的示例（坐标属于 tabv_map）：

```bash
rostopic pub -1 /tabv/goal_command geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: tabv_map}, pose: {position: {x: 1.0, y: 0.0, z: 1.0}, orientation: {w: 1.0}}}"
rostopic echo /tabv/status
```

先选附近的、明确看到没有障碍的目标。目标 XY 限制在 ±7.5m，Z 在 0–2.2m。
这版是固定 16×16×4m 局部地图，不是无限探索或全局未知环境导航。

## 显示与状态

- `/tabv/trajectory`：绿色优化后 B 样条。
- `/tabv/modes`：原生搜索样本，蓝色为地面，橙色为空中。
- 切换位置的文字带有 candidate：仅候选，不能直接当作起飞/降落命令。
- `/tabv/search_path`：优化前混合搜索路径。
- `/tabv/map/occupancy_inflate`：膨胀障碍地图。
- `/tabv/status`：JSON，包含 input_ready、planner_state、trajectory_fresh、地面/空中样本数。
- WAIT_INPUT：新鲜且同坐标系的点云或里程计不齐全。
- WAIT_TARGET：等待目标；PLAN_READY：本次规划生成轨迹；NO_PATH：本次搜索失败。
- PLANNER_STALE / TRAJECTORY_STALE：规划器或结果超时，清除旧轨迹，避免误读。

规划器约每秒从实际输入里程计重新规划，不沿假想执行时间推进起点。
模型不动时，重复规划起点也不会自动向终点移动。

## 坐标与地图假设

输入 `/Odometry`、`/cloud_registered` 必须属于 FAST-LIO 的 `camera_init`。
当前仿真雷达和 IMU 内部外参为零，MID360 安装姿态要求零旋转。
适配器读取 `src/description/amphibious_description/config/sensor_mounts.yaml` 的 MID360 安装平移 t。
底盘位置转换为 `p_base = p_lio - R*t + [0,0,t_z]`；点云整体加 `[0,0,t_z]`。
静态 TF 为 camera_init → tabv_map，平移 `[0,0,-t_z]`。
初始平放时底盘参考高度接近零，满足上游 ground_judge 和地面轨迹 z=0 约定。

`floor_z=-0.2652` 属于当前 camera_init 的地面高度假设，适配后再加 t_z。
滤除地面、近场模型自身回波，再保留最近 10 秒、最多 40000 个障碍体素。
修改出生高度、安装位置或使用实物时，必须重新验证原点、地面高度和外参；
不是任意初始姿态都能沿用该固定偏移。

**重要限制：当前直接点云地图只表达障碍，不认证未知空间是否可通行，也不认证地面支撑。**
不能据此安全跨越沟壑、悬崖或未知区域。换规划器不解决稀疏地面点云与定位漂移。
优化轨迹尚未完成执行级连续碰撞认证，原生模式样本与优化轨迹的时间对应也未认证。
因此没有接入现有底盘、飞控和模式管理器；本轮仅验证规划显示链路。

## 修改位置

- `src/planning/tabv_planner/`：上游移植包，包含地图、搜索、优化及预览 FSM。
- `src/planning/amphibious_tabv/scripts/tabv_preview.py`：FAST-LIO 适配、目标、状态和可视化。
- `src/planning/amphibious_tabv/src/amphibious_tabv/preview_core.py`：坐标、样条、体素缓存。
- `src/bringup/amphibious_bringup/config/sim/tabv.yaml`：地图尺寸、膨胀、速度、飞行代价等参数。
- `src/bringup/amphibious_bringup/launch/tabv_planner.launch`：独立规划入口与话题隔离。
- `src/bringup/amphibious_bringup/launch/tabv_planning_sim.launch`：完整仿真预览入口。
- `src/bringup/amphibious_bringup/rviz/tabv.rviz`：显示与专用目标工具。

系统依赖新增 libnlopt-dev、libnlopt-cxx-dev；原有 Eigen/PCL/Armadillo 和 ROS 依赖沿用工作空间。

## 开发验证

```bash
source /home/uav1/amphibious_ws/tools/env.sh
cd /home/uav1/amphibious_ws
catkin build tabv_plan_manage amphibious_tabv -j2 -p1
source tools/env.sh
python3 -m unittest discover -s src/planning/amphibious_tabv/tests -p 'test_*.py' -v
python3 src/planning/amphibious_tabv/tests/check_planner_ros.py --scenario ground
python3 src/planning/amphibious_tabv/tests/check_planner_ros.py --scenario air
```

ROS 测试使用独立 master 端口 11329，仅启动自己的规划进程，结束后清理自己的进程。
测试使用合成点云和静止位姿，不等于 Gazebo 运动或实机验证。
本次已验证：8 个新规划相关包编译通过；适配核心 11 项单元测试、原控制核心 89 项测试通过。
独立 ROS 测试通过纯地面、升空目标、低墙飞越、起点封堵拒绝四种情况，
同时检查输入超时清除轨迹、空目标不崩溃，以及新节点没有发布执行话题。
完整 Gazebo + PX4/MAVROS + FAST-LIO 后端测试已生成 150 个轨迹显示采样点，
MAVROS 已连接且 armed=false。此次 gui=false、rviz=false，没有验证 GUI 交互或实际轨迹跟踪。

完整后端自检（拒绝在已有 Gazebo/PX4 旁重复启动）：

```bash
python3 src/planning/amphibious_tabv/tests/check_sim_ros.py
```

NX 当前系统同时存在 OpenCV 4.2 与 4.5，cv_bridge 引入 4.2，系统头文件为 4.5。
按照现有 EGO 的方式显式链接/导出 OpenCV 后，本轮点云分支可编译运行，但仍有版本冲突链接警告。
不要把本轮结果视为深度图/cv_bridge 分支的兼容性认证；后续使用图像输入前应统一 OpenCV 与 cv_bridge 的版本。

原始修改备份位于 `backups/tabv_preview_20261102_223426`。

## 后续执行接入门槛

先验证地面绕行、低矮障碍飞越、高障碍拒绝和地图更新；
再增加地面可行驶/支撑检测、优化后碰撞认证和有时间对应的地空分段输出。
之后才接 `mode_manager` 和两种执行器，保留停车、起飞前确认、落地确认、超时与故障停止。


## RViz 收到目标但没有路径（2026-11-03）

收到 target 只表示目标输入成功，不代表已经生成轨迹。检查 `/tabv/status` 的
`planner_state`、`base_support_available` 和 `trajectory_fresh`。
`WAIT_GROUND_SUPPORT` 表示起点周围没有足够的可信地面回波；MID360 近处向下盲区
可能造成这种情况。未知地面不能当成可通行地面，更不能据此证明沟壑可跨越。

RViz 新增 `/tabv/diagnostics` 文字提示；严格模式的绿色路径为 `/tabv/trajectory`。
未生成轨迹时不会画一条起终点连线冒充规划结果。

仅为了排查三维障碍规划和路径显示，可以显式启动不检查地面支撑的调试模式：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup tabv_planning_sim.launch require_ground_support:=false
```

先在原来的启动终端 Ctrl+C 退出旧仿真，不能同时启动两个完整仿真。
此模式路径单独发布到 `/tabv/debug_trajectory`，RViz 显示橙色并注明 DEBUG ONLY。
它只检查已有三维障碍，不检查地面支撑/沟壑，也未认证空中未知区域；仅用于预览，
不发布执行指令，禁止把橙色候选路径接入控制器。它不是地面感知问题的修复。

恢复默认严格检查：

```bash
roslaunch amphibious_bringup tabv_planning_sim.launch
```

Python 节点与 RViz 配置需要重启才会加载。已有用户仿真未被自动重启。
后续应补足近地面观测（例如对齐后的深度相机融合），而不是将未知栅格强行填成可通行。


## 仿真停车高度基准修正（2026-11-03）

`tabv_planning_sim.launch` 默认开启 `ground_height_reference:=true`；独立
`tabv_planner.launch` 默认关闭，以免将仿真平地假设直接带到实机或其他地图。
只有 MAVROS 新鲜、连接且未解锁、轮子接地反馈新鲜、停车制动反馈新鲜且启用时，
才能将小于等于 0.15 m 的原始高度偏差作为平地停车基准修正。
修正同时用于位姿、点云、camera_init 到 tabv_map 的动态 TF 以及其他坐标系的目标高度，
不只把里程计 Z 单独裁剪为零。离开停车状态后保留最后一次偏移，不再跟随高度调整，
因此飞行高度仍随输入变化。较大偏差、异常姿态、接地不一致仍拒绝并清除轨迹。

这只是已知参考平地上的停车约束，不是 FAST-LIO 漂移修复，也不适合坡地/台阶上随意归零。
不能把它用于证明未知地面可通行。默认严格模式仍可能因 MID360 近地盲区返回
`WAIT_GROUND_SUPPORT`；橙色 debug 路径不具备地面/沟壑安全保证，仍禁止接执行器。

实时测试（需要先单独启动对应仿真，测试只发 RViz 目标，不解锁、不驱动）：

```bash
python3 /home/uav1/amphibious_ws/src/planning/amphibious_tabv/tests/check_live_preview.py
```

上述测试要求仿真以 `require_ground_support:=false` 启动，并且 RViz 已启动。
它在真实 Gazebo + FAST-LIO 输入下发送两个不同目标，检查新路径、150 点采样、
目标连接误差、TF、RViz 订阅、停车高度稳定以及无控制话题发布。
结果位于 `docs/validation/tabv_live_height_debug.json`，它不是严格支撑模式通过报告。
桌面锁屏时只能验证 ROS/RViz 接口与 TF，不能声称已经肉眼确认锁屏后的渲染画面。
