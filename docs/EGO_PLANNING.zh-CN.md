# FAST-LIO + EGO：仅规划可视化

## 本阶段范围

接通 `MID360 + IMU -> FAST-LIO -> EGO 局部地图 -> 目标点 -> B 样条轨迹`。
不启动 `traj_server`、`px4ctrl` 或 MAVROS 目标发布器，不自动解锁、起飞或切换模式。
点选目标不会让飞机自动移动。FAST-LIO 运动精度仍需单独验证。

## 启动顺序

每个新终端都先执行 `source ~/amphibious_ws/tools/env.sh`。

1. `roslaunch amphibious_bringup simulation.launch`
2. 等待模型稳定后：`roslaunch amphibious_bringup fastlio_sim.launch rviz:=false`
3. `roslaunch amphibious_bringup ego_sim.launch goal_height:=1.0`

修改了 FAST-LIO 的二进制，原来运行的 FAST-LIO 必须退出后重新启动。
不要重复启动两个定位节点。已有仿真正常时不必重复启动 Gazebo。

## 目标输入

- RViz 固定坐标系为 `camera_init`，使用工具栏 `2D Nav Goal` 点击并拖动。
- 二维点选的高度由 `goal_height` 决定；鼠标拖动的朝向目前不作为末端航向约束。
- 三维指令发布到 `/planning/goal_command`，保留消息中的 z：

```bash
rostopic pub -1 /planning/goal_command geometry_msgs/PoseStamped \
  '{header: {frame_id: camera_init}, pose: {position: {x: 2.0, y: 0.0, z: 1.0}, orientation: {w: 1.0}}}'
```

上述坐标只是格式示例，必须先在地图中确认目标及起点附近有自由空间。
坐标相对于 FAST-LIO 初始化原点，不是 Gazebo 世界坐标，也不是 PX4 本地坐标。
重新启动定位后原点可能改变；不把原有目标自动复用。

## 观察与诊断

- `FAST-LIO Cloud`：`/cloud_registered`，定位配准点云。
- `EGO Inflated Obstacles`：`/ego_planner/grid_map/occupancy_inflate`，EGO 碰撞检测使用的膨胀障碍物。
- `EGO Global Reference`：`/ego_planner/global_list`，全局参考，不代表已经避障。
- `EGO Optimized Trajectory`：`/ego_planner/optimal_list`，优化后的局部轨迹。
- `/planning/bspline`：实际输出的规划轨迹消息；本阶段没有执行器订阅它。

```bash
rostopic hz /Odometry
rostopic hz /cloud_registered
rostopic echo -n 1 /planning/goal
rostopic echo -n 1 /planning/bspline
rosnode info /ego_planner
```

没有发目标时不输出新轨迹是正常现象；只看到全局参考不代表局部优化成功。
不执行轨迹时，定位不会沿规划路线变化，规划器仍可能按时间重规划；这不是闭环飞行验证。
若模型落地、起点被地面膨胀占据，局部规划可能失败。不要为了出线而删除真实障碍物；
需在后续手动飞行测试时选取有足够间隙的起点，或先用独立合成场景验证接口。

## 修改清单

以下路径均相对于 `/home/uav1/amphibious_ws`：

- `src/bringup/amphibious_bringup/launch/ego_sim.launch`：仅定位输入、目标接入、规划与 RViz。
- `src/bringup/amphibious_bringup/config/sim/ego.yaml`：局部地图、低速优化参数与坐标系。
- `src/bringup/amphibious_bringup/scripts/planning_goal.py`：区分二维点选和三维指令；拒绝错误坐标系、越界目标、缺失或过期输入。不做坐标系重命名。
- `src/bringup/amphibious_bringup/rviz/ego.rviz`：感知、膨胀障碍、参考线和优化轨迹。
- `src/localization/FAST_LIO/src/laserMapping.cpp`：补充 body 系线速度；位姿协方差填写后再发布。
- `src/planning/ego_planner/plan_manage/{src/ego_replan_fsm.cpp,include/plan_manage/ego_replan_fsm.h}`：可配置保留目标高度、将 body 速度旋转到规划系，拒绝未就绪目标。
- `src/planning/ego_planner/traj_utils/{src/planning_visualization.cpp,include/traj_utils/planning_visualization.h}`：Marker 使用配置的地图坐标系，不再硬编码 world/map。
- `src/bringup/amphibious_bringup/{CMakeLists.txt,package.xml}`：注册脚本与运行依赖。

EGO 新选项只在本入口启用，其他旧启动文件仍保留原来的目标高度/速度约定。
地图为初始坐标系中固定的 30 x 30 x 6 米区域，不是无限范围滚动地图。
当前输入走点云分支，不接深度图，配置中的相机参数是未使用分支的初始化占位值，
不是 D435i 标定。点云分支以当前扫描附近的点构建膨胀障碍，不等于具有完整未知空间推理的全局地图。

## 验证与备份

修改前备份：`docs/validation/ego-integration/before-ego-integration.tar.gz`。
独立合成接口验证：

```bash
source ~/amphibious_ws/tools/env.sh
python3 ~/amphibious_ws/docs/validation/ego-integration/verify_planning.py
```

使用独立 ROS master 11351，只发布合成位姿、点云和规划目标，不启动任何飞控控制节点。
验证轨迹、非空膨胀地图、坐标系、目标高度及目标输入保护。
合成数据通过只代表规划接口可用，不能替代真实 Gazebo 传感器及 FAST-LIO 精度验证。
结果与日志保存在同目录。下一阶段才考虑轨迹执行、定位到 PX4 的坐标对齐和控制权切换。

### 本次验证结果

- `catkin build fast_lio ego_planner amphibious_bringup -j2 -p1 --no-status`：16 个依赖及目标包构建成功。
- 独立合成场景：输出 B 样条与优化 Marker；非空膨胀障碍地图 750 点；目标高度 1.3 米保留，RViz 点选使用配置的 1.0 米。
- 缺少输入、输入超时、错误目标坐标系及目标越界的拒绝检查通过。
- 旧 Gazebo 传感器录包回放：137 条里程计、137 帧配准点云、129 帧 EGO 膨胀地图，最大 14776 个障碍点；坐标系均为 camera_init。
- 旧录包采集于扫描修复之前，静置回放的位置模长最大约 1.246 米，不将此结果当成定位精度通过。未使用该数据驱动飞控。
- 尚未验证当前在线 Gazebo + FAST-LIO 的运动建图精度，也未验证闭环跟踪、实机或两栖模式切换。
- 构建仍有已有的 PCL 弃用、符号比较及 OpenCV 4.2/4.5 混合链接警告；本次接口测试未崩溃，不代表已解决这些依赖问题。
