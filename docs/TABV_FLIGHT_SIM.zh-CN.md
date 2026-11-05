# TABV 墙面场景与空中轨迹执行

## 本版范围

沟壑已替换为连续地板与 0.55 m 高、0.22 m 厚的横向墙，原地图其他障碍保留。
墙位于 Gazebo world x=1.3，横跨 y=-4 到 5。不是沟壑检测任务。
本版先实现显式起飞后的纯空中 TABV 跟踪，不是默认地面、遇墙自动起飞和落地的完整任务。
地面或混合 search_modes 的轨迹不能进入空中执行器。

## 启动

不要与旧仿真、键盘通信节点、其他 setpoint 发布器同时运行。

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup tabv_flight_sim.launch
```

本入口默认 `localization:=px4_sim`，明确使用 PX4 本地估计位姿与原始仿真雷达点云；
按点云时间戳插值变换，并过滤机体自身回波，坐标系 `tabv_sim_origin` 与 FAST-LIO
`camera_init` 分离。PX4 模式默认不启动 FAST-LIO，避免无关计算负担；
需要比较时可额外传入 `run_fastlio:=true`，但这不会切换执行器的定位来源。
本轮 FAST-LIO 飞行测试出现 LIO/PX4 分歧并触发保护，因此不能称 FAST-LIO 闭环已通过。
要排查该链路可显式 `localization:=fastlio`；目前不建议使用它做自动飞行演示。

等待 MAVROS 参数同步、点云和定位就绪；未解锁前确认上方空域安全：

```bash
rosservice call /flight/prepare "{}"
rosservice call /flight/takeoff "{}"
rostopic echo /flight/status
```

prepare 仅改 SITL 参数：无 RC OFFBOARD 位、仿真悬停推力和落地速度，均要求读取/回读确认。
刚启动时参数服务可能尚未就绪，失败时不会自动解锁，应等待同步后重试。
起飞本身是垂直起飞，不由避障规划器规划。必须等 `HOLD` 且 `/flight/ready=true` 后选点。
RViz 的 2D Nav Goal 只选择 x/y，默认目标高度 1.1 m，可用 `goal_height:=...` 改变。
也可以发布三维目标（tabv_map 中的相对起点坐标，非 Gazebo 世界坐标）：

```bash
rostopic pub -1 /tabv/goal_command geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: 'tabv_map'}, pose: {position: {x: 0.8, y: 0.1, z: 1.1}, orientation: {w: 1.0}}}"
```

RViz 青色 `/tabv/flight_trajectory` 是该执行入口的轨迹，不执行橙色 `/tabv/debug_trajectory`。
TABV 检查已有三维膨胀障碍以及最低飞行高度，飞控适配器检查模式、帧转换、时间新鲜度、
速度/加速度、包络和轨迹衔接。未知空间未获安全认证，仅在受控仿真场景使用。
规划失效则悬停，定位或控制冲突触发原有保护，不自动重新解锁或夺回飞控权限。
新 TABV 目标会先停止跟踪旧轨迹，在当前位置等待新轨迹校验通过，再恢复跟踪。
空中输入不执行地面支撑栅格统计；纯空中入口将原有地空搜索的飞行高度惩罚置零，
避免在已经明确选择空中模式时仍倾向下沉。地面/混合预览保留原配置。
最低允许高度为 `minimum_air_height:=0.85` m（tabv_map 基准）；优化控制点另保留
0.02 m 的数值余量，最终样条仍按原最低高度和膨胀障碍检查，不绕过碰撞校验。
点云会同时刷新占据图并使距离场失效；每次搜索/优化前会同步重建待更新的 ESDF，
避免搜索使用新障碍、优化却读取尚未重建的距离场。原定时更新仍保留。
纯空中入口的平滑代价权重为 1、障碍距离代价权重为 40，期望距离为 0.5 m
（相对膨胀占据图），减轻优化曲线切角和实际跟踪偏差造成的边界侵入。
这些权重仅在 air_execution 开启时覆盖，不修改地空混合预览的原始权重。

暂停和落地：

```bash
rosservice call /flight/hold "{}"
rosservice call /flight/land "{}"
```

## 模型参数

包含 MID360 和 D435i 后当前总质量约 2.383 kg。旧 motorConstant=5.84e-6 在
1000 rad/s 时总推力仅约 23.36 N，几乎等于重力，没有足够余量；实测饱和不能可靠起飞。
本版四电机仿真 motorConstant 改为 1.1e-5，prepare 配置 MPC_THR_HOVER=0.63，
takeoff_speed=0.5 m/s，起飞到位超时 45 s，原跟踪误差与定位分歧保护保留。
这些是物理仿真参数，不是实机推力标定或实机控制参数。

## 验证

测试要求新启动的仿真处于 IDLE 且未解锁；重复测试须先关闭旧 launch 再重新启动。
可以显式运行会实际解锁 SITL 的测试，绝不能在实机运行：

```bash
python3 /home/uav1/amphibious_ws/src/control/amphibious_control/tests/tabv_wall_flight_sitl.py --execute-sitl
```

报告 `docs/validation/tabv_wall_flight_sitl.json` 的 result 才是实际结果；
`tabv_wall_flight_physical.json` 是物理模型轨迹，不能仅靠规划曲线判断是否真的越墙。
测试失败时尝试 AUTO.LAND，确认解除武装后才允许重启。

### 本轮实际飞行记录

在两次独立重启的 Gazebo/PX4 SITL 中，以下相同任务连续通过：
显式准备与起飞 -> tabv_map 近点 (0.8, 0.1, 1.1) -> 远点 (5.3, 1.2, 1.1)
-> 实际越墙 -> 悬停、AUTO.LAND、解除武装。

- 远点最终平面误差分别为 0.224 m、0.205 m，测试阈值为 0.25 m。
- Gazebo 物理模型穿过 world x=1.0~1.6 的墙区时，基准点最低 z 分别为
  1.164 m、1.534 m；穿越 y 均位于墙的跨度内，没有绕墙端点。
  这些是模型基准点高度，不等同于机体最低点的净空。
- 两次结束状态均为 LANDED、armed=false；定位来源均为 tabv_sim_origin/PX4 仿真估计。
- 第一轮报告为 docs/validation/tabv_wall_flight_repeat1_sitl.json，物理轨迹为
  docs/validation/tabv_wall_flight_repeat1_physical.json；第二轮为上文默认报告路径。
- 控制模块 99 项、规划适配模块 26 项单元测试通过，7 个相关 catkin 包构建成功。
  地空严格预览的墙障碍场景也通过，保留输入失效清轨迹、无执行器输出的检查。

这两次受控场景通过不等同于任意地图导航、未知区域安全或 FAST-LIO 飞行闭环通过。


下一阶段：先解决 FAST-LIO 运动精度，再给 TABV 优化轨迹增加有时间对应的地空分段，
通过 mode_manager 做停车、起飞、空中跟踪、落地和地面接管，不直接把搜索 mode 标签当飞控指令。
