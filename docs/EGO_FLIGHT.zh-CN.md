# EGO + FAST-LIO + PX4：仿真起飞与轨迹执行

## 本版实现

`MID360 + IMU -> FAST-LIO -> EGO -> 三次 B 样条采样 -> 坐标对齐 -> MAVROS -> PX4 位置控制器`。

PX4 保留目前已能正常飞行的仿真 EKF 定位源。本版不是把 FAST-LIO 注入 PX4 的视觉里程计输入，
也不启用 px4ctrl。规划与目标使用 FAST-LIO 坐标，执行器在起飞前同步估计两套定位的刚体变换，
补偿 MID360 相对 base_link 的安装位置，输出 PX4 本地 ENU 的位置及速度前馈。
航向保持起飞时的航向，暂不跟随 RViz 拖动方向，不改变结构、不涉及地面模式。

仅用于 Gazebo/PX4 SITL，不用于实机。需要 `/use_sim_time=true`、Gazebo 服务、健康的感知和飞控状态。
程序启动不会解锁、切模式、修改参数或发送飞行目标。必须由用户显式调用准备和起飞服务。

## 先关闭旧控制入口

如果当前飞机仍在空中，先用当前控制源降落并确认上锁，再关闭旧控制入口。
不要在空中停掉原控制器，再尝试启动这个需要地面初始化的新执行器。

保留已经运行的 `simulation.launch` 和单个 FAST-LIO 即可。
关闭旧的 `ego_sim.launch` 及其 RViz，新的飞行入口会包含它们，避免节点重名。
关闭 XTDrone 键盘通信与键盘控制终端，尤其是 `multirotor_communication.py`。
不要同时启动其他 PX4 目标发布器或原始 traj_server。执行器发现冲突会拒绝接管或停止输出。

## 启动

每个终端先执行：

```bash
source ~/amphibious_ws/tools/env.sh
```

终端 1（已有仿真则不要重复启动）：

```bash
roslaunch amphibious_bringup simulation.launch
```

终端 2，模型静止、稳定落地后启动定位（已有一个正常定位节点则不重复启动）：

```bash
roslaunch amphibious_bringup fastlio_sim.launch rviz:=false
```

终端 3：

```bash
roslaunch amphibious_bringup ego_flight_sim.launch takeoff_height:=1.0 goal_height:=1.0
```

终端 4，用于监控或发布命令：

```bash
rostopic echo /flight/status
```

命令终端也要加载环境。先显式准备无遥控器仿真：

```bash
rosservice call /flight/prepare '{}'
```

此命令仅在未解锁、IDLE 状态下把 `COM_RCL_EXCEPT` 的 OFFBOARD 位（数值 4）置上，
保留其他位。原 XTDrone 通信脚本也会设置该参数，本版不再隐式设置。
不修改 OFFBOARD 信号丢失的保护策略，不强制解锁，也不关闭其他起飞检查。
该参数可能随 PX4 实例参数存档保留；如需要恢复，先记下服务输出中的原值，在落地上锁后恢复。

确认起飞上方垂直通道有足够间隙，再请求起飞：

```bash
rosservice call /flight/takeoff '{}'
```

服务返回 success=true 只是接受请求，不是已经起飞完成。
执行器先发送至少 2 秒定位保持目标，再请求 OFFBOARD 与解锁，以最高 0.25 m/s 缓慢上升。
起飞本身是垂直爬升，不是 EGO 避障规划，不适合头顶有障碍物的位置。
等待 `/flight/status` 出现 `HOLD: Takeoff complete`，并确认 `/flight/ready` 为 true。
有定位静置漂移、坐标系不匹配或数据超时等错误时，应排查原因，不要放宽阈值强行起飞。

## 指定目标

在新 RViz 中使用 `2D Nav Goal`，点选 x/y，z 使用 launch 中的 `goal_height`。
或者发布三维坐标（示例不是对所有场景均安全的目标）：

```bash
rostopic pub -1 /planning/goal_command geometry_msgs/PoseStamped \
  '{header: {frame_id: camera_init}, pose: {position: {x: 1.0, y: 0.0, z: 1.0}, orientation: {w: 1.0}}}'
```

这些都是 FAST-LIO 初始化坐标系 `camera_init` 的绝对坐标，不是相对飞机当前位置的偏移，
也不是 Gazebo 世界坐标或 PX4 本地坐标。建议在地面静止时初始化 FAST-LIO，首次只试约 1 米的目标。
起飞高度相对 PX4 起飞点，目标高度相对 FAST-LIO 原点；若初始化时机不同，两者不一定相等。

规划器有输出且执行器接受后，状态变为 `TRACKING`，沿轨迹发送位置与速度目标。
如果 EGO 规划失败、目标被拒绝或轨迹检查失败，飞机不应为了到达目标直接走直线，而是保持当前目标。
未起飞、暂停或故障时，前端不向 EGO 转发新目标；起飞后必须重新发送目标。
规划曲线显示成功不意味着执行器必然接受，应同时看飞行状态和拒绝日志。

## 暂停、恢复和降落

```bash
rosservice call /flight/hold '{}'
rosservice call /flight/resume '{}'
rosservice call /flight/land '{}'
```

- hold：在当前位置悬停，停止跟踪并禁止新目标。
- resume：只允许健康的 HOLD 重新接受目标，不续飞旧轨迹；调用后重新点选目标。
- land：请求 PX4 AUTO.LAND。观察触地、自动上锁及状态 LANDED，再结束节点。
- FAULT 不能通过 resume 绕过，先降落并排查，重新启动执行器再飞。
- 飞控被人为切出 OFFBOARD 或出现控制器冲突时变为 RELEASED，停止发送目标，不自动抢回控制。
- RELEASED 后本执行器不接管降落，应使用当前接管控制源或明确的 MAVROS 模式指令降落。
- 不要把 Ctrl+C 当作正常降落，不要在空中强制 DISARM；杀掉执行器后交由 PX4 自身失联保护处理。

## 限制与保护

- 飞行包线：相对起飞点水平半径 6 米、高度最高 3 米；不是整个 EGO 地图范围。
- B 样条控制多边形、速度和加速度检查：最高 0.8 m/s、1.0 m/s²；EGO 默认参数仍为 0.5 m/s、0.5 m/s²。
- 起飞前至少 1 秒同步静置样本，位置变化不超过 0.15 米。
- 两套定位的位置分歧大于 0.6 米或姿态分歧大于 15 度，停止跟踪并保持 PX4 当前本地位置。
- 轨迹切换跳变超过 0.5 米、起点距离当前位置超过 0.8 米时拒绝新轨迹。
- 跟踪位置误差超过 1 米时进入故障悬停。
- 激光点云或定位过期，不继续沿旧轨迹运动；PX4 自身位置也过期时停止目标输出。
- 不自动重设坐标变换来掩盖漂移，不自动重启 OFFBOARD，不在模式丢失后自动重新解锁。
- 正常结束轨迹后保持末端位置，EGO 仍可能按实际状态继续重规划。
- 速度阈值是工程调试保护，不代表模型动力学、制动距离和碰撞安全已经完整验证。

## 修改位置

相对于 `/home/uav1/amphibious_ws`：

- `src/control/amphibious_control/scripts/ego_flight.py`：飞行状态机、控制权检查、服务与 MAVROS 输出。
- `src/control/amphibious_control/src/amphibious_control/flight_core.py`：B 样条位置/速度/加速度采样及坐标变换。
- `src/control/amphibious_control/{setup.py,CMakeLists.txt,package.xml}`：Python 模块、可执行脚本与依赖。
- `src/bringup/amphibious_bringup/launch/ego_flight_sim.launch`：新的仿真执行入口。
- `src/bringup/amphibious_bringup/launch/ego_sim.launch`：增加可选执行就绪门控，单独规划模式保持兼容。
- `src/bringup/amphibious_bringup/scripts/planning_goal.py`：起飞就绪后才允许传递目标。
- `src/bringup/amphibious_bringup/package.xml`：补充运行依赖。

## 验证记录

`docs/validation/ego-flight/` 下保存了修改前备份、测试脚本与测试日志。

- 核心数学 8 项测试：均通过，包括非均匀 B 样条解析参考、导数、坐标旋转、安装位置补偿与非法数据/包线拒绝。
- 独立模拟飞控：实际 EGO 规划器与执行器串联，测试 90 度坐标系差异下到达目标、起飞、暂停、定位超时、降落及手动模式接管。
- 独立 PX4/Gazebo 实例 7：使用实际仿真 MID360/IMU、FAST-LIO 和 EGO，完成解锁起飞、约 1 米目标跟踪、AUTO.LAND 和落地自动上锁。
- 最终回归还验证了轨迹结束后的末端保持；保持两秒后的 FAST-LIO 目标位置误差约 0.179 米，输出 12 条重规划 B 样条，最终确认 LANDED 且 armed=false。该误差不是 Gazebo 真值测量的绝对定位精度。
- 首次独立实例缺少无遥控器 OFFBOARD 配置，没有进入起飞；原始失败日志保留为 `gazebo-before-explicit-prepare.*`，修复后的结果为 `gazebo-result.json`。
- 此次短距离成功不等于复杂场景长航时或实机已经验证；先前建图纹理/精度问题仍不能据此宣布全部解决。

再次运行测试时：

```bash
source ~/amphibious_ws/tools/env.sh
python3 ~/amphibious_ws/docs/validation/ego-flight/test_flight_core.py
python3 ~/amphibious_ws/docs/validation/ego-flight/verify_flight_mock.py
```

模拟飞控测试使用随机端口、核验 master 父进程归属与唯一 mock 命名空间，不调用真实 PX4。
`verify_gazebo_flight.py` 则会启动独立仿真并实际发出仿真起飞命令，不能当作只读检查；先确认资源和端口可用。
