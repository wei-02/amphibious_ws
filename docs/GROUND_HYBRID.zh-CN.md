# 地面控制与人工空地切换（第一版）

## 范围

本版直接部署在 NX 的 /home/uav1/amphibious_ws。默认地面，人工请求起飞和降落；没有自动障碍判断、地面自主规划和结构变形。实机串口驱动尚未实现，不允许把本仿真入口用于实机。FAST-LIO 漂移保护保持不变，可能拒绝起飞或触发 FAULT。

## 启动：先做地面测试

关闭旧 simulation、键盘飞行控制和 ego_flight_sim，避免重复 Gazebo、PX4 和控制发布者。

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup ground_sim.launch
```

默认 ground_test.world 是无障碍平地。该入口启动 Gazebo、PX4/MAVROS、模式管理和地面网关；不启动 FAST-LIO/EGO/飞行执行器，不会自动解锁。等待状态 GROUND_IDLE。

第二终端：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
rosrun amphibious_control ground_keyboard.py
```

W/S 前后，A/D 原地转向，空格停止，Q 退出。按住按键依赖终端按键重复；超过 0.25 秒没有新按键会输出零速度，首次按住时可能短暂停顿。先低速测试轮子方向。禁止同时运行 XTDrone 飞行键盘节点。

## 人工空地切换

停止上一套地面 launch，再启动下列入口；它已包含仿真、FAST-LIO 和飞行执行器，不要重复启动它们。

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup hybrid_sim.launch
```

默认不启动 EGO，起飞后只悬停。定位正常且现场仿真状态已检查后，人为请求：

```bash
rosservice call /hybrid/takeoff '{}'
rosservice call /hybrid/land '{}'
```

起飞请求先撤销地面指令权限、零速制动，并确认实际反馈静止持续 1 秒，再调用仿真专用 /flight/prepare 和 /flight/takeoff。服务 success 只代表请求接受，不代表已经飞起来。降落后必须有 ON_GROUND、未解锁、执行器 LANDED 和持续静止反馈，才恢复地面权限；旧地面指令不会重放。

已有 FAULT 不会自动恢复地面。检查飞控已解除驱动、落地且静止后可尝试：

```bash
rosservice call /hybrid/reset_ground '{}'
```

该请求不能解除飞行执行器本身的 FAULT，也不重新解锁；如执行器尚未释放控制，应先安全降落/停止后重启相关入口。仿真时钟倒退需重启本套控制，不能靠 reset_ground 绕过。

后续需要空中 EGO 目标时：

```bash
roslaunch amphibious_bringup hybrid_sim.launch planning:=true rviz:=true
```

RViz 目标只在起飞完成后生效。该版本没有地面自主目标执行。

## 状态与接口

```bash
rostopic echo /hybrid/status
rostopic echo /flight/status
rostopic echo /ground/cmd_vel
rostopic echo /ground/odom
```

- /ground/cmd_vel_manual：geometry_msgs/TwistStamped；frame_id 必须为 base_link，有效时间戳；只使用 linear.x (m/s)、angular.z (rad/s)。其他速度分量必须为零。
- /ground/cmd_vel：geometry_msgs/Twist，最终速度，只由 ground_control 发布。
- /ground/drive_enabled：底层驱动使能心跳；失效后仿真驱动撤销驱动力。
- /hybrid/ground_allowed：手动地面运动权限心跳。
- /hybrid/ground_brake：只允许零速制动的权限，用于地面待命/停车确认。
- /hybrid/takeoff_allowed：空中执行授权心跳；混合模式下直接调用 /flight/takeoff 不能绕过停车授权。
- /ground/odom：仿真车体反馈，世界位姿 + 机体系速度；只用于底盘反馈、停车判定和诊断，不输入 EGO，不发布 TF。

网关指令超时默认 0.3 秒，模式授权超时 0.5 秒，Gazebo 后端命令/使能超时 0.3 秒。节点死亡后，后端超时撤销驱动力，不保证坡面机械驻车；本版平地测试，实机需要控制器超时保护及实际制动能力。

## 文件

- src/control/amphibious_control/scripts/ground_control.py：限速、斜坡、超时、授权与新指令检查。
- src/control/amphibious_control/scripts/mode_manager.py：地面/停车/起飞/空中/降落/故障状态机及服务调度。
- src/control/amphibious_control/scripts/ground_keyboard.py：地面输入，不提供解锁按键。
- src/control/amphibious_control/src/amphibious_control/ground_core.py：可脱离 ROS 测试的状态机和速度网关。
- src/control/amphibious_control/src/amphibious_control/ground_ros.py：统一反馈检查。
- src/control/amphibious_control/scripts/ego_flight.py：增加混合模式授权检查，确认 LANDED 后支持再次显式起飞。
- src/description/amphibious_description/src/ground_drive.cpp：仿真四轮驱动插件，ODE 有限力矩速度电机，未授权时轮子被动转动。
- src/description/amphibious_description/scripts/render_model.py：ground_drive 开启时在内存 SDF 中添加驱动，固定 left/right 变形关节、修正车轮限值、使用圆柱轮胎碰撞体。旋翼和飞控传感器保持原配置。
- src/description/amphibious_description/config/chassis.yaml：轮半径、轮宽、轮距、力矩、摩擦等。
- src/bringup/amphibious_bringup/config/common/ground_control.yaml：共用地面控制限值。
- src/bringup/amphibious_bringup/config/common/modes.yaml：切换时间参数。
- src/bringup/amphibious_bringup/config/real/chassis.yaml：禁用的实机接口占位；端口和波特率故意留空，不能直接启用。

模块化主模型现在由 `amphibious_description/urdf/amphibious.urdf.xacro` 维护；
PX4 仿真仍保留 `models/amphibious_px4/amphibious_px4.sdf` 作为兼容后端。
`ground_drive` 参数决定是否加载地面驱动配置，混合执行入口会开启它；这不会改变
FAST-LIO、EGO 或 TABV 的算法参数。

## 实机适配边界

键盘、地面网关和模式管理器不处理串口，后续可共用。未来底盘后端需接收 /ground/cmd_vel，同时遵守 /ground/drive_enabled 心跳；解析反馈并输出真实、有效时间戳的 /ground/odom 速度，严禁用命令速度冒充实测反馈。

本地保存的 vehicle_chassic 固件已有 0x5A + v/w + 校验命令，0xA5 + 实测 v/w/angle + 校验反馈；当前两路电机控制，angle 固定零。实际烧录协议、字节序、串口参数、左右方向、轮距和电机结构仍需核对；串口流解析必须处理半包、粘包和错误重同步。还需控制器端失联停车及可确认的驱动禁用/急停，不能只依靠 NX 发布零速度。

现有飞行执行器仍限定仿真；仿真专用参数准备不能直接用于实机。实机飞控模式、起飞降落与失效保护需单独验证，不是替换串口配置即可实飞。

## 验证

```bash
source /home/uav1/amphibious_ws/tools/env.sh
python3 -m unittest discover -s /home/uav1/amphibious_ws/src/control/amphibious_control/tests -p 'test_*.py' -v
python3 /home/uav1/amphibious_ws/src/control/amphibious_control/tests/hybrid_ros_smoke.py
```

第二条是独立 ROS master (11339) 的模拟反馈测试，运行实际网关/模式节点，但飞行服务为假服务；不连接 PX4，不发送真实解锁，不验证实际起降物理效果。日志在 logs/hybrid_mock_validation/。物理仿真中的完整起降仍需单独验证。地面物理短时测试结果见下方记录。


## 2026-11-02 实际验证记录

- 已在 NX 编译 amphibious_control、amphibious_description、amphibious_bringup，三个包全部成功。
- 27 项单元测试通过，覆盖速度限幅/超时/时钟回退、连续停车确认、故障锁存、两次空地循环、授权过期拒绝起飞、LANDED 后重新检查健康条件。
- 独立 master 的 ROS 假反馈测试通过：两次地面→模拟起飞→模拟降落→地面，空中地面指令无效、不重放旧指令、模式节点退出后停止并撤销驱动。飞行服务均为假服务，没有实际解锁。
- 飞行版和地面版渲染 SDF 均通过 gz sdf -k；解析器对已有 include 模型给出 XML version 警告，但检查退出码为 0。未开启 ground_drive 时渲染结果与修改前逐字一致。
- 实际 Gazebo + PX4 SITL 的无指令启动通过：插件发布 /ground/odom，模式进入 GROUND_IDLE，飞控保持未解锁。
- 实际 Gazebo 地面短时运动测试通过方向与停车检查：前进峰值 0.10307 m/s，后退反向峰值 0.10262 m/s；左转正向峰值 0.04011 rad/s，右转反向峰值 0.03782 rad/s。测试前后退命令为 ±0.1 m/s，转向命令为 ±0.3 rad/s，每段约 1.5 秒墙钟时间。
- 转向短时响应偏弱，后续需结合仿真实时倍率、轮胎摩擦和轮驱动力矩调参；本次不宣称已完成速度跟踪性能验收。
- 没有执行实际解锁/起飞/降落；完整物理空地循环尚待人工验证。FAST-LIO 漂移问题没有在本版修复或绕过。
- 所有本轮测试启动的 Gazebo、PX4、ROS master 和控制测试进程均在测试后退出。

构建日志：logs/hybrid_build.log。模拟反馈日志：logs/hybrid_mock_validation/。Gazebo 地面启动/运动日志：logs/hybrid_ground_startup.log、logs/hybrid_ground_motion.log。

修改前备份：backups/hybrid_20261102_102136。changes.txt 按顺序记录 ADD/MODIFY；回滚时以每个路径首次记录判断原有/新增文件，新增文件的中间版本备份不是原始文件。不要直接把整个备份目录覆盖回去。


## 后续修正与实测：停车抖动（2026-11-02）

见 logs/STATIONARITY_AND_CYCLE_20261102.zh-CN.md。停车判定已从逐帧速度改为0.5秒带时间权重的RMS窗口，保留持续移动拒绝、大突发运动拦截、2.2秒仿真时间连续停车和原定位检查。LANDING阶段保持空中授权至落地交接，避免land服务到达前短暂FAULT。

最新两轮实际Gazebo/PX4空地循环通过，落地后行驶0.156米并停车；但中间测试有起飞超时失败，不代表长期可靠性已经验证。当前hybrid_sim默认场景请以launch的world为准（本次为ego_swarm.world），空平地仅用于地面测试，不建议用于验证雷达定位起飞。

手动重启入口：source /home/uav1/amphibious_ws/tools/env.sh 后运行 roslaunch amphibious_bringup hybrid_sim.launch。不要重复运行另一套simulation、FAST-LIO或飞行键盘。


## 后续修正：降落触地制动（2026-11-02）

见 logs/LANDING_SMOOTHING_20261102.zh-CN.md。hybrid_sim 默认下降速度 0.5 m/s，正常降落先收速，触地后有限轮端制动；最新约 1 m 保护降落测得触地后 5 秒位移约 0.95 cm，且自动上锁。起飞仍触发 LIO/PX4 定位差异，因此本轮不宣称完整空地循环通过。不要将下降速度设置为低于本机 MPC_LAND_CRWL；prepare 会拒绝不一致配置。


## 新增：地面导航与分段任务（2026-11-02）

使用独立入口 hybrid_navigation_sim.launch，详见 docs/GROUND_NAVIGATION.zh-CN.md。原 hybrid_sim.launch 手动用法保持。新功能包括保守平地 A*、地面跟踪、手动/自动仲裁、显式启动的固定空地分段任务；TAVE 尚未接入。地面两段任务已通过实际 Gazebo/PX4 验证，空地任务目前仅假飞行反馈闭环通过。仿真雷达近场支撑不足时，默认保持未知停车；已确认平坦的受控出生区可显式给 known_start_radius:=0.9，不可将该地图先验当作真实传感器感知。
