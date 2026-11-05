# 地面自主导航与固定空地分段任务（第一版）

> 更新：已增加目标导向探索和滚动局部地图，详见 docs/GOAL_EXPLORATION.zh-CN.md。下文“第一版”固定范围与只接受已知目标的限制已被替代；未知地面仍不可直接执行。分段任务坐标包络、感知稀疏问题与既有飞行保护不因此解除。


工作空间：/home/uav1/amphibious_ws。仅在 NX 修改，未提交或推送 Git。原 hybrid_sim.launch 的手动起降用法保留；新增 hybrid_navigation_sim.launch 承载本功能，不要同时启动两套仿真。

## 当前实现与边界

已实现：FAST-LIO 位姿/配准点云输入、平地支撑与障碍栅格、圆形足迹膨胀、8 邻域 A*（禁止斜穿墙角）、碰撞检查路径跟踪、地面手动/自动命令仲裁；固定 YAML 的 ground -> takeoff -> air -> land -> ground 分段任务；显式启动、超时/故障停止、导航与任务心跳保护。

尚未实现：TAVE/TASE 接入、自动选择起降点、自动判断何时应飞、斜坡/台阶/沟壑的可靠地形分类、动态障碍预测。当前“无地面路径”只会停车等待并最终超时，不会擅自起飞。任务不是完整两栖混合规划器，而是供后续规划结果接入的执行层。

已完成实际 Gazebo/PX4 的两段纯地面任务验证；完整空地序列通过的是独立 ROS master 下的假飞行反馈测试，不等于本版已完成真实 Gazebo 空地循环验收。既有 FAST-LIO/PX4 定位差异问题仍保留保护，不在本次绕过。

## 重要：仿真雷达近场盲区与已知出生区

实际探测发现当前 /cloud_registered 下视地面点较稀疏，严格要求整个车辆足迹都有地面支撑证据时，出生位置近场可能一直是未知。程序默认 known_start_radius=0，不会把未知区自动当成可通行。

受控平地仿真可显式给 known_start_radius:=0.9：将首次确认地面模式时、车辆周围半径 0.9 m 的区域作为“人工已知平整出生区”地图先验。这个先验只初始化固定的一块区域，不跟着车移动；新点云检测到的障碍仍会阻塞该区域，区域外仍要求真实支撑点。

该参数不是雷达建图结果，也不是通过 Gazebo 真值自动生成的地图。仅在已确认出生区整块平坦且无沟壑时使用，不要增大此值来掩盖缺图，更不要直接照搬到实机。不提供先验时若没有白色可通行区，保持停车是预期行为；后续需要加密仿真雷达地面采样或输入经过验证的支撑地图。

当前默认纯地面任务是 camera_init 下 [0.25,0] -> [0.4,0] 的短距离演示，不代表已验证任意远距离地图导航。

## 运行：先测试地面

关闭旧 hybrid_sim、simulation、FAST-LIO、EGO、飞行键盘、地面键盘等重复进程。所有终端先执行：

    source /home/uav1/amphibious_ws/tools/env.sh

受控平坦出生区的仿真启动命令：

    roslaunch amphibious_bringup hybrid_navigation_sim.launch known_start_radius:=0.9

无已知出生区先验的严格感知模式：

    roslaunch amphibious_bringup hybrid_navigation_sim.launch

可用 gui:=false rviz:=false 做无界面测试。world:=/绝对路径/场景.world 直接透传给仿真，无场景白名单。更换场景后必须重新确认出生区条件、地面高度与可用目标。

此入口自动启动一次 Gazebo、PX4、MAVROS、FAST-LIO、EGO、模式管理、地面控制、地面导航、任务节点以及 RViz。启动本身不行驶，也不解锁。

等待 /hybrid/status 为 GROUND_IDLE，/ground_nav/map 有白色可通行区。RViz Fixed Frame=camera_init；使用 2D Nav Goal 在白色区域点目标。第一版只跟踪 XY 位置，目标箭头朝向不作为最终朝向约束。

此入口的 RViz 目标只送地面导航；EGO 的 RViz 输入已隔离到 /planning/rviz_air_goal，避免地面点选同时变成飞行目标。任务运行期间拒绝外部地面/RViz 目标，须先 abort。不要另开地面键盘持续发送零速度，否则它也会优先取消自动控制。

命令行给地面目标的例子（坐标为 camera_init，不是 Gazebo world 或 PX4 local）：

    rostopic pub -1 /ground_nav/goal geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: camera_init}, pose: {position: {x: 0.35, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"

取消单个地面目标：

    rosservice call /ground_nav/cancel "{}"

## 运行：自动执行两段地面任务

默认 mission_file 是 config/sim/mission_ground.yaml，启动后仍需明确调用：

    rosservice call /mission/start "{}"

按配置连续执行两个目标，前一段位置误差小于 0.12 m、LIO 水平速度小于 0.05 m/s，并持续 0.8 秒墙钟后才算地面到达；还要确认模式为 GROUND_IDLE、飞控未解锁且 ON_GROUND，才进入下一段。

    rostopic echo /mission/status
    rostopic echo /ground_nav/status
    rostopic echo /ground/control_source

/mission/status 为 JSON，state=IDLE/RUNNING/SUCCEEDED/FAULT，index 从 0 开始。/ground_nav/status 包含 state、goal_id（ROS 目标时间戳纳秒，不能依赖传输时会重写的 header.seq）、reason、支撑/障碍/可通行栅格数量。

BLOCKED 表示支撑或障碍条件下无安全路径，会保持零自动输出；地图刷新后可重新搜索，整段默认 120 秒墙钟超时。SUCCEEDED 不等于机械朝向已对准目标箭头。

## 固定空地分段演示

先退出上一套入口，再显式加载空地任务并允许空中段：

    roslaunch amphibious_bringup hybrid_navigation_sim.launch known_start_radius:=0.9 enable_air_segments:=true mission_file:=$(rospack find amphibious_bringup)/config/sim/mission_hybrid_example.yaml

检查环境、定位和任务坐标后执行：

    rosservice call /mission/start "{}"

示例顺序：地面到 [0.25,0]，起飞，EGO 飞到 [0,0,1]，落地、自动上锁并交接地面权限，再地面到 [0.4,0]。这些只是近距离执行链路坐标，不是自动选择的越障路线；必须按实际 RViz 地图改起降点，且修改 YAML 后重启任务节点/入口才加载新配置。

空中段 z 是 camera_init 下的目标坐标，不是相对地面的统一飞行高度；takeoff 使用现有飞行执行器配置的相对起飞高度。当前安全包络、EGO 轨迹连续性检查和定位差异门控都保留。竖直起飞段仍不是障碍规划段，必须人工确认上方空间安全。

任务启动要求未解锁 GROUND_IDLE、新鲜定位/地图、没有其他地面目标；空中段必须显式开启。起飞前检查预设空中目的地具有地面支撑，真正降落前重新检查最后空中终点的支撑地图。任务只在观察到 TRACKING、随后 HOLD、位置/速度收敛后确认空中段完成；服务返回 success 不会直接当作已经起飞/落地。落地交接要求 FCU 未解锁、ON_GROUND、flight LANDED、hybrid GROUND_IDLE。

## 停止与故障

    rosservice call /mission/abort "{}"

会撤销任务地面心跳、取消导航，并尝试请求飞行 HOLD。abort 不代表已经落地；空中需要检查状态，安全时使用 /hybrid/land。不要把任务 FAULT 当成飞控自动上锁，也不要强制 reset 后继续发速度。

任务超时、手动输入、定位/模式反馈过期、定位坐标系变化、原飞行保护、仿真时钟停止/倒退，均停止任务，必须显式重新启动。地面导航检测点云/定位/权限过期后锁存 FAULT，不自动恢复旧目标。

任务进程失联时地面导航撤销自动速度。新入口同时开启飞行执行器 mission_watchdog：任务心跳失效会走已有控制授权失效保护，停止任务轨迹跟踪并保持故障状态/等待原生保护；LANDING 阶段不因任务心跳消失而中断原生降落。该参数在原 hybrid_sim.launch 默认关闭，不改变旧的手动起降入口。

任务服务请求可能尚在网络中；超时/abort 不等于取消已经发出的 FCU 请求，重新启动前应检查实际 FCU/模式状态。节点不自动反复尝试解锁，不自动挑未知落地点。

## 数据链路与修改位置

    /Odometry + /cloud_registered
      -> ground_navigation.py（平地支撑/障碍图 + A* + 跟踪）
      -> /ground/cmd_vel_auto + /ground/auto_enabled
      -> ground_control.py（手动优先仲裁 + 原限速/权限/超时）
      -> /ground/cmd_vel + /ground/drive_enabled
      -> 现有 Gazebo 轮驱插件

    mission_ground.yaml / mission_hybrid_example.yaml
      -> segmented_mission.py
      -> /ground_nav/mission_goal
      -> /hybrid/takeoff、/hybrid/land（原模式管理器）
      -> /planning/goal_command（原目标检查 -> EGO -> 飞行执行器 -> PX4）

- src/control/amphibious_control/src/amphibious_control/navigation_core.py：命令仲裁、平地栅格、A*、路径跟踪纯逻辑。
- src/control/amphibious_control/scripts/ground_navigation.py：ROS 感知/地图/路径/目标/心跳接口；传感器偏移读取 common/sensor_mounts.yaml。与当前飞行执行器一致，MID360 安装旋转暂要求为零。
- src/control/amphibious_control/src/amphibious_control/mission_core.py：任务配置校验、段顺序、状态与防过期完成令牌。
- src/control/amphibious_control/scripts/segmented_mission.py：固定任务调度、起降请求及反馈确认；当前自动任务节点明确限于仿真，不可直接接实机。
- src/control/amphibious_control/scripts/ground_control.py：新增 /ground/cmd_vel_auto 与 /ground/auto_enabled；保留原 /ground/cmd_vel_manual，手动消息（包括零速度）优先且清除旧自动指令。
- src/control/amphibious_control/scripts/ego_flight.py：新增可选任务心跳授权，不替换原飞行轨迹控制。
- src/bringup/amphibious_bringup/launch/hybrid_navigation_sim.launch：新统一入口；hybrid_sim.launch、ego_flight_sim.launch 仅新增默认关闭的 watchdog 透传参数。
- src/bringup/amphibious_bringup/config/sim/ground_navigation.yaml：栅格分辨率、圆形足迹、平地高度、支撑/障碍高度带、地图点保留时间；这些是平地仿真配置，不是实机地形标定。
- src/bringup/amphibious_bringup/config/sim/mission_ground.yaml、mission_hybrid_example.yaml：任务坐标和每段超时。
- src/bringup/amphibious_bringup/rviz/ground_navigation.rviz：配准点云、保守可通行图、地面路径、LIO 位姿。
- CMakeLists.txt 注册新节点，package.xml 增加测试依赖和更新描述。

所有路径相对于 /home/uav1/amphibious_ws。原 SDF、轮驱物理参数、降落制动和 FAST-LIO/EGO 算法本体本轮未更改。

## 验证与剩余工作

1. 64 项单元测试通过：未知/失效地图拒绝、障碍膨胀/绕行、沟状未知带拒绝（合成栅格）、斜角禁止穿越、速度跟踪、手动优先/心跳超时、任务非法顺序/坐标/超时、防旧段误完成、飞行任务授权。
2. 原 hybrid_ros_smoke.py 通过，存在旧 rospy ResourceWarning；为假反馈回归测试。
3. navigation_ros_smoke.py 在独立 ROS master 11340 通过：RViz 目标至实际网关的假运动闭环、手动零速度取消、完整空地分段（假飞行服务与假 EGO 反馈）、点云超时停车、任务进程退出撤销地面自动权限。绝不将这些假飞行回调当成实飞结果。
4. 实际 Gazebo/PX4：logs/ground_navigation_20261102_203434/result.json 和 logs/ground_navigation_20261102_203848/result.json 均为 PASS；分别完成两段自动地面任务，真值位移约 0.2561 m、0.3130 m，全程未解锁。导航和路径跟踪使用 LIO；Gazebo 真值仅用于原有底盘反馈和测试独立测量位移。
5. 完整真实物理空地任务本轮尚未验证；既有 LIO 漂移仍可能导致任务 FAULT。当前近距离演示没有验证一般迷宫绕行性能、沟壑检测、任意地形或长期运行。

复测命令（测试脚本会检查已有 PX4/Gazebo，拒绝重复启动；物理测试明确指定受控平地先验）：

    python3 /home/uav1/amphibious_ws/src/control/amphibious_control/tests/navigation_ros_smoke.py
    python3 /home/uav1/amphibious_ws/src/control/amphibious_control/tests/ground_navigation_sitl.py --execute-sitl

构建日志 logs/navigation_build.log；假反馈日志 logs/navigation_mock_validation/；备份 backups/navigation_20261102/changes.txt 及对应原文件。新增文件不应通过整体覆盖备份回滚，须按清单逐项处理。

后续顺序：先复测地面点选/两段任务，再完善地面支撑地图覆盖、解决定位一致性，验证真实 Gazebo 的固定空地任务，最后用 TAVE 等上层混合规划结果替换固定 YAML 任务。不要现在把“地面无路”直接连接为起飞服务。
