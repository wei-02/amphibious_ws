# 远目标导向探索与障碍旁停靠（2026-11-02）

工作空间：/home/uav1/amphibious_ws。本次直接在 NX 修改，未提交 Git。运行中的节点不会热更新，需重启入口才加载新节点与参数。最新复测和限制见文末“探索目标稳定性修复”。

## 用户需求与本版行为

不再要求用户只能点白色已知区域。目标可以在灰色未知区域、也可以在当前局部地图范围之外；保持原始目标，按朝向目标且路径代价较低的方向选择“可到达的观测边界子目标”。执行子目标仍要求完整车体足迹在已知支撑地面中、避开障碍，不能直接沿未知区域直线开过去。

流程：远目标 -> 已知可达区域内搜索观测边界 -> 朝该边界移动 -> 接收新点云并扩图 -> 重新规划 -> 原目标可达后直接到达。到达探索子目标不等于到达最终目标；已到达的邻近边界在本次请求中保留访问记录，避免一直选同一个点。代价包含目标距离、已知区域内的路径代价与局部未知信息量。

这里“粗略路线”采用目标方向/距离作为启发式，不伪造未知区中已经安全的路径；不是已经接入了完整全局探索框架或 TAVE，不保证复杂迷宫中的全局探索完备性。当前保留本次目标最近 200 个已访问边界；新目标请求会清空记录，没有长期拓扑图或完整全局回溯策略。

## 扩大规划范围

局部图仍是 20 m 左右的有界窗口，用于限制运算量；窗口随机器人移动滚动，不再固定在起点。滚动时已有点的世界坐标保持不变，超出局部窗口的点裁剪，远目标保留在 camera_init 坐标系中。

独立地面目标默认接受 camera_init 下各坐标绝对值不超过 200 m 的点；这是可配置的输入包络，不是保证 200 m 的定位精度、观测距离或导航成功率。目标坐标必须已知，环境可以未知；不会自己推断用户没有提供的目标坐标。

目标在已知可通行区时，仍使用原有 A* 路径和跟踪。前进碰到无路的方向，可以选择其他可达观测边界，包括暂时偏离目标的方向；若没有任何可达边界，则停车等待，不能通过把未知地面当作空地扩大白色区域。

## 目标在障碍里

只有目标本身或其车体足迹范围内存在新鲜障碍证据时，才尝试障碍旁停靠；未知目标不能直接当成“目标在障碍里”。在可到达区域内选择距目标最近的安全停靠栅格，最多距目标 1.5 m；车体尺寸和安全间距仍由足迹膨胀约束。没有这样的点则继续寻找可达观测边界或保持停车。

停靠后 /ground_nav/status 为 state=SUCCEEDED、completion=obstacle_approach，并保留 requested_goal；普通精确到点为 completion=exact_goal。二者明确区分，不能声称驶入了障碍中的原坐标。路径追踪保留 0.12 m 位置容差，终点朝向不约束。

固定分段任务不接受障碍旁停靠作为精确地面段成功：会停止任务并提示修改起飞/交接点，避免在错误位置继续自动起飞。独立 RViz/命令行导航可正常以障碍旁停靠结束。

## 使用

先退出旧 hybrid_navigation_sim.launch；不要重复启动仿真。

    source /home/uav1/amphibious_ws/tools/env.sh
    roslaunch amphibious_bringup hybrid_navigation_sim.launch known_start_radius:=0.9

known_start_radius:=0.9 仍仅适用于人工确认平坦的出生区，不能为了扩大范围把它改得很大。该先验固定在首次确认的出生位置，不会随车铺一条虚假的安全地面；默认 0 为严格感知模式。更换场景仍需确认 floor_z 和出生区条件。

启动后等待 GROUND_IDLE，在 RViz 使用 2D Nav Goal 可以点灰色/图外的远处位置。远目标显示在 Requested Ground Goal，绿色 Ground Path 只显示当前实际可执行的局部路径，不代表整条未知路已经安全。

命令行示例：目标 camera_init 下 x=10 m、y=0 m，不要求当前已经观测到该点：

    rostopic pub -1 /ground_nav/goal geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: camera_init}, pose: {position: {x: 10.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"

这只是输入示例，不表示当前仿真出生区到该点已经测通。不要同时运行地面键盘，手动消息仍会取消自动目标；任务活动期间外部地面目标仍拒绝，需要先 /mission/abort。

    rostopic echo /ground_nav/status
    rosservice call /ground_nav/cancel "{}"

状态 JSON：
- requested_goal：原始目标，探索期间不替换。
- subgoal：当前局部路径末端。
- navigation_mode：GOAL（原目标可达）、EXPLORE（前往观测边界）、APPROACH（障碍旁停靠）、BLOCKED（无安全路径/边界）。
- completion：exact_goal 或 obstacle_approach，尚未完成时为 null。

## 超时和配置

config/sim/ground_navigation.yaml 新增：goal_coordinate_limit=200、navigation_timeout=1200 墙钟秒、no_progress_timeout=60 墙钟秒。总时间和无进展检查触发后锁存 FAULT，不自动重放旧目标。无进展目前根据 LIO 位置变化判定，不能用它独立排除 LIO 漂移。

原地图点 TTL=30 秒、车体足迹、定位/点云新鲜度、模式授权、失联停车均保留。固定 mission YAML 每段仍有自己的超时（默认 120 秒）和坐标包络，不因独立地面导航扩大范围而自动放宽起飞/飞行实验包络。

## 关键现实限制

探索需要“移动后确实观测到新的可支撑地面”。当前仿真雷达下视点较稀疏：若车周围始终没有足够新支撑点，程序只能停在已知边界，选择别的观测边界或者超时。不能仅靠这个软件改动保证真实仿真一定持续扩图，更不能让未知沟壑变成可通行。后续应检查雷达扫描地面覆盖、点云稀疏/滤波参数，必要时加入相机/可靠地形支撑估计。本版未改雷达采样或 FAST-LIO 参数。

另外仍有 FAST-LIO 漂移、局部地图点过期、局部目标导向策略陷入复杂环境等限制。当前地面图仍是假设固定平地高度，不是完整三维地形探索规划。

## 修改位置

- src/control/amphibious_control/src/amphibious_control/navigation_core.py：FlatGrid.recenter、GoalExplorer 的可达域/前沿选择、障碍目标安全替代点。
- src/control/amphibious_control/scripts/ground_navigation.py：接收图外目标、滚动图、探索中间段不误报成功、目标/子目标和完成类别、长任务与无进展保护。
- src/control/amphibious_control/scripts/segmented_mission.py：拒绝将障碍邻近点误当精确起飞/交接点。
- src/bringup/amphibious_bringup/config/sim/ground_navigation.yaml：新包络和超时。
- src/bringup/amphibious_bringup/rviz/ground_navigation.rviz：显示原始目标。
- src/control/amphibious_control/tests/test_exploration.py：增量感知、越过起始地图边界、未知地面拒绝、障碍旁安全点、断开的已知区域不直穿等测试。
- src/control/amphibious_control/tests/navigation_ros_smoke.py：新增 --exploration，使用随机器人移动的有限范围合成点云验证探索与停靠。

## 验证

74 项单元测试通过。amphibious_control/amphibious_bringup 构建通过，日志 logs/exploration_build.log。

独立 master 11340 的 --exploration 测试通过：4 m 局部窗口、1.25 m 模拟感知范围、原始目标 x=4 m（在初始图外），依次观察到 EXPLORE、越过原图范围、滚动更新并完成 exact_goal；随后障碍目标转为 APPROACH 并以 obstacle_approach 停车。该测试是合成点云与假运动反馈，未连接 Gazebo/PX4；记录 logs/navigation_mock_validation/exploration_result.json。

首次将有限感知模式与全部旧假飞行任务混合测试时，在最后地面段触发反馈超时，未通过；后续将探索专用测试独立运行后通过，没有放宽现有新鲜度保护。普通 navigation_ros_smoke.py 回归随后也通过：RViz 闭环、手动接管、固定空地分段（假飞行）、点云超时和任务退出停车。原物理地面回归脚本发现用户已有 PX4/Gazebo 后按设计拒绝重复启动，没有终止用户仿真。

本版尚未完成真实 Gazebo 远目标探索验收，不将之前两轮短距离地面成功当成本版远距离验证。

复测：

    source /home/uav1/amphibious_ws/tools/env.sh
    python3 /home/uav1/amphibious_ws/src/control/amphibious_control/tests/navigation_ros_smoke.py --exploration

原来运行中的节点不会自动热加载这些更改，请手动退出并重新启动。备份目录为 backups/exploration_20261102_210257（也由 /tmp/amphibious_exploration_backup 指向），changes.txt 逐项记录修改，勿整体覆盖工作空间。


## 探索目标稳定性修复（2026-11-02 晚间）

### 已复现的问题

在真实 Gazebo/PX4 中，发送 `camera_init` 下的 `(6.148, 2.134)`，
原版运行约 100 秒墙钟时间，局部目标变化 21 次，始终没有驶离起点附近。
记录见 `logs/far_goal_fresh_20261102_215736/result.json`。

原因之一是新探索候选排除 0.25 m 内的点，而到达阈值为 0.12 m。
每 0.8 秒重新选择目标时，机器人尚未到达的子目标因距离变近被排除，转而追踪另一侧的点。
另外，已访问记录原来会在 60 秒后过期，有限已知区域中会反复重选相同观测点。

### 修改后的行为

- 原始目标和当前探索子目标分开保存。当前子目标路径仍安全时保持目标，仅重新规划到它的路径，不因进入 0.25 m 范围而放弃。
- 子目标进入 0.12 m 到达范围、满足原有低速和 0.8 秒停稳条件后，才标记已访问并选择下一个点。
- 原始目标已可安全到达时可直接切换到最终目标；当前子目标因障碍、失去支撑或地图变化不可达时允许安全重选或停车，不盲目保持失效路径。
- 已访问记录在当前目标请求内保留最近 200 个点，不再每 60 秒过期；新请求（包括相同坐标的重新请求）会清空历史。访问过的位置仍可作为中途路径经过，只限制重复选择相邻观测终点。
- 无进展保护使用 0.25 m 空间区域访问记录。进入新区域算进展；在相同区域来回移动不再无限刷新计时。仍使用原 `no_progress_timeout=60` 墙钟秒，允许绕障探索新区域，但不能仅凭此排除定位漂移。
- 新增目标接收和子目标切换日志；`/ground_nav/status` 增加 `explored_regions`、`progress_age`，保留原 `requested_goal`、`subgoal` 和安全状态。

地图 TTL、车体足迹、感知新鲜度、定位输入、底盘速度、飞控授权与降落参数没有放宽。
本次没有修改传感器采样、FAST-LIO、地面高度判定或地图支撑规则。

### 当前验收边界

89 项单元测试通过，新增覆盖接近子目标不换点、停稳等待、地图增长、障碍失效、
支撑丢失、最终目标接管、访问记录不自动过期、新请求复位、来回运动不伪造进展等情形。

补充回归：最终代码的 `navigation_ros_smoke.py --exploration` 通过，包括有限合成感知扩图、滚动地图远目标收敛、障碍旁停靠与停稳；该测试不使用真实 Gazebo 运动。
真实 Gazebo/PX4 两段短程地面任务也通过，实际位移约 0.251 m，记录为 `logs/ground_navigation_20261102_221242/result.json`。
`amphibious_control` 构建通过，日志为 `logs/frontier_fix_build.log`。

最新真实 Gazebo/PX4 复测：`logs/ground_exploration_20261102_221042/result.json`。
第一个探索子目标正常完成，后续因为机器人脚下没有完整新鲜支撑区域而停车，
测试观察约 37 秒墙钟时间后以 `SAFE_BLOCKED` 结束，实际最远离开起点约 0.445 m。
测试脚本随后取消目标并关闭自己启动的仿真。`SAFE_BLOCKED` 不是最终目标成功。
之前一次中间版本记录在 `logs/ground_exploration_20261102_220731`，该版本尚未去掉访问记录的 60 秒过期，不代表最终代码。

**真实场景的远距离目标仍未完成验收。** 当前修复的是子目标抖动和重复重选问题，
不是把缺失支撑的未知区改为可通行；下一步需检查地面点云覆盖、支撑高度和局部可通行区域连通性。

### 文件与复测

- `src/control/amphibious_control/src/amphibious_control/navigation_core.py`：子目标保持、访问记录、`SpatialProgress`。
- `src/control/amphibious_control/scripts/ground_navigation.py`：新请求复位、空间无进展监测、子目标事件日志与状态输出。
- `src/control/amphibious_control/tests/test_exploration.py`：上述回归用例。
- `src/control/amphibious_control/tests/ground_exploration_sitl.py`：真实场景远目标测试，记录定位、实际运动、路径、控制与状态；不会解锁旋翼。

正常启动命令不变。独立复测脚本会自行启动无界面仿真，须先关闭已有 PX4/Gazebo；禁止实机运行：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
python3 /home/uav1/amphibious_ws/src/control/amphibious_control/tests/ground_exploration_sitl.py --execute-sitl
```

测试可能报告 `GOAL_REACHED`、`SAFE_BLOCKED`、`FAULT`、`TIME_LIMIT` 或 `ERROR`，只有第一种代表到达最终目标。
默认最多观察 100 秒墙钟时间，连续阻塞约 20 秒则记录并结束测试，不会把安全停车当作远距离成功。
源文件备份：`backups/frontier_fix_20261102_220545`；没有提交或推送 Git。
