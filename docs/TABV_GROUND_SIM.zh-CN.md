# TABV 地面规划与底盘执行

## 范围

本入口使用 TABV 动力学搜索和 B 样条优化，不启动旧独立 A* 地面导航，不启动 EGO。
地面跟踪器只将已经校验的 TABV 地面曲线转换成 vx/wz，不生成第二条导航路径。
当前默认 localization:=ground_sim：用 /ground/odom 提供的 Gazebo 底盘真值位姿对齐仿真雷达，
独立坐标系 tabv_ground_sim_origin；不是轮式编码器里程计，不是 FAST-LIO，也不是实机定位。
这是为先验证 TABV 规划与实际车轮驱动闭环而显式隔离的仿真定位配置。
保留 localization:=px4_sim 诊断配置：仅在未解锁且有新鲜车轮接触时约束平面高度，
但当前测试发现其地面 XY 也会跳变，不能用来宣称地面定位验证通过。
原 tabv_flight_sim.launch 仍默认 PX4 仿真估计，不受此地面入口默认值影响。

搜索仅扩展 XY 加速度，禁止空中候选；短连接与最终样条都必须通过 ground_only 高度约束、
膨胀障碍和地面支撑检查。混合/空中轨迹不能进入地面执行出口。
没有地面路径就停车等待，绝不因 NO_PATH 自行解锁或起飞。

## 启动

先关闭旧仿真、空中执行、旧地面导航和键盘节点。不得同时启动两个仿真入口。
下面所有命令在 NX 执行，每个终端都要先 source：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup tabv_ground_sim.launch
```

默认严格使用观测支撑；如果出生区下视点稀疏，地图可能仍为未知，拒绝规划是预期行为。
对于本次已明确移除沟壑、具有连续地板的默认 hybrid_arena 场景，可显式启用人工平地先验：

```bash
roslaunch amphibious_bringup tabv_ground_sim.launch known_flat_ground:=true
```

该先验只把 tabv_map x/y=(-1.6,6.6) 范围内未观测支撑格设为已知平地，不会清除
观测到的不平整/下陷证据或三维障碍。坐标对应默认场景和默认出生点，不是传感器建图结果，
不是通用探索能力，不能用于实机、沟壑场景或随意换地图后的测试。
开启先验但指定其他 world 路径会被拒绝；修改默认 world 内容时仍需人工重新确认地板条件。

## 选点

启动不自动行驶，不调用 prepare/takeoff，也不解锁飞控。
等待 /hybrid/status 为 GROUND_IDLE，且 /tabv_ground/ready 为 true。
RViz Fixed Frame=tabv_map，使用 2D Nav Goal 选地面 XY 目标，高度固定为 0。
蓝色 /tabv/ground_trajectory 是地面执行路径。绿色是严格支撑预览，橙色不执行。

```bash
rostopic echo /tabv_ground/status
rostopic echo /tabv/status
```

先发送近点：

```bash
rostopic pub -1 /tabv/goal_command geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: 'tabv_map'}, pose: {position: {x: 0.8, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

等 SUCCEEDED 后，再发转弯目标：

```bash
rostopic pub -1 /tabv/goal_command geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: 'tabv_map'}, pose: {position: {x: 0.8, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}"
```

转弯到达后，可再测试较远目标：

```bash
rostopic pub -1 /tabv/goal_command geometry_msgs/PoseStamped "{header: {stamp: now, frame_id: 'tabv_map'}, pose: {position: {x: 3.0, y: 1.2, z: 0.0}, orientation: {w: 1.0}}}"
```

目标坐标为 tabv_map，不是 Gazebo 世界坐标；终点箭头暂不作为最终航向约束。
地面跟踪使用路径几何，不按空中轨迹的绝对时间强制追赶；转向误差较大时先原地转向。
初版输出上限 vx=0.2 m/s、wz=0.5 rad/s，继续经过 ground_control 限幅和加减速仲裁。
到达半径 0.15 m 内并确认静止一段时间后才显示 SUCCEEDED。
地面配置允许继续规划到距离目标 0.08 m，避免原规划器 0.20 m 近点退出阈值
与执行器 0.15 m 到达半径之间产生停车死区；空中默认仍保持 0.20 m。
离散动力学搜索的速度上限为 0.5 m/s，以保持当前网格/时间步长下的搜索连通性；
样条优化上限为 0.25 m/s，实际底盘命令上限为 0.2 m/s，不会以搜索速度直接驱动车轮。

## 停止与保护

```bash
rosservice call /tabv_ground/cancel "{}"
```

取消后必须重新选点；旧曲线不会自行恢复。新目标也会先清除旧轨迹。
定位、点云/地图、模式授权过期或车辆离地/飞控解锁时，不再输出自动行驶命令。
短暂输入中断时停车等待新鲜输入与新曲线；授权撤销、飞控解锁或总任务超时则撤销任务，须重新选点。
NO_PATH 时若最近 2 秒内收到过有效地面曲线，允许在输入新鲜且最新局部障碍/支撑检查通过时短时续行。
没有有效旧曲线、旧曲线超过 2 秒，或定位/地图/支撑不健康时停车；后续若同一目标重规划成功，可继续执行。
地面手动命令仍有优先权，会取消自动目标。不要并行运行持续发零速度的键盘节点。

## 验证

启动已确认平地先验的仿真后，可显式运行会移动模型的 SITL 测试：

```bash
python3 /home/uav1/amphibious_ws/src/control/amphibious_control/tests/tabv_ground_sitl.py --execute-sitl
```

测试依次检查 (0.8,0)、(0.8,1.0)、(3.0,1.2) 三个目标，验证 Gazebo 物理位移、
飞控始终未解锁，再检查 (5.3,1.2) 被横墙阻断及取消后零速度。
结果以 docs/validation/tabv_ground_sitl.json 为准，不以 RViz 有路径替代实测。

## 下一步

地面、空中分别通过后仍需做混合轨迹分段、停车确认、起降点可用性、任务状态保持、
起飞/落地授权和失败恢复；不能只把 search_modes 标签直接发给模式管理器。

## 远目标 NO_PATH 的优化适配修复

实际目标 (3.1813,3.5106) 出现过 NO_PATH。当前点云/支撑图中存在可通行路线，
原生动力学搜索成功，但优化后的曲线越出可通行区，被完整曲线碰撞/支撑检查拒绝。
因此 NO_PATH 不一定表示搜索图上完全不连通，也可能表示最终曲线未通过验证。

修复仅对 ground_execution 增加搜索样本路点代价，避免优化偏离已经搜索出的绕障路线。
地面控制点距离设为 0.1 m，平滑/障碍/速度可行性/路点代价权重分别为 1/40/0.01/20。
同时修正原非完整约束的曲率梯度，改为相邻位移向量的解析导数，并处理零长度与近共线段；
新增有限差分、平移不变性和退化段数值测试。混合/空中的配置权重不变。
所有最终轨迹仍必须通过原有碰撞、地面支撑及地面高度检查，没有放松保护。

同一份实时地图、位姿和目标的隔离回放已返回 PLAN_READY；采样曲线通过地面路径格式、
高度和完整支撑检查。报告：docs/validation/tabv_ground_no_path_replay.json。
本次是规划回放验证，不是该远目标已经完成物理行驶的证明；前述三目标物理记录来自修复前版本。
当前用户正在运行的原仿真没有被重启或自动下发新目标，需要 Ctrl+C 后重新启动入口加载新二进制与参数。

## 点云与行驶连续性

地面点云采用独立重处理和原子发布，避免积累点云时阻塞定位/状态心跳。
查看 /tabv/status 中 cloud_processing_seconds 与 input_age，不要仅根据 RViz 点云闪烁判定定位漂移。
短时沿旧路径续行不等于忽略 NO_PATH：仅使用 2 秒内的有效路径，并继续检查最新地图。
完整记录见 docs/validation/TABV_STABILITY_20261104.zh-CN.md。
