# TABV 固定地—空—地任务（仅 SITL）

## 本版范围

这是两个独立 TABV 实例加一个固定分段任务执行器，不是已经完成了混合轨迹自动切段，也不是规划器自动判断何时起飞。
地面实例只做地面规划，空中实例只做空中规划；切换点由 YAML 明确指定。
本入口使用 Gazebo 真值位姿和仿真雷达点云，不使用 FAST-LIO 定位；真实定位适配留到后续。
此入口额外把同一真值底盘位姿送入 MAVROS 外部定位，避免 GPS 地面漂移阻断起飞。
PX4 参数脚本仅该入口使用：EKF2_AID_MASK=24、EKF2_HGT_MODE=3、EKF2_EV_DELAY=5；参数在 EKF 启动前加载，存档独立写到 logs/sitl_tabv_hybrid_iris_0，不覆盖旧仿真的参数存档。
不发布伪造的 /mavros/local_position；PX4 的实际 EKF 输出和既有一致性、停稳保护仍保留。
默认任务针对未改动的 hybrid_arena.world，无沟壑。已知平地先验须显式启用，只适用于该仿真场景。
空中地图只有观测障碍，不构成未知空间已验证安全的保证。

## 启动与操作

先关闭自己启动的旧仿真，避免重复 PX4、MAVROS 和控制指令发布者。

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup tabv_fixed_hybrid_sim.launch known_flat_ground:=true
```

无图形界面的 SSH 测试加 `gui:=false rviz:=false`。正常桌面启动可看 Gazebo 与 RViz。
启动后保持地面待机，不自动运动。等待定位、点云、PX4 初始化稳定，再在另一终端执行：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
rostopic echo /tabv_mission/status
rosservice call /tabv_mission/start "{}"
```

默认顺序（坐标系 tabv_map，地面底盘中心高度近似 0）：

1. 地面 TABV 行驶到 (3.2, 1.2)，到点并确认停车。
2. 等待 PX4 地面定位持续稳定，收回底盘权限，再由既有飞控执行器独立确认停稳并起飞至 1.4 m。
3. 空中 TABV 行驶至 (5.2, 1.2, 1.4)，跨过 map x≈4.3 的矮墙。
4. 检查实际降落点的地面支撑和已观测障碍，降落、落地、上锁、停车。
5. 重新开放地面权限，地面 TABV 行驶到 (6.0, 1.2)。

任务运行时不要在 RViz 重新选点或同时启动键盘/其他目标发布器。外部目标、手动指令会中断任务。
RViz 蓝色为地面路径，青色为空中路径；请结合任务状态判断当前有效段，旧路径显示不代表当前仍在执行。

```bash
rosservice call /tabv_mission/cancel "{}"
rostopic echo /hybrid/status
rostopic echo /flight/status
```

取消/故障会停止地面命令并要求空中控制器保持；不会盲目自动降落或空中上锁。
若在空中，检查状态与落地区域后显式调用：

```bash
rosservice call /hybrid/land "{}"
```

故障不会自动重试。确认已落地、上锁、静止后，再按模式管理器既有流程恢复。
不要在空中直接退出 Gazebo、强杀 PX4 或调用 reset_ground。

## 数据链路和修改位置

全部文件位于 `/home/uav1/amphibious_ws`。

- `src/bringup/amphibious_bringup/launch/tabv_fixed_hybrid_sim.launch`：独立总入口；保留旧单模态入口。
- `src/control/amphibious_control/scripts/tabv_sim_localization.py`：新增 gazebo_sim，共用一个不随模式切换重置的 3D 仿真原点。
- `src/bringup/amphibious_bringup/launch/tabv_planner.launch`：新增 topic_prefix、publish_tf，用 /tabv 与 /tabv_air 隔离两个 TABV 实例。
- `src/planning/amphibious_tabv/scripts/tabv_preview.py`：支持禁用第二实例的 TF 广播；混合入口不动态校正地面高度。
- `src/planning/tabv_planner/tabv_plan_env/include/tabv_plan_env/ground_collision.h`：地面搜索按执行器相同的高度柱和 XY 邻格检查膨胀障碍，避免搜索只看 z=0 而执行器因车身高度障碍持续停车；空中模式不使用这个 2D 投影检查。
- `src/planning/tabv_planner/tabv_plan_env/src/sdf_map.cpp` 与对应 include/tabv_plan_env/sdf_map.h：膨胀障碍地图沿用最后处理点云时间，避免零时间戳，也不把重复发布的旧地图冒充新感知。
- `src/control/amphibious_control/scripts/tabv_sim_vision.py`：只在显式真值仿真下向 MAVROS vision_pose/pose 提供底盘中心位姿，保留原始时间戳，拒绝陈旧、错误坐标系和非法姿态。
- `src/bringup/amphibious_bringup/config/sim/px4_hybrid_vision/px4-rc.params`：独立 PX4 外部定位参数；仅新任务入口通过 PATH 注入，旧入口默认参数和工作目录不变。
- `src/control/amphibious_control/scripts/tabv_fixed_mission.py`：显式开始/取消、五段任务、停稳/上锁/控制权限检查、目标回执、超时与故障处理。
- `src/control/amphibious_control/src/amphibious_control/tabv_mission_core.py`：任务合法性与段间完成条件。
- `src/bringup/amphibious_bringup/config/sim/tabv_fixed_mission.yaml`：修改本次实验的地面点、越墙飞行点及每段超时；飞行高度须与启动参数一致。
- `src/bringup/amphibious_bringup/rviz/tabv_hybrid.rviz`：地面和空中路径同时显示。
- `src/control/amphibious_control/tests/test_tabv_fixed_mission.py` 和 test_tabv_ground_projection.py：配置、切换条件与共享原点测试。

数据流：Gazebo /ground/odom（包含空中真实 3D 运动）和仿真雷达 → 共享定位桥 → 两个 preview → 各自 TABV；
地面轨迹交给 tabv_ground.py，空中 B 样条交给既有 ego_flight.py（此处 planner_source=tabv_air_sim，不运行 EGO 规划器）→ MAVROS/PX4。
mode_manager.py 管理两侧控制权限；任务节点只调用现有接口，不另起飞控指令发布者。

## 限制与下一步

起降柱检查依赖地面支撑图和已观测膨胀障碍，不认证未观测空间。换场景需重新确认地面先验和起降点，不可直接沿用。
当前任务文件不是全局自动两栖规划的替代品；应先验收固定五段任务，再接 TABV 混合搜索输出的模式分段，并补起降点可行性筛选。
实机前还需要移除真值依赖、验证 FAST-LIO 与 PX4 坐标对齐、真实起降/制动保护和失效处置。


## 自动验收工具

只在新启动、出生点尚未跑过任务的仿真中运行；它会真实地控制 SITL 运动和起降，不可用于实机，也不要与手动 start 同时执行。
完成任务后若要重跑默认实验，请确认落地上锁后重启该仿真，恢复出生点；不要从墙另一边直接重启同一组单向任务点。

```bash
source /home/uav1/amphibious_ws/tools/env.sh
python3 /home/uav1/amphibious_ws/tools/test_tabv_fixed_sitl.py --execute-sitl --cancel-first
```

先验证地面取消后命令为零，再开始完整任务；记录五段状态、Gazebo 物理位姿、两侧规划位姿、PX4 位姿、上锁和控制权限。
结果写到 docs/validation/tabv_fixed_hybrid_sitl.json；此脚本是一次性人工验收工具，不安装后台定时任务，不自动关闭仿真。
采样检查不等于连续时间安全证明，也不替代实机安全验证。


## 后续修正：转圈、飞过墙后 NO_PATH（2026-11-04）

- 混合入口的地面跟踪改用 TABV 原生全地面搜索路线，经连续性、模式、高度、地面支撑和实时障碍检查，不再直接跟踪优化 B 样条的近端回弯；旧单模态入口默认仍为 optimized。
- 地面 search/support_margin=0.15：搜索的障碍柱和支撑检查比执行侧多保留 0.15 m 缓冲，防止沿膨胀边界走入新观测障碍后起点被封死。执行侧保护没有缩小。
- 默认起飞/越墙高度提高到 1.4 m。规划和飞控原有最低 0.85 m 保护保留，优化轨迹下限额外设置 1.1 m，预留跟踪裕量。混合入口空中速度 0.35 m/s、加速度 0.4 m/s²。
- 起飞前除了停稳，还要求共享仿真位姿和 PX4 位姿误差不超过 0.12 m、姿态差不超过 5°，持续至少 2.5 秒。此检查仅适用于当前把同一真值送入外部定位的仿真入口，不可照搬到不同原点的实机坐标系。
- 空中暂时 NO_PATH 后仍先保持；仅当输入、飞控就绪、新规划及轨迹全部恢复有效，任务才有限次重发同一目标（至少间隔 2 秒，最多 3 次，不重置本段超时）。陈旧定位、外部手动保持、FAULT 或持续无路径不会触发该恢复，也不会盲目爬升/直飞/降落。
- 解锁期间暂停地面规划器输入许可，仍持续发布共享位姿和支撑图；避免飞行时地面旧目标一直重规划报错。落地上锁后恢复地面规划许可。
- 新配置位于 config/sim/tabv_hybrid_air.yaml；任务状态新增 air_goal_retries。

原先一版里，planner 暂时失败会清除飞控目标时间戳，而任务已经收到目标回执所以不再发送目标；即使规划恢复，飞控也无法接续。这是任务恢复链路缺口，不能仅把 new traj fail 当成无害打印。


### 共享仿真定位的执行坐标修正

固定任务入口新增 `tabv_flight/shared_sim_frame=true`，仅允许 `pose_source=gazebo_sim` 且源坐标为 `tabv_sim_world`。
旧版在起飞时把 PX4 外部视觉尚未完全收敛的位姿误差固定为旋转和平移，随后 PX4 收敛，固定误差依然被叠加到每条轨迹上；高频重规划可能反复追随向后的起始段。
新版使用已知共享世界坐标，不估计任意世界旋转；执行时将规划位置误差加到当前 PX4 位置上，而不是保留起飞前的临时 EKF 偏移。
原来的 0.6 m 定位差异、15 度姿态差异、轨迹连续性、速度/加速度、飞行包线和权限检查均保留；超过差异阈值仍然拒绝执行。
该选项不是 FAST-LIO 实机坐标对齐方案；其他入口默认关闭，禁止拿它掩盖真实定位漂移。


### B 样条起点与重规划一致性

空中配置新增 `manager/preserve_search_boundary=true`，其他入口仍默认关闭。
原生最小二乘参数化只近似满足起点，局部修改节点时间还会改变曲线几何，原先允许的轨迹接管误差并不保证反复重规划后无累计偏差。
启用后，优化前精确设置三次均匀 B 样条前三个控制点，使起点位置、速度和加速度满足当前搜索起始状态；优化仍固定这些点。
最终只整体缩放时间，保留曲线几何和起点位置，并利用导数控制点的欧氏范数限制速度及加速度。
时间缩放会降低起始导数而非保证非零速度完全连续，因此这仍是保守仿真适配，不是完整的动态重定时优化器。
发布前的整段碰撞检查以及执行器的轨迹接管、速度/加速度检查保持启用。
相关回归测试位于 `tabv_bspline/tests/test_exact_start.cpp`。


### 搜索额外余量的起点退出区

地面搜索的额外 0.15 m 缓冲不是执行器的基础安全距离。
如果观测更新后起点落在“基础碰撞检查允许、额外搜索缓冲禁止”的区域，原版每个候选运动的第一个采样就会被拒绝，出现只扩展一个节点的 NO_PATH。
现在距离本次搜索起点 0.3 m 内不附加该额外缓冲，离开后恢复；整个区域仍然逐点执行原来的膨胀障碍物、完整车身高度柱和地面支撑检查。
这不是清除障碍物、把未知区改成可通行，也不是降低执行器避障阈值。


### 保留仍然有效的空中轨迹片段

空中配置 `fsm/retain_validated_segment=true`。原先规划预览每秒从实测位置及零加速度重新生成整段，执行器不断重置起始时间；即使有路径，飞机也可能持续只执行轨迹开头。
新目标会撤销缓存；已有目标只在跟踪误差小于 0.5 m、输入新鲜、剩余全段按 0.02 s 采样仍通过原始碰撞检查时保留旧轨迹及原始起始时间。
保留期间发布原轨迹与 PLAN_READY 心跳；执行器仍拒绝把旧起始时间的轨迹当作新轨迹重新接管。
出现碰撞、跟踪偏差、目标变化或片段结束而尚未接近目标时，重新规划；不是关闭地图更新、忽略碰撞或重置轨迹计时。
此选项只在固定任务的空中规划实例开启，地面仍逐次更新原生搜索路径。


## 最终验收（2026-11-04）

固定五段 SITL 任务已正式通过，最终状态为 `SUCCEEDED`、`LANDED`、`GROUND_IDLE`，并通过控制权限、越墙、最终位置和上锁检查。
详细数据见 `docs/validation/TABV_FIXED_HYBRID_FINAL_20261104.zh-CN.md` 与 `docs/validation/tabv_fixed_hybrid_sitl.json`。
