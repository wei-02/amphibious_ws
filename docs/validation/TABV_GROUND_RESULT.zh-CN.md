# TABV 地面仿真实测记录

## 测试配置

- 场景：默认 hybrid_arena.world，连续地板，无沟壑。
- 入口：tabv_ground_sim.launch，gui:=false，rviz:=false，known_flat_ground:=true。
- 定位：ground_sim，Gazebo 底盘真值，不是 FAST-LIO 或轮编码器。
- 地图：仿真雷达三维障碍点云 + 显式人工平地支撑先验。
- 地面独立 TABV 搜索/优化/几何跟踪，经原地面控制仲裁驱动车轮。

## 本次结果

- 三个目标 (0.8,0)、(0.8,1.0)、(3.0,1.2) 依次到达并静止。
- 每个目标同时检查 TABV 定位误差 <0.18 m 和 Gazebo 物理终点误差 <0.25 m。
- 总物理净位移 3.146 m，采样最大底盘高度 0.165 m。
- (5.3,1.2) 横墙阻断：WAIT_PLAN / NO_PATH，保持停车，不会自动起飞。
- 取消后输出零速度；整个测试飞控始终未解锁。
- 最终状态 CANCELED，无残留自动任务。

机器报告：docs/validation/tabv_ground_sitl.json；位置采样：tabv_ground_physical.json。
本次日志：logs/tabv_ground_sitl_close_goal.log。

## 修复及边界

复测发现原规划器在距目标 0.20 m 内拒绝重规划，而执行器要求 <0.15 m 才到达，
可能停在两者之间。新增 manager/minimum_goal_distance，地面配置为 0.08 m，
空中默认 0.20 m 不变。修复后重新执行完整三目标和横墙测试通过。
障碍/支撑校验仍开启；被阻挡的最近路径点不允许输出平移命令。

控制模块 112 项、规划适配模块 26 项单元测试通过；相关 7 包编译通过。
空中与地面 launch 解析通过，但本轮没有重新执行完整空中飞行实测。
本记录不证明 FAST-LIO 定位、未知地形探索或自动地空切换已经完成。
下一步仍需混合路径分段、起降点检查、控制权交接和故障恢复。
