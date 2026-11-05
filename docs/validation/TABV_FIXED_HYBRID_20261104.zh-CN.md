# 固定 TABV 地—空—地 SITL 验证（2026-11-04）

## 范围

NX /home/uav1/amphibious_ws，Gazebo + PX4 SITL，gui=false、rviz=false；SSH 无图形显示，未声称验证了图形窗口渲染。
使用共享 Gazebo 真值定位与雷达点云，PX4 外部定位也来自该真值。显式启用未改动 hybrid_arena 的平地支撑先验。
不是 FAST-LIO 或实机定位验收，也不是 TABV 自动混合轨迹分段验收。

## 本次结果

- 修复后完整任务 SUCCEEDED，五段均观测到，终点 XY 误差 0.1374 m。
- 地面取消测试：CANCELED，速度/角速度命令均为 0，飞控未解锁。
- 采样检查：地空权限没有同时为真；飞控解锁期间底盘命令为零；两段地面任务均未解锁；最终已落地上锁；空中越过墙的位置有高于 0.85 m 的观测。
- 控制 Python 单元测试 127 项通过；规划适配 Python 单元测试 33 项通过；地面障碍柱 C++ gtest 4 项通过。catkin_test_results 汇总显示 8，但对应 XML 中实际 tests=4，避免重复计数。
- 原地面/空中单模态启动文件 roslaunch --nodes 解析通过；未分别重跑完整单模态运动回归。
- 完成后确认 MAVROS armed=false，再向本次自有 roslaunch 发送 SIGINT；没有留下自动运动任务。

## 实际发现并修复

1. 膨胀地图消息时间戳为零导致任务安全检查拒绝开始：改为最后完成处理的点云时间戳，不用重复发布的当前时间伪装新观测。
2. GPS 地面定位跳变/漂移导致 PX4 停稳保护拒绝起飞：保留拒绝条件，新增独立启动前外部定位参数和真值 vision_pose 输入；新增单独 PX4 工作目录，不改旧入口参数存档。
3. 地面重复测试中，规划按 z=0 检查而执行按车身高度柱和邻格检查，出现 PLAN_READY 但底盘停车直至超时：地面 motionFree 与执行侧对齐高度柱和邻格碰撞语义；空中 3D 检查不变。
4. 一次性验收脚本重启任务后读到旧的 latched CANCELED：加入短暂反馈同步窗口，避免把服务成功前的旧状态当作新任务结束；失败验收以非零退出码结束。

## 记录与限制

- tabv_fixed_hybrid_sitl.json：修复后的完整五段任务、取消测试和全部采样检查。
- tabv_fixed_hybrid_success_first.json：地面柱一致性修复前的一次完整成功记录，不代替最终版本验收。
- tabv_fixed_hybrid_ground_projection_failure.json：地面柱不一致造成的超时记录，保留失败证据。
- tabv_fixed_hybrid_preflight_rejection.json、tabv_fixed_hybrid_gps_rejection.json：原 GPS 定位导致的起飞拒绝证据。
- logs/tabv_fixed_hybrid_column.log：最终仿真运行日志；logs/tabv_ground_column_build.log 和 logs/tabv_ground_column_tests.log：地面投影修复的构建/测试日志。

实际空中终点附近出现过 NO_PATH 并保持。任务不是无条件忽略 NO_PATH：只有已经实测到达目标 0.2 m 内、速度小于 0.15 m/s 持续至少 1 秒，才结束空中段；否则保持等待并超时停任务，不自动盲目直飞或降落。
本次采样验证和一次最终版本闭环通过不等于长期稳定性证明，仍需多次冷启动、不同目标和人工障碍布置回归。
共享坐标原点、支撑判断、外部定位和控制器本身都仍为仿真设计；未知空间、真实地面地形和实机失效保护不在本次结论内。
