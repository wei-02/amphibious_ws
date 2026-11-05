# TABV 点云处理与地面连续执行修复

## 实测原因

修改前采样 25 秒：仿真对齐雷达输出最大间隔 0.330 秒，但 TABV 定位输出最大间隔
1.243 秒、地图输出最大间隔 0.997 秒。原生规划状态出现 150 次 WAIT_INPUT、31 次
WAIT_GROUND_SUPPORT、24 次 PLAN_READY。不能据 RViz 闪烁直接推断 FAST-LIO 漂移；
本入口实际上使用 Gazebo 真值定位。

点云适配器在与里程计、定时器共用的锁内解包、更新数万体素、分组支撑并重新打包，
阻塞了定位与 input_ready 心跳，触发未改动的 0.8 秒输入/支撑有效期。
同时，一次 NO_PATH 会立即发布空路径，地面跟踪器也只允许 PLAN_READY，
即使上一条路径在最新地图中仍可行，也会反复停车。

## 修改

- 地面点云重处理移出定位/状态共用锁，只在发布新地图快照时短时加锁。
- FLOAT32 点云采用 NumPy 解码/打包，支持字段偏移、行填充、大小端与非有限点过滤。
- 体素积累与支撑分组向量化；保持原体素尺寸、TTL、点数/高度/粗糙度判断及未知阻断语义。
- 使用输入失效代次，拒绝失效前尚未完成的地图结果，避免旧工作覆盖已清空地图。
- 新目标、取消、输入失效仍清旧路径。单次 NO_PATH 可短时使用最近 2 秒内收到的有效路径，
  但每次控制输出仍检查最新障碍与支撑的局部连接；超过 2 秒没有新有效路径必须停车。
- WAIT_INPUT、支撑不足、授权撤销、定位/地图过期不适用续行，不延长原安全阈值。
- /tabv/status 新增 cloud_processing_seconds 与 input_age，便于区分计算延迟和感知问题。

## 验证

- 控制 115 项、规划适配 33 项单元测试通过，包括数组与原标量语义比对、TTL/重置、
  大小端/行填充、短暂重规划失败续行和过期/输入异常拒绝。
- 完整三目标 (0.8,0)、(0.8,1)、(3,1.2) 与横墙 NO_PATH 停车测试通过。
- 修复后 25 秒采样：原生状态 26 次全部 PLAN_READY，无 WAIT_INPUT/WAIT_GROUND_SUPPORT；
  定位输出最大间隔 0.235 秒、消息年龄最大 0.024 秒；地图年龄最大 0.152 秒，
  典型点云处理约 0.06 秒。数据见 tabv_ground_stability.json。
- 之前远目标 (3.1813,3.5106) 实际绕障行驶到达，耗时 85.6 秒，
  终点误差 0.140 米；无 WAIT_INPUT/FAULT，记录了短时 NO_PATH 下安全续行。
- 运行中暂停仿真定位桥，约 0.807 秒内进入 WAIT_INPUT 并输出零速度；
  随后取消任务并恢复定位桥。整个过程未解锁飞控。

远程 SSH 未提供图形 DISPLAY，Gazebo/RViz 图形进程未成功打开，上述是无图形窗口负载的实测，
不宣称已经验证图形界面同时运行时的性能。本次没有验证 FAST-LIO、实机或动态障碍场景。
定位仍为 ground_sim、地图仍显式启用默认连续地板人工先验，不能用于沟壑或任意新地图。

## 文件

- scripts/tabv_preview.py：点云工作快照、发布与规划路径保留。
- amphibious_tabv/cloud_array.py、ground_support_array.py：批量点云与支撑计算。
- scripts/tabv_ground.py、amphibious_control/tabv_ground_core.py：限时旧路径使用及最新局部安全检查。
- docs/validation/tabv_continuity_far_goal.json：远目标行驶记录。
- docs/validation/tabv_stability_outage.json：定位中断停车记录。
- logs/tabv_ground_stability_final_sitl.log：三点与横墙实测日志。
