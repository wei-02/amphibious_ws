# 下一步工作

## 1. 先固定当前仿真基线

当前 `tabv_hybrid_execute_sim.launch` 已能完成地面、起飞、空中、降落和地面续行。下一轮修改前，固定一组目标点和场景，记录 `/tabv_hybrid/execution_status`、规划状态、输入新鲜度和最终误差，避免同时修改地图、定位、规划和控制。

优先解决偶发 `NO_PATH`：区分点云短时缺失、地图膨胀变化、起点落入占据栅格、地面支撑不足和目标不可达。现有路径保留与输入去抖只能维持短时连续性，不能替代地图根因修复。

## 2. 接入 FAST-LIO 主线

先保持执行器不动，把混合入口中的 `tabv_sim_localization` 替换为 FAST-LIO 输出。分三步验收：静止漂移、手动地面运动、手动飞行。必须核对时间戳、重力方向、LiDAR-IMU 外参，以及 `camera_init/odom/body/PX4` 的位置和航向一致性。

只有定位稳定后，才把 FAST-LIO `/Odometry` 和 `/cloud_registered` 接入 TABV。不要通过放宽飞控差异阈值掩盖坐标错误。

## 3. 实物底盘控制

保留 `ground_control.py` 上层接口，将 Gazebo 底盘插件输出替换为真实串口或 CAN 驱动。实机驱动应实现命令超时停车、速度/转角限幅、急停、反馈里程计和通信断开诊断。

## 4. 实物飞控和模式切换

验证 MAVROS 外部定位、解锁前检查、起飞推力、降落检测和上锁条件。地面控制与飞行 setpoint 发布必须始终互斥；任何定位过期、飞控故障或人工接管都应进入停车/保持，而不是继续自动切换。

## 5. 最后扩展场景和机构

在墙、矮障碍和狭窄通道场景完成重复测试后，再关闭已知平地先验并验证未知区域探索。结构变形控制放在定位、规划和空地切换稳定之后接入，避免同时扩大故障面。

## 系统依赖

工作空间依赖 NX 已安装的 ROS Noetic、Gazebo 11、MAVROS、PCL、Eigen、OpenCV、Ceres、librealsense2、Livox SDK2，以及 Python `rospy/rospkg/yaml/pyquaternion`。编译只扩展 `/opt/ros/noetic`。

来源和本地补丁记录位于 `docs/migration-sources.json` 与 `docs/source_patches/`。
