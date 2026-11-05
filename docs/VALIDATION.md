# 2026-10-30 NX 工作空间迁移验证

## 已完成的静态检查

- catkin 识别 23 个活动源码包；禁用的参考包不参与扫描。
- 11 个核心包的 rospack 路径全部位于 /home/uav1/amphibious_ws/src。
- 新 devel 继承链只有本空间和 /opt/ros/noetic，不继承 REAL_DRONE_400 或 catkin_ws。
- simulation.launch 和 hardware.launch 可展开；hardware 默认不启动设备节点。
- SDF 动态解析后的网格均存在，gz sdf -k 返回 Check complete。
- Python 脚本语法和 launch/package.xml 的 XML 解析通过。
- 原飞行 SDF 的质量、旋翼、FCU IMU 以及 XTDrone MAVROS 端口保留。
- MID360 统一位姿高度为 0.10m，模型和静态 TF 共用 sensor_mounts.yaml。

## 编译及运行回归

只读仿真回归通过，已关闭本次测试的 Gazebo、PX4、MAVROS 和独立 ROS master。没有解锁或起飞。
完整独立编译通过：All 23 packages succeeded，无失败、无遗弃包；2 个包带警告。
首次构建发现的 OpenCV4/Ceres C++14、FAST-LIO/EGO 消息依赖、roslaunch 的 PX4 节点查找问题已增加针对性修复。

本次采样结果（频率以仿真时间计，不代表 NX 满负载下墙钟实时率）：

| 接口 | 结果 |
| --- | --- |
| MAVROS | connected=true，armed=false |
| MID360 CustomMsg / PointCloud2 | 约 10Hz，3000 点/帧 |
| 雷达 IMU / 相机 IMU | 约 192Hz，无重复时间戳 |
| RGB | 640×480，rgb8，约 15Hz |
| 深度 | 640×480，32FC1，约 10Hz |
| CameraInfo | RGB/深度内参有效 |
| 飞控 IMU | 约 50Hz |
| TF | 自检所需的机体到传感器变换均存在 |
| 自检 failures | 空列表 |

运行时 /proc 映射检查通过：Gazebo 的用户目录库、PX4 可执行文件都来自 amphibious_ws，没有从旧 PX4_Firmware/catkin_ws/REAL_DRONE_400 加载运行库。
详细报告保存在 docs/validation/；可再次运行 bash tools/verify_sim.sh，仅用于 NX 有图形会话时的只读测试，使用独立 ROS/Gazebo 端口。

## 待处理的系统依赖警告

NX 系统同时安装了 OpenCV 4.2.0 和 4.5.4；/opt/ros/noetic 的 cv_bridge 是 4.2，而系统 /usr/lib/aarch64-linux-gnu/cmake/opencv4 导出的是 4.5.4。
VINS 构建因此出现 4.2/4.5 混链警告，ldd 确认 libvins_lib.so 同时加载两个版本。EGO 的直接 OpenCV 与 cv_bridge 依赖也需要在算法联调前核对。
这是原机系统依赖问题，不能通过把 OpenCV_DIR 指向当前系统 opencv4 目录消除；本次没有卸载、覆盖或改写系统 OpenCV/cv_bridge。
编译成功不等于 ABI 配置已安全统一：不要直接将当前 VINS 或视觉规划模块用于实物控制。后续应选择同一版本的 OpenCV 头文件/库和 cv_bridge，在本空间重编对应视觉包，再做运行验证。
当前默认仿真入口不运行 VINS/EGO，自检已通过；后续优先验证 FAST-LIO，但完整导航联调仍需处理上述依赖问题。

## 不属于本次验证的项目

- 没有解锁、起飞或重新测试键盘飞行。
- 没有验证 FAST-LIO 运动精度、VINS 相机标定、EGO 规划执行闭环。
- 没有启用真实 MID360/D435i/飞控，没有修改真实飞控参数。
- 没有实现无人车控制、空地切换或结构变形。
- 原始机械 URDF 仍保留旧质量，仅用于显示，不作为飞行动力学依据。
- 编译完成不代表实物或自主导航已调通。
