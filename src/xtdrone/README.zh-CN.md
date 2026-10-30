# XTDrone 第一版：自己的机体，仅飞行

## 这一版是什么

交付主文件是 `../urdf/amphibious_flight.sdf`。它不是只有外观的 SDF：
包含本项目机体外观、合并后的质量/质心/惯量、四个独立旋翼、电机推力插件、FCU IMU、GPS、
磁力计、气压计及 MAVLink 接口。可安装进现有 XTDrone/PX4 Gazebo Classic 的 models 目录。

目标是先熟悉“自己的模型替换进 XTDrone”，不追求一次完成全系统：

- 车轮和两侧变形机构在零位合并为固定机体，暂时不能轮式驱动或变形。
- 四个原旋翼组件分别作为 rotor_0~3，位置来自当前机械 URDF，轴向朝上。
- 不是只修改 Iris 外观、继续使用 Iris 的 1.5 kg 质量；保留当前机械模型的约 5.8899 kg。
- 机体碰撞采用简化箱体和四个轮子圆柱，外观保留原 STL；不是精确碰撞/气动模型。
- 此入口不包含 D435i、MID360、FAST-LIO、TABV 或 px4ctrl，避免初次起飞同时引入多个故障源。
- 本地没有 ROS/Gazebo/PX4，**没有实际编译、加载或成功起飞记录**。下面是可安装的候选配置和验收步骤，不是已验证飞行承诺。

## 1. NX 上拉取

在你原来已经能运行 XTDrone 的 Linux 环境使用。先确认原装 Iris 能正常起飞。
NX 是否具备可用 Gazebo 渲染与 PX4 插件，以原环境为准；不在这里重新安装整套平台。

```bash
git clone https://github.com/wei-02/Amphibious.git
cd Amphibious
python3 src/scripts/check_xtdrone_model.py
```

已有仓库则先保存自己的修改，再用 `git pull --ff-only`，不要覆盖未保存文件。
GitHub 仓库里模型 ROS 包位于 `src/`；本地开发工作空间对应 `amphibious_ws/src/amphibious_description/`。
这里的飞行安装不需要编译本仓库历史 build/devel，也不需要启动原 ROS 底盘 launch。
Python 工具仅用标准库，支持 Python 3.8 及以上。

## 2. 安装模型，不覆盖 Iris

把下面 PX4 路径改成你原来 XTDrone 使用的路径：

```bash
python3 src/scripts/install_xtdrone_model.py --px4-root "$HOME/PX4_Firmware"
```

也可能是 `~/PX4-Autopilot`。工具查找 Gazebo Classic models 目录，复制为新的 `amphibious_flight`，
内含 `amphibious_flight.sdf`、`model.config` 和 meshes。不会改 Iris、PX4 固件或控制参数。
若模型目录已存在，会拒绝覆盖；先确认旧目录用途，再人工备份/移走它。
非标准布局可另传 `--models-dir /实际的Gazebo/models目录`；找到目录并不表示所有新版 PX4 都兼容此旧插件配置。

模型用 `model://amphibious_flight/meshes/...`，没有 Windows 绝对路径。
需沿用原 PX4 的 Gazebo 环境设置，让其 models 路径在 `GAZEBO_MODEL_PATH` 中，
以及 Gazebo 插件路径可加载 `libgazebo_motor_model.so`、`libgazebo_mavlink_interface.so` 等。
仅安装 Gazebo ROS 插件不能替代 PX4 SITL 插件，名称相似的 FCU IMU 与 ROS IMU 也不能互换。

## 3. 推荐：只改你已经跑通的 XTDrone launch

若原启动文件包含 `single_vehicle_spawn_xtd.launch` 并分别提供 vehicle/sdf：

```xml
<arg name="vehicle" value="iris"/>
<arg name="sdf" value="amphibious_flight"/>
```

只将 sdf 改为新模型，保留 `vehicle=iris`，以继续使用原 Iris airframe 和 `iris_0` 通信前缀。
**不要把 vehicle 也直接改成 amphibious_flight**，否则原 PX4 的 rcS 可能找不到对应 airframe。
出生高度建议 z=0.3 m，避免轮子一开始插入地面；多实例编号、MAVLink/MAVROS 端口沿用已成功配置。
不要同时运行 `sensors_gazebo.launch` 或原 `amphibious.launch`，它们会启动另一个 Gazebo/模型入口。

如果原 launch 只有 vehicle 没有独立 sdf 参数，先参考其实现显式分开两者；不要为了选模型覆盖整个 Iris 文件夹。

## 4. 可选的单机 launch

附带 `../launch/xtdrone_flight.launch`，针对 XTDrone 旧版 `single_vehicle_spawn_xtd.launch` 接口：

```bash
source /opt/ros/noetic/setup.bash
# 按你原来方式加载 PX4/XTDrone 的 ROS_PACKAGE_PATH、GAZEBO_PLUGIN_PATH 和 GAZEBO_MODEL_PATH
roslaunch "$PWD/src/launch/xtdrone_flight.launch"
```

已 source 本模型包的 catkin 工作空间也可 `roslaunch amphibious_description xtdrone_flight.launch`。
此 launch 的默认端口来自所参考的 XTDrone：fcu_url=udp://:24540@localhost:34580，
仿真 UDP=18570，TCP=4560；不适用你原版本时应替换为原来成功的端口组合。
如果报找不到 `single_vehicle_spawn_xtd.launch`、`mavlink_sitl_gazebo` 或启动脚本接口不同，
优先用第 3 节的旧成功 launch，而不是升级/混装 PX4 插件。

## 5. 手动起飞验收，命令只用于 SITL

启动原 XTDrone 通信节点，目录使用你实际安装位置：

```bash
cd ~/XTDrone/communication
python3 multirotor_communication.py iris 0
```

如果你的原环境用 Python2，则沿用已可用的解释器及依赖。
另开终端检查：

```bash
rostopic echo /iris_0/mavros/state
rostopic echo /iris_0/mavros/local_position/pose
```

先确认 connected=true、模型无明显抖动、定位正常；保持周围仿真空域无障碍。
在独立 SITL 中手动发送本地 ENU 高度目标，通信节点会持续重发：

```bash
rostopic pub -1 /xtdrone/iris_0/cmd_pose_enu geometry_msgs/Pose \
  '{position: {x: 0, y: 0, z: 1.0}, orientation: {x: 0, y: 0, z: 0, w: 1}}'
# 先观察 setpoint 已持续发布至少两秒，再切换模式、解锁
rostopic pub -1 /xtdrone/iris_0/cmd std_msgs/String 'data: "OFFBOARD"'
rostopic pub -1 /xtdrone/iris_0/cmd std_msgs/String 'data: "ARM"'
```

目标 x/y 必须对应当前本地位置，非零出生坐标时不要盲用上述 0/0。
检查 mavros/state 实际 mode/armed，而不是只看通信脚本打印，原脚本的服务结果判断不能代替 FCU 确认。
若拒绝解锁，先查 PX4 控制台原因；不要直接关闭所有检查或用 force-arm。

先低空悬停，随后请求降落：

```bash
rostopic pub -1 /xtdrone/iris_0/cmd std_msgs/String 'data: "AUTO.LAND"'
rostopic echo /iris_0/mavros/extended_state
```

确认 landed 和静止后才考虑解除解锁；不要空中 DISARM。通信节点会重发最后目标，
不要再同时运行 px4ctrl 或其他 setpoint 发布器，不要向实机 MAVROS 转发这些自动化命令。

## 6. 参数为何不同于原 Iris

当前机械质量约 5.8899 kg，加上参考模板 FCU IMU 0.015 kg，总计约 5.9049 kg。
固定部分按各 link 零位转换惯量，再用平行轴定理合并；不只是简单相加惯量对角线。

沿用参考 Iris motorConstant=8.54858e-6 的演示模型，最大转速改为 1800 rad/s，
对应 actuator input_scaling=1700、armed idle=100，四桨静态最大配置推力约 110.79 N，推重比约 1.91。
按这个简化公式估计单桨悬停转速约 1302 rad/s；这只是配置一致性检查，不是实物电机标定或飞控增益验证。
原 Iris 最大 1100 rad/s 的四桨推力不足以支撑当前总重，所以不能只换重机体而完全不改电机范围。

保留旧 Iris 四旋翼映射：0=右前/ccw，1=左后/ccw，2=左前/cw，3=右后/cw。
这依赖旧 Iris mixer/airframe 约定，不应直接套用新版本 PX4 actuator mapping。
俯仰/横滚响应、最大倾角和稳定性需在现有 PX4 环境中实测；不保证默认控制增益能覆盖新惯量。
这版没有暗改固件参数或隐藏质量缩放，也没有声称它已成为实物的动力学数字孪生。

## 7. 重新生成与静态检查

```bash
python3 src/scripts/build_xtdrone_sdf.py --output /tmp/amphibious_flight.sdf
python3 src/scripts/check_xtdrone_model.py
gz sdf -k src/urdf/amphibious_flight.sdf
```

默认使用随包的精简 Iris 飞行模板；也可 `--template /你的iris/iris.sdf`。
生成器严格检查四电机和所需 FCU 插件，不兼容的模板会报错，而不是静默丢掉飞控配置。
`--output` 是生成文件的位置；不会自动更新已安装模型。低于配置推重比门槛会拒绝生成。
需要先检查 /tmp 结果，重新安装时按第 2 节处理旧目录。

`check_xtdrone_model.py` 仅检查 XML 引用、文件存在、质量、正定惯量、四旋翼通道和推力配置；
**通过不等于 Gazebo/SDF 语义验证通过，更不等于已经起飞。**需要在 Linux 继续运行 gz sdf 和真实 SITL。

## 8. 来源与后续

`iris_flight_reference.sdf` 提取自 XTDrone 的
`sitl_config/models/iris_realsense_livox/iris_realsense_livox.sdf`，
基线提交 `68c2bc61e80261fb870680bd2a6252d32e7fc07b`，保留其飞行插件和 FCU IMU。
XTDrone MIT 许可证原文在 `LICENSE.XTDrone`。移除原相机/Livox Avia include 和模板的固定翼备用通道，
不把 Avia 冒充 MID360。机械 STL 和 URDF 来自本项目原文件。

验证顺序：SDF 加载→落地稳定→解锁起飞→悬停→平移→降落。成功后再加独立轮关节与轮控、
GROUND/BRAKE/TAKEOFF/AIR/LAND 状态机，最后合入 D435i/MID360 与 TABV。
本版没有改变已有机械 URDF、旧 SDF 或底盘入口；可随时回到旧版本对照。
