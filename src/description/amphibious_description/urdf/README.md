# 模型文件说明

- `amphibious.urdf.xacro`：项目主模型和统一装配入口，只在这里组合各模块。
- `components/chassis.xacro`：机体和四个机臂。
- `components/ground_module.xacro`：左右地面机构和四个车轮。
- `sensors/mid360.xacro`：MID360 外形、质量、碰撞体和安装关节。
- `sensors/d435i.xacro`：D435i 外形、光学坐标系和安装关节。
- `gazebo.xacro`：模块化模型在 Gazebo 中使用的材质和车轮接触参数。
- `legacy/amphibious_solidworks.urdf`：原始 SolidWorks 导出文件，仅用于追溯。

MID360 和 D435i 的安装位姿统一读取
`../config/sensor_mounts.yaml`。不要在传感器 Xacro、SDF 和 TF 启动文件中分别修改。

模型查看和仿真入口：

```bash
roslaunch amphibious_description rviz.launch
roslaunch amphibious_description gazebo.launch
roslaunch amphibious_description px4_sitl.launch
```

- `rviz.launch` 展开模块化 Xacro，只做结构和关节检查。
- `gazebo.launch` 生成模块化 Xacro 的 Gazebo 模型，不启动 PX4。
- `px4_sitl.launch` 使用已经验证的 PX4 兼容 SDF，启动 Gazebo、PX4 和 MAVROS。

SSH 中验证 D435i 时，先在已有 NX 桌面会话上指定 `export DISPLAY=:0`；否则 Gazebo
没有可用图形上下文，相机插件不会发布图像和深度点云。MID360 与 MAVROS 不受此限制。

主 Xacro 用于 RViz、结构复用和后续实物配置。当前 PX4 飞行仿真继续使用
`models/amphibious_px4/amphibious_px4.sdf`，因为其中旋翼、MAVLink、IMU、相机和
Livox 插件已经完成飞行验证；后续可逐项迁移这些插件，但不应一次性替换。
