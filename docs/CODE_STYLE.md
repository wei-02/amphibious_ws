# 项目自有启动文件与脚本规范

## 本次范围

当前规范覆盖项目自有 launch、Xacro、YAML 和 Python/C++ 适配代码。
模型与场景统一放在 `amphibious_description`，不再拆分单独的项目仿真模型包。
目录整理不能顺带修改第三方算法、SDF 动力学参数、旋翼、质量、话题、端口或传感器外参数值。

## Launch 排版

- 使用 UTF-8 XML 声明和 4 空格缩进，每个配置元素独立一行。
- 按“参数声明 → 环境/时间 → 场景 → 模型 → PX4 → MAVROS”的顺序分段。
- 节点属性过长时换行对齐；command 和 args 只按命令参数边界换行。
- 注释解释用途、依赖关系、单位和安全边界，不逐行复述配置。
- bringup 保留统一入口职责，具体仿真实现仍在 amphibious_description 中。

## Xacro 组织

- `amphibious.urdf.xacro` 只负责参数、模块 include 和整机装配。
- 机体、地面机构、MID360 和 D435i 分文件维护，模块通过带 `prefix` 的宏复用。
- 传感器安装位姿只从 `config/sensor_mounts.yaml` 读取。
- Gazebo 专用材质和接触参数放在 `urdf/gazebo.xacro`，不混入机械模块。
- PX4 兼容 SDF 是已验证的仿真后端，不作为机械结构的主维护入口。

## 优先阅读顺序

1. src/bringup/amphibious_bringup/launch/simulation.launch：项目级仿真入口。
2. src/description/amphibious_description/launch/px4_sitl.launch：Gazebo、SDF 模型、PX4 与 MAVROS。
3. src/description/amphibious_description/config/sensor_mounts.yaml：传感器安装位置。
4. src/description/amphibious_description/urdf/amphibious.urdf.xacro：模块化整机模型入口。
5. src/bringup/amphibious_bringup/launch/hardware.launch：默认关闭的实物驱动入口。
6. src/bringup/amphibious_bringup/launch/fastlio_sim.launch：独立定位入口，不默认运行。

相机内部 TF 与安装坐标的区别写在 sensor_frames.py 中；资源动态解析流程写在 render_model.py 中；PX4 进程替换与信号传递说明写在 px4_sitl.py 中。

## 修改边界与检查

格式调整后至少执行 Xacro 展开、`roslaunch --files`、相关包编译和工作空间检查。
修改 SDF、传感器插件、质量惯量或控制参数时，还必须执行 PX4/MAVROS、雷达、相机和底盘回归。
历史验证结果保存在 `docs/validation/`，只能说明当时版本，不能替代当前修改后的验证。

后续若修改 namespace、端口、传感器坐标或算法输入，属于功能变更，应单独说明并重新验证，不与格式整理混在一起。
