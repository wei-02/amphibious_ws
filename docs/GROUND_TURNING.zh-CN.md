# 地面转向响应调整（2026-11-02）

## 原因与修改边界

地面控制器已经输出角速度指令，但四轮差速转向受到横向接触摩擦阻碍。
调整前，在 Gazebo 中持续发送 ±0.4 rad/s，实际稳态转速约 ±0.011 rad/s，
约 4 秒仿真时间只转动 2 度，因此仅提高导航角速度上限不能解决本次问题。

本次只调整 Gazebo 轮胎接触模型，不修改 FAST-LIO、规划算法、实机底盘协议或飞控参数。
没有直接设置模型位姿、直接施加机体偏航力矩，也没有提高轮电机扭矩。

## 涉及文件

- `src/description/amphibious_description/src/ground_drive.cpp`：有地面驱动权限、轮胎接地且存在转向指令时，沿轮轴方向降低横向摩擦；停止转向、命令超时、权限失效、离地或降落制动时恢复原参数。
- `src/description/amphibious_description/scripts/render_model.py`：将底盘配置中的 `turn_lateral_friction` 写入生成模型的地面插件参数 `turnLateralFriction`。不启用地面插件时不改变纯飞行模型。
- `src/description/amphibious_description/config/chassis.yaml`：新增 `turn_lateral_friction: 0.12`。
- `src/control/amphibious_control/tests/ground_turn_sitl.py`：真实 Gazebo/PX4 地面转向与停车回归，不解锁旋翼。

以上路径均相对于 `/home/uav1/amphibious_ws`。

轮胎碰撞体局部 Z 轴对应轮轴，因此该方向使用转向横向摩擦系数；另一方向保留原系数。
原始摩擦系数 0.8、轮电机扭矩 0.2 Nm、降落制动扭矩 0.1 Nm、底盘速度上限保持不变。
降低摩擦只在转向期间生效，避免永久降低停车和降落时的抗侧滑能力。

## 实测

相同场景、相同 ±0.4 rad/s 指令，每个转向段约 4 秒仿真时间：

| 配置 | 左转稳态中位数 | 右转稳态中位数 | 单段转角 |
| --- | --- | --- | --- |
| 原摩擦 0.8 | 0.0107 rad/s | -0.0108 rad/s | 约 2.0° |
| 转向横向摩擦 0.12 | 0.2819 rad/s | -0.2841 rad/s | 约 59° |

稳态实际转速约提高 26 倍；这不是承诺所有地形均达到该转速。
秒数为仿真时间，NX 实时率低于 1 时，墙钟时间会更长。

后续带命令超时的重复测试：左转 0.2825 rad/s、右转 -0.2848 rad/s，
停止发布手动命令后转向辅助撤销；左右停车与最终停车均通过检查。
0.1 m/s 直行 2 秒仿真时间，实际位移约 0.191 m，且直行期间辅助关闭。

回归范围：

- 地面控制与导航现有 74 个单元测试通过。
- FAST-LIO + 地面导航 + 分段任务的 Gazebo/PX4 两段短任务通过，实际位移约 0.283 m。
- 未重新验证完整起飞—飞行—降落；原降落制动参数和授权条件未改变。
- 未在真实底盘上验证；此摩擦配置只作用于 Gazebo，实机转向仍需独立标定。

原始日志位于工作空间的 `logs/`：

- `ground_turn_20261102_213632`：原摩擦对照。
- `ground_turn_20261102_213711`：调整后对照。
- `ground_turn_20261102_213900`：含命令超时、停车和直行的重复测试。
- `ground_navigation_20261102_213803`：两段自主地面任务。

## 使用与调参

关闭旧仿真后重新启动，旧的 gzserver 不会自动加载新插件：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup hybrid_navigation_sim.launch known_start_radius:=0.9
```

`known_start_radius` 沿用现有启动方式，只有确认起点周围为安全平地时才应设置为 0.9。
使用 RViz 发送目标点的方式不变。
可观察 `/ground/turn_assist_active`；有授权且接地转向时为 true，停车后应恢复 false。

需要回退时将 `chassis.yaml` 中 `turn_lateral_friction` 改为 `0.8` 后重启仿真。
本次源文件备份：`backups/ground_turn_20261102_213346`。

独立转向测试（会启动自己的无界面仿真，请先关闭现有仿真；禁止实机运行）：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
python3 /home/uav1/amphibious_ws/src/control/amphibious_control/tests/ground_turn_sitl.py --execute-sitl --lateral-friction 0.12
```
