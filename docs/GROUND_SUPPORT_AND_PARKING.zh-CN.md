# 驻车、地面支撑与三维障碍地图

此文取代 TABV_PLANNING.zh-CN.md 与 HYBRID_ARENA.zh-CN.md 中旧的“只有障碍地图，未接地面支撑”描述。
本次不接自动驾驶、起飞和降落执行器；旧的独立地面导航入口也没有自动接入这层支撑约束；也没有用真值替换 FAST-LIO 或强行固定机器人位姿。

## 启动和观察

关闭原仿真后重新启动，旧 Gazebo 不会自动加载新插件：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup tabv_planning_sim.launch
```

另开终端：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
rostopic echo /ground/parking_brake_active
rostopic echo /tabv/status
```

保持未解锁、底盘未使能且车轮着地时，parking_brake_active 应为 true。
RViz 的 Ground support 图层：白色=观测支持，黑色=观测地形不适合当前平地模型，灰色=未知。
Observed ground elevation 为采样高程；FAST-LIO source cloud 保留原始三维点云；绿色仍为通过预览检查的优化轨迹。

## 驻车逻辑

`src/description/amphibious_description/src/ground_drive.cpp` 在满足全部条件时给轮关节有限的零速保持力矩：

- 仿真配置 parking_when_disabled=true。
- 轮子有地面接触，底盘驱动未使能。
- MAVROS 连接、未解锁，飞控状态墙钟年龄小于2秒。

底盘使能、解锁、离地、飞控状态过期或仿真复位都会释放驻车。
起飞时不固定模型，也不靠 SetWorldPose/SetLinearVel 制造静止。
原落地制动、转向摩擦辅助与驱动控制逻辑保留。
配置位于 `src/description/amphibious_description/config/chassis.yaml`，parking_brake_torque 默认0.1Nm。

## 两类地图共用输入，不把三维点云提前压平

```text
FAST-LIO /Odometry + /cloud_registered
            |
      同坐标系与输入健康检查
            |
      保留含地面、低于地面回波的点云
            +-------------------------------+
            |                               |
     原三维障碍体素                  地面高程/支撑二维多层表达
     /tabv/cloud                    /tabv/ground_support
            |                       /tabv/ground_elevation
            +---------------+---------------+
                            |
                  TABV混合搜索与优化后采样检查
```

地面状态：0=支持，100=不支持，-1=未知；未知不能作为地面通行证据。
每个0.2m栅格至少需要两个不同空间体素的低处回波，单点或同一点重复不能认证地面。
检查地面高度偏差、栅格内高差、低于基准地面的回波；没有返回的格子保持未知，不凭空补地板。
碰到有坑底回波的深坑标为地面不支持；看不到坑底时保持未知，两者都禁止地面直穿。
支撑证据保留5秒，超时或时钟回退清除；输入中断时清空可用支撑和轨迹。

地面通行检查考虑0.3m半径的保守足迹，与相交的栅格必须全部支持。
该半径由 tabv_planner.launch 的 ground_support_radius 同时传给输入适配器和C++规划器。
搜索额外留0.15m地面支撑余量，给样条平滑留空间；优化后仍重新检查，失败不发布绿色轨迹。
接入的是拟合平地 z≈0 的地空混合规划，不是任意斜坡/楼梯上的曲面地面规划。
搜索靠近目标但连接失败时，不再把这个未接通的局部段当成已经到达目标。

三维碰撞检查依旧有效；地面支撑条件只约束接近地面的状态，不把沟壑变成挡住所有飞行高度的墙。
目前空中未知空间仍没有完整射线可见性认证，不能把预览结果当成可直接执行的安全轨迹。
优化后0.02秒采样检查不是整机连续扫掠体碰撞证明，也没有认证模式标签与优化轨迹的时间对应。

## 参数和当前传感器盲区

- `config/sim/ground_support.yaml`：支撑分辨率、证据寿命、最少点数、高度/落差/粗糙度阈值。
- `config/sim/tabv.yaml`：启用地面支撑、搜索余量和目标连接要求，原三维地图参数仍在此。
- `launch/tabv_planner.launch`：坐标基准floor_z和足迹半径。
- `scripts/tabv_preview.py`：在地面过滤之前分流，附加输入异常保护。
- `ground_support.py`：高程与支撑证据提取。
- `tabv_plan_env/src/sdf_map.cpp`：C++支撑栅格接收、时效检查和足迹查询。
- `tabv_path_searching/src/kinodynamic_astar.cpp`：地面支撑进入运动原语和目标连接检查。

MID360当前水平安装、向下视场有限，近处尤其车底可能没有地面回波；本轮完整仿真中确实存在起点支撑证据不足。
因此现在可能看到 WAIT_GROUND_SUPPORT，而不是之前直接穿过无点区域的路线。
不能为恢复绿色轨迹就把未知填成可走，也不要把最少点数降为零。
后续需要融合向下覆盖更好的深度相机/补盲传感器，或经验证的实际轮地接触证据。
本轮未接D435i点云到支撑层，也没有把Gazebo世界地图当作感知输入填充地面。

## 状态与定位异常

- WAIT_INPUT：点云/里程计不新鲜或被健康检查拒绝。
- WAIT_GROUND_SUPPORT：起点附近缺少足迹范围内的地面支撑。
- TARGET_GROUND_UNSUPPORTED：地面终点缺少支撑或地形不支持。
- NO_PATH：搜索失败，或优化结果未通过碰撞/支撑采样检查。
- PLAN_READY：本次输出轨迹通过当前预览级检查；不代表具备实机执行认证。

状态JSON增加 input_fault、base_support_available、ground_supported_cells、ground_blocked_cells、ground_unknown_cells。
未解锁且有新鲜轮地接触反馈时，LIO底盘参考高度偏差超过0.2m，拒绝输入并清除旧轨迹。
高度超出当前[-0.06,2.2]m规划范围、无效姿态或超范围位置也拒绝；不通过夹紧高度掩盖漂移。
这些是故障保护，不是FAST-LIO漂移算法修复；只靠此保护也无法发现所有水平漂移。

## 已进行的驻车验证

- C++独立策略测试覆盖正常驻车、禁用、离地、驱动、解锁、状态缺失/超时/非有限值。
- 隔离Gazebo物理测试：15秒最大平面位移约0.00188m，驱动/解锁/反馈超时均释放驻车。
- 两次完整Gazebo+PX4+FAST-LIO静止观测：每次45秒，最大平面位移分别约0.00595m、0.00515m，驻车反馈保持，未解锁。
- 两次LIO高度范围分别约-0.00083~0.05067m、-0.00099~0.19689m；结果有波动，定位漂移尚未修复，接近保护阈值，不是稳定定位认证。
- 地面支撑与原适配核心共21项Python单元测试通过。

验证详情在 `docs/validation/parking_physics.json` 和 `docs/validation/static_support_sim.json`。
测试使用独立ROS master，结束清理自己的进程；没有实机测试或自动跨沟执行。


## 最终规划与回归验证

- 16个相关catkin包编译成功；原控制核心89项测试仍通过；适配与支撑核心21项测试通过。
- 独立ROS合成点云测试：地面、升空目标、矮墙飞越、高程落差沟壑、完全未知地面、起点封堵、异常高度输入，共7种情况通过。
- 沟壑测试输出5个地面、14个空中原生搜索样本，末段回到地面；优化轨迹端点接近目标，没有地面样本穿过扩大的沟壑区域。
- 完全未知和封堵地面拒绝规划；输入超时清除旧轨迹；人为注入“未解锁着地却抬高0.5m”的里程计被拒绝。
- 新规划节点未发布驱动/飞控执行话题；没有在Gazebo中执行飞越、起飞或降落。
- 最新完整仿真终点支撑不足，状态为TARGET_GROUND_UNSUPPORTED，没有输出轨迹。这是真实传感器观测不足，不能用合成测试替代这个限制。

运行回归：

```bash
source /home/uav1/amphibious_ws/tools/env.sh
cd /home/uav1/amphibious_ws
python3 -m unittest discover -s src/planning/amphibious_tabv/tests -p 'test_*.py' -v
python3 -m unittest discover -s src/control/amphibious_control/tests
python3 src/planning/amphibious_tabv/tests/check_planner_ros.py --scenario trench
python3 src/planning/amphibious_tabv/tests/check_planner_ros.py --scenario unknown
python3 src/planning/amphibious_tabv/tests/check_planner_ros.py --scenario bad_odom
```

check_parking_sim.py使用独立master、去掉传感器/PX4插件，仅测轮地接触与驻车释放逻辑，飞控状态为测试注入。
check_static_sim.py启动完整Gazebo+PX4+FAST-LIO，读取真实仿真反馈，不替换定位估计。
结果见docs/validation/tabv_support_*.json；构建日志为logs/support_parking_build.log。
本轮改动快照存于backups/support_parking_20261103_102535；反复迭代文件的快照可能是中间版本，不是完整工作空间备份。
