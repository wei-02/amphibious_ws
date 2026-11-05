# 场景切换

## 默认场景只在底层配置

编辑 `src/description/amphibious_description/launch/px4_sitl.launch`：

```xml
<arg name="world" default="$(find amphibious_description)/worlds/ego_swarm.world"/>
<arg name="x" default="-3.0"/>
<arg name="y" default="-2.0"/>
<arg name="z" default="0.5"/>
```

新增地图放入该包的 worlds 目录，修改 world 文件名，并检查出生点不与障碍物碰撞。
bringup 不再维护 scene 预设或地图白名单；其 world/x/y/z 留空时不覆盖底层默认值。
world 使用完整路径（或如上所示的包路径表达式），不是仅写裸文件名。

每个 NX 终端先执行：

```bash
source ~/amphibious_ws/tools/env.sh
roslaunch amphibious_bringup simulation.launch
```

临时覆盖场景和出生点，不改文件：

```bash
roslaunch amphibious_bringup simulation.launch world:=$HOME/amphibious_ws/src/description/amphibious_description/worlds/indoor1.world x:=0 y:=7.5 z:=0.5
```

simulation_maze.launch 保留为固定迷宫快捷入口，不随底层 world 默认值改变。
旧的 scene:=maze / scene:=indoor1 参数已移除。

## 重启要求

不支持运行中热切换。先降落上锁，关闭执行器、定位和旧仿真，再启动新场景。
待模型稳定，重新启动 fastlio_sim.launch rviz:=false 与 ego_flight_sim.launch。
不能沿用旧地图和坐标对齐；起飞仍需要显式调用准备与起飞服务，不自动起飞。
迷宫尚未验证实际仿真飞行及绕障；配置解析不等于飞行验证。
