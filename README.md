# amphibious_ws

This workspace merges the existing drone and ground-vehicle stacks with a manual mode switch.

Source layout:

- `src/utils`, `src/uav_simulator`, `src/realflight_modules`: shared packages from `/home/pc/vehicle_ws`.
- `src/vins_to_mavros`: drone VINS bridge package from `/home/pc/REAL_DRONE_400`.
- `src/active_planner`: mode-dependent symlink.
  - `ground` -> `/home/pc/vehicle_ws/src/ego-planner-for-ground-robot/planner`
  - `drone` -> `/home/pc/REAL_DRONE_400/src/planner`

Manual commands:

```bash
/home/pc/amphibious_ws/shfiles/amphibious.sh status
/home/pc/amphibious_ws/shfiles/amphibious.sh switch ground
/home/pc/amphibious_ws/shfiles/amphibious.sh switch drone
/home/pc/amphibious_ws/shfiles/amphibious.sh build
```

Run examples:

```bash
/home/pc/amphibious_ws/shfiles/amphibious.sh ground sensor
/home/pc/amphibious_ws/shfiles/amphibious.sh ground mapping
/home/pc/amphibious_ws/shfiles/amphibious.sh ground run_ctrl
/home/pc/amphibious_ws/shfiles/amphibious.sh ground planner
/home/pc/amphibious_ws/shfiles/amphibious.sh ground rviz
/home/pc/amphibious_ws/shfiles/amphibious.sh ground takeoff
/home/pc/amphibious_ws/shfiles/amphibious.sh ground land

/home/pc/amphibious_ws/shfiles/amphibious.sh drone sensor
/home/pc/amphibious_ws/shfiles/amphibious.sh drone mapping
/home/pc/amphibious_ws/shfiles/amphibious.sh drone run_ctrl
/home/pc/amphibious_ws/shfiles/amphibious.sh drone planner
/home/pc/amphibious_ws/shfiles/amphibious.sh drone rviz
/home/pc/amphibious_ws/shfiles/amphibious.sh drone takeoff
/home/pc/amphibious_ws/shfiles/amphibious.sh drone land
```

Because the drone and ground planner stacks reuse the same ROS package names, both planner source trees cannot be active in one catkin source space at the same time. `switch_mode.sh` changes only `src/active_planner`; `amphibious.sh build <mode>` cleans the active planner build artifacts before rebuilding so stale objects from the other mode are not reused. If you switch modes without rebuilding, runtime commands fall back to the matching original workspace instead of using a mismatched `amphibious_ws/devel`.
