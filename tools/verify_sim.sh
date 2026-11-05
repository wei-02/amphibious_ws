#!/usr/bin/env bash
set -euo pipefail
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$workspace/tools/env.sh"
export ROS_MASTER_URI=http://localhost:11321
export GAZEBO_MASTER_URI=http://localhost:11355
export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}"
python3 - <<'PY'
import socket
for port in (11321, 11355, 4560, 24540):
    kind = socket.SOCK_DGRAM if port == 24540 else socket.SOCK_STREAM
    with socket.socket(socket.AF_INET, kind) as probe:
        probe.bind(('0.0.0.0', port))
PY
roslaunch amphibious_bringup simulation.launch gui:=false > "$workspace/logs/sim-verification.log" 2>&1 &
launch_pid=$!
cleanup() {
    kill -INT "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" || true
}
trap cleanup EXIT
for attempt in $(seq 1 90); do
    kill -0 "$launch_pid"
    if rostopic list 2>/dev/null | grep -q '^/iris_0/livox/lidar$'; then
        break
    fi
    sleep 2
done
rosrun amphibious_bringup check_sensors.py --timeout 60 > "$workspace/logs/sensor-verification.json"
python3 "$workspace/tools/check_workspace.py" > "$workspace/logs/package-verification.json"
python3 - <<'PY' > "$workspace/logs/runtime-path-verification.json"
import json
import os
from pathlib import Path

report = {}
for process in Path('/proc').glob('[0-9]*'):
    try:
        name = (process / 'comm').read_text().strip()
        if name not in ('gzserver', 'px4'):
            continue
        environment = (process / 'environ').read_bytes().split(b'\0')
        if b'ROS_MASTER_URI=http://localhost:11321' not in environment:
            continue
        mappings = (process / 'maps').read_text()
    except (OSError, PermissionError):
        continue
    paths = sorted({line.split()[-1] for line in mappings.splitlines() if '/home/uav1/' in line})
    forbidden = [path for path in paths if '/home/uav1/amphibious_ws/' not in path]
    if forbidden:
        raise RuntimeError('External home runtime libraries: ' + repr(forbidden))
    report[name] = {'pid': int(process.name), 'workspace_libraries': paths}
if set(report) != {'gzserver', 'px4'}:
    raise RuntimeError('Missing simulation processes: ' + repr(report))
print(json.dumps(report, indent=2))
PY
printf 'Read-only simulation validation passed. No arming or takeoff was requested.\n'
