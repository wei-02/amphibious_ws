#!/usr/bin/env python3
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from catkin_pkg.packages import find_packages


def main():
    workspace = Path(__file__).resolve().parents[1]
    packages = find_packages(str(workspace / 'src'))
    resolved = {}
    required = (
        'amphibious_description', 'amphibious_bringup', 'amphibious_control',
        'livox_laser_simulation', 'livox_ros_driver2', 'realsense2_camera',
        'fast_lio', 'vins', 'ego_planner', 'gazebo_ros',
    )
    for name in required:
        location = Path(subprocess.check_output(
            ['rospack', 'find', name], text=True
        ).strip()).resolve()
        if workspace / 'src' not in location.parents:
            raise RuntimeError('Package outside workspace: %s = %s' % (name, location))
        resolved[name] = str(location)

    for package_path in packages:
        root = workspace / 'src' / package_path
        for launch in root.glob('launch/*.launch'):
            ET.parse(launch)

    description = workspace / 'src/description/amphibious_description'
    model = subprocess.check_output([
        'xacro', str(description / 'urdf/amphibious.urdf.xacro'),
        'use_gazebo:=false',
    ], text=True)
    tree = ET.fromstring(model)
    links = {link.get('name') for link in tree.findall('link')}
    required_links = {
        'base_link', 'mid360_link', 'camera_link',
        'front_left_wheel_link', 'front_right_wheel_link',
        'back_left_wheel_link', 'back_right_wheel_link',
    }
    missing_links = required_links - links
    if missing_links:
        raise RuntimeError('Missing Xacro links: %s' % sorted(missing_links))
    for mesh in tree.findall('.//mesh'):
        filename = mesh.get('filename', '')
        prefix = 'package://amphibious_description/'
        if filename.startswith(prefix):
            assert (description / filename.split(prefix, 1)[1]).is_file(), filename

    print(json.dumps({
        'package_count': len(packages),
        'model_links': len(links),
        'resolved': resolved,
    }, indent=2))


if __name__ == '__main__':
    main()
