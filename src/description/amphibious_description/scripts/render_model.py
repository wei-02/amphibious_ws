#!/usr/bin/env python3
import argparse
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import rospkg
import yaml


def main():
    # 启动时只向标准输出写完整 SDF，供 roslaunch 加载为模型参数。
    parser = argparse.ArgumentParser()
    parser.add_argument('--mounts', type=Path, required=True)
    parser.add_argument('--tcp-port', type=int, default=4560)
    parser.add_argument('--ground-config', type=Path)
    arguments = parser.parse_args()

    # 基于已飞通的 SDF 处理资源路径，不从机械 URDF 重新生成动力学模型。
    packages = rospkg.RosPack()
    model_file = (
        Path(packages.get_path('amphibious_description'))
        / 'models/amphibious_px4/amphibious_px4.sdf'
    )
    model_tree = ET.parse(model_file)
    model = model_tree.getroot().find('model')

    # 与 sensor_frames.py 使用同一份安装配置，保证模型与 TF 一致。
    mounts = yaml.safe_load(arguments.mounts.read_text())
    for setting, name in [('mid360', 'mid360_link'), ('d435i', 'camera_link')]:
        values = mounts[setting]['xyz'] + mounts[setting]['rpy']
        model.find("link[@name='%s']/pose" % name).text = ' '.join(
            str(value) for value in values
        )

    # 动态查找本空间插件与扫描 CSV，避免绑定旧工作空间的绝对路径。
    for plugin in model.findall('.//plugin'):
        filename = plugin.get('filename')
        if filename and filename.startswith('/'):
            plugin.set('filename', Path(filename).name)
        pattern = plugin.find('csv_file_name')
        if pattern is not None:
            pattern.text = str(
                Path(packages.get_path('livox_laser_simulation'))
                / 'scan_mode/mid360.csv'
            )
        if plugin.get('name') == 'mavlink_interface':
            plugin.find('mavlink_tcp_port').text = str(arguments.tcp_port)

    # 网格只保留在 description 包中；Gazebo 读取解析后的 file URI。
    mesh_root = Path(packages.get_path('amphibious_description')) / 'meshes'
    for uri in model.findall('.//mesh/uri'):
        if uri.text.startswith((
            'package://amphibious_description/meshes/',
            'model://amphibious_description/meshes/',
        )):
            mesh = mesh_root / uri.text.split('/meshes/', 1)[1]
            if not mesh.is_file():
                raise FileNotFoundError(mesh)
            uri.text = mesh.as_uri()

    if arguments.ground_config:
        configure_ground(model, yaml.safe_load(arguments.ground_config.read_text()))

    sys.stdout.write(ET.tostring(model_tree.getroot(), encoding='unicode'))



def configure_ground(model, config):
    for name in ('left_joint', 'right_joint'):
        joint = model.find("joint[@name='%s']" % name)
        joint.set('type', 'fixed')
        joint.remove(joint.find('axis'))
    radius = float(config['wheel_radius'])
    width = float(config['wheel_width'])
    if not 0.005 < radius < 0.5 or not 0.005 < width < 0.5:
        raise ValueError('Invalid wheel dimensions')
    names = ('front_left', 'back_left', 'front_right', 'back_right')
    for name in names:
        joint = model.find("joint[@name='%s_wheel_joint']" % name)
        limit = joint.find('axis/limit')
        for key, value in (('effort', config['wheel_torque']), ('velocity', 50.0)):
            element = limit.find(key)
            if element is None:
                element = ET.SubElement(limit, key)
            element.text = str(value)
        collision = model.find("link[@name='%s_wheel_link']/collision" % name)
        collision.find('pose').text = '0 0 0 1.5707963267948966 0 0'
        geometry = collision.find('geometry')
        geometry.clear()
        cylinder = ET.SubElement(geometry, 'cylinder')
        ET.SubElement(cylinder, 'radius').text = str(radius)
        ET.SubElement(cylinder, 'length').text = str(width)
        surface = collision.find('surface')
        if surface is None:
            surface = ET.SubElement(collision, 'surface')
        friction = surface.find('friction')
        if friction is None:
            friction = ET.SubElement(surface, 'friction')
        ode = friction.find('ode')
        if ode is None:
            ode = ET.SubElement(friction, 'ode')
        for key in ('mu', 'mu2'):
            element = ode.find(key)
            if element is None:
                element = ET.SubElement(ode, key)
            element.text = str(config['friction'])
    plugin = ET.SubElement(model, 'plugin', name='amphibious_ground_drive', filename='libamphibious_ground_drive.so')
    settings = {
        'frontLeftJoint': 'front_left_wheel_joint', 'backLeftJoint': 'back_left_wheel_joint',
        'frontRightJoint': 'front_right_wheel_joint', 'backRightJoint': 'back_right_wheel_joint',
        'wheelRadius': radius, 'wheelSeparation': config['wheel_separation'],
        'wheelTorque': config['wheel_torque'], 'commandTimeout': config['command_timeout'],
        'parkingWhenDisabled': str(bool(config.get('parking_when_disabled', False))).lower(),
        'parkingBrakeTorque': config.get('parking_brake_torque', 0.1),
        'landingBrakeTorque': config.get('landing_brake_torque', 0.1),
        'turnLateralFriction': config.get('turn_lateral_friction', config['friction']),
        'maxLinear': config['max_linear'], 'maxAngular': config['max_angular'],
    }
    for key, value in settings.items():
        ET.SubElement(plugin, key).text = str(value)


if __name__ == '__main__':
    main()
