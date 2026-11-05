import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


root = Path('/home/uav1/amphibious_ws')
source = root / 'vendor/PX4_Firmware/Tools/sitl_gazebo/worlds/ego_swarm.world'
destination = root / 'src/simulation/amphibious_gazebo/worlds/ego_swarm.world'
assert source.read_bytes() == destination.read_bytes(), 'World is not an unchanged copy'
world = ET.parse(destination).getroot().find('world')
spawn = np.array([-3.0, -2.0, 1.0])
distances = []
wall_data = []


def transform(element):
    values = [float(value) for value in element.findtext('pose', '0 0 0 0 0 0').split()]
    assert abs(values[3]) < 1e-5 and abs(values[4]) < 1e-5, 'Unexpected tilted wall'
    cosine, sine = math.cos(values[5]), math.sin(values[5])
    rotation = np.array([[cosine, -sine, 0], [sine, cosine, 0], [0, 0, 1]])
    return np.array(values[:3]), rotation


for model in world.findall('model'):
    if model.get('name') == 'ground_plane':
        continue
    assert model.findtext('static') in ('1', 'true'), 'Obstacle model is not static'
    model_position, model_rotation = transform(model)
    for link in model.findall('link'):
        link_position, link_rotation = transform(link)
        for collision in link.findall('collision'):
            box = collision.find('geometry/box/size')
            assert box is not None, 'Unexpected non-box obstacle'
            collision_position, collision_rotation = transform(collision)
            center = model_position + model_rotation @ (link_position + link_rotation @ collision_position)
            orientation = model_rotation @ link_rotation @ collision_rotation
            size = np.array([float(value) for value in box.text.split()])
            local = orientation.T @ (spawn - center)
            distance = float(np.linalg.norm(np.maximum(abs(local[:2]) - size[:2] / 2, 0)))
            distances.append(distance)
            wall_data.append({'name': link.get('name'), 'center': center.tolist(), 'size': size.tolist(),
                              'spawn_horizontal_clearance_m': distance})
assert min(distances) > 1.0, 'Spawn too close to wall'
report = {'world': str(destination), 'unchanged_copy': True, 'walls': len(distances),
          'spawn_xyz': [-3, -2, 0.5], 'minimum_horizontal_wall_clearance_m': min(distances),
          'geometry_only_not_flight_validation': True, 'wall_geometry': wall_data}
output = root / 'docs/validation/scene-selection'
output.mkdir(parents=True, exist_ok=True)
(output / 'maze-geometry.json').write_text(json.dumps(report, indent=2))
print(json.dumps({key: value for key, value in report.items() if key != 'wall_geometry'}, indent=2))
