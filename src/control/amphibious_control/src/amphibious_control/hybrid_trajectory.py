import math


GROUND = 0
AIR = 1


def _point(value):
    if len(value) != 3:
        raise ValueError('Hybrid trajectory points must contain x, y, z')
    result = tuple(float(component) for component in value)
    if not all(math.isfinite(component) for component in result):
        raise ValueError('Hybrid trajectory contains a non-finite point')
    return result


def _runs(points, modes):
    result = []
    start = 0
    for index in range(1, len(modes) + 1):
        if index < len(modes) and modes[index] == modes[start]:
            continue
        distance = sum(math.dist(points[item - 1], points[item]) for item in range(start + 1, index))
        result.append(dict(mode=modes[start], start=start, end=index - 1,
                           samples=index - start, distance=distance))
        start = index
    return result


def stabilize_modes(points, modes, minimum_samples=3, minimum_distance=0.2):
    points = [_point(value) for value in points]
    modes = [int(value) for value in modes]
    if len(points) != len(modes) or not points:
        raise ValueError('Hybrid trajectory points and modes must be non-empty and equal length')
    if any(value not in (GROUND, AIR) for value in modes):
        raise ValueError('Hybrid trajectory modes must be 0 (ground) or 1 (air)')
    if minimum_samples < 1 or not math.isfinite(minimum_distance) or minimum_distance < 0:
        raise ValueError('Invalid hybrid mode stabilization thresholds')
    stabilized = list(modes)
    while True:
        runs = _runs(points, stabilized)
        replacement = None
        for index, run in enumerate(runs[1:-1], 1):
            if (runs[index - 1]['mode'] == runs[index + 1]['mode']
                    and (run['samples'] < minimum_samples or run['distance'] < minimum_distance)):
                replacement = (run, runs[index - 1]['mode'])
                break
        if replacement is None:
            return points, stabilized
        run, mode = replacement
        stabilized[run['start']:run['end'] + 1] = [mode] * run['samples']


def analyze_hybrid_plan(points, modes, minimum_samples=3, minimum_distance=0.2,
                        maximum_ground_height=0.18, minimum_air_peak=0.45,
                        require_ground_goal=True):
    points, modes = stabilize_modes(points, modes, minimum_samples, minimum_distance)
    if modes[0] != GROUND:
        raise ValueError('Hybrid execution must start in ground mode')
    if require_ground_goal and modes[-1] != GROUND:
        raise ValueError('Ground goal requires the hybrid plan to end in ground mode')
    if not math.isfinite(maximum_ground_height) or maximum_ground_height <= 0:
        raise ValueError('Invalid maximum ground height')
    if not math.isfinite(minimum_air_peak) or minimum_air_peak <= maximum_ground_height:
        raise ValueError('Invalid minimum air peak')
    for point, mode in zip(points, modes):
        if mode == GROUND and abs(point[2]) > maximum_ground_height:
            raise ValueError('Ground-mode sample exceeds the ground height limit')
    runs = _runs(points, modes)
    for run in runs:
        if run['mode'] == AIR and max(points[index][2] for index in range(run['start'], run['end'] + 1)) < minimum_air_peak:
            raise ValueError('Air-mode run never reaches the minimum flight height')
    transitions = []
    for previous, current in zip(runs, runs[1:]):
        index = current['start']
        transitions.append(dict(index=index, from_mode=previous['mode'], to_mode=current['mode'],
                                point=list(points[index])))
    return dict(points=[list(point) for point in points], modes=modes, runs=runs, transitions=transitions,
                ground_samples=modes.count(GROUND), air_samples=modes.count(AIR))
