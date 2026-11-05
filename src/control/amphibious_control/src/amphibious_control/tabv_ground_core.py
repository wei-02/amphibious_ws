import math


def validate_ground_path(points):
    if len(points) < 2 or len(points) > 10000:
        raise ValueError('Invalid ground path size')
    for point in points:
        if len(point) != 3 or not all(math.isfinite(value) for value in point) or abs(point[2]) > .04:
            raise ValueError('Non-finite or non-ground trajectory')
    if any(math.dist(first, second) > .2 for first, second in zip(points, points[1:])):
        raise ValueError('Discontinuous ground trajectory')
    return [tuple(point[:2]) for point in points]


def follow_ground_path(position, yaw, path, clear, max_linear=.2, max_angular=.5):
    if not path or not all(math.isfinite(value) for value in (*position, yaw)):
        raise ValueError('Invalid ground tracking state')
    nearest = min(range(len(path)), key=lambda index: math.dist(position, path[index]))
    if math.dist(position, path[nearest]) > .35:
        raise ValueError('Ground cross-track error exceeds 0.35 m')
    target = path[nearest]
    for candidate in path[nearest:]:
        if not clear(position, candidate):
            break
        target = candidate
        if math.dist(position, candidate) >= .3:
            break
    if not clear(position, target) or math.dist(position, target) < .025:
        return 0.0, 0.0
    angle = math.atan2(target[1] - position[1], target[0] - position[0]) - yaw
    angle = math.atan2(math.sin(angle), math.cos(angle))
    angular = max(-max_angular, min(max_angular, 2.0 * angle))
    linear = min(max_linear, .7 * math.dist(position, path[-1])) * max(0.0, math.cos(angle)) if abs(angle) < .4 else 0.0
    return linear, angular


def ground_plan_usable(planner, path_age):
    if not math.isfinite(path_age) or path_age < 0 or path_age > 2.0:
        return False
    return (planner.get('input_ready', False) and planner.get('trajectory_fresh', False)
            and planner.get('planner_state') in ('PLAN_READY', 'NO_PATH'))
