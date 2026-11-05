import math

from amphibious_control.mission_core import validate_segments


def validate_tabv_mission(document, takeoff_height):
    if not isinstance(document, dict) or document.get('frame') != 'tabv_map':
        raise ValueError('Fixed TABV mission requires tabv_map')
    if not math.isfinite(takeoff_height) or not .85 <= takeoff_height <= 1.8:
        raise ValueError('Takeoff height must be within 0.85..1.8 m')
    if document.get('takeoff_height') != takeoff_height:
        raise ValueError('Mission and flight takeoff heights must agree')
    segments = validate_segments(dict(frame='camera_init', segments=document.get('segments')), True)
    if [segment['type'] for segment in segments] != ['ground', 'takeoff', 'air', 'land', 'ground']:
        raise ValueError('Expected ground, takeoff, air, land, ground')
    for segment in segments:
        if segment['target'] is not None and any(abs(value) > 6.3 for value in segment['target'][:2]):
            raise ValueError('Fixed demo target outside certified arena envelope')
    if abs(segments[2]['target'][2] - takeoff_height) > .01:
        raise ValueError('First demo crosses at the explicit takeoff height')
    return segments


def transition_complete(kind, on_ground, stationary, hybrid, flight, ground_done=False, air_near=False, flight_ready=False):
    if kind == 'ground':
        return ground_done and on_ground and stationary and hybrid == 'GROUND_IDLE'
    if kind == 'takeoff':
        return not on_ground and hybrid == 'AIRBORNE' and flight == 'HOLD' and flight_ready
    if kind == 'air':
        return not on_ground and hybrid == 'AIRBORNE' and flight in ('HOLD', 'TRACKING') and flight_ready and air_near
    if kind == 'land':
        return on_ground and stationary and hybrid == 'GROUND_IDLE' and flight == 'LANDED'
    raise ValueError('Unknown segment')


def stationary_pose_window(history, now):
    recent = [(stamp, point) for stamp, point in history if 0 <= now - stamp <= 2.7]
    if len(recent) < 20 or now - recent[-1][0] > .2 or recent[-1][0] - recent[0][0] < 2.5:
        return False
    if any(not math.isfinite(value) for stamp, point in recent for value in (stamp, *point)):
        return False
    return all(math.dist(point, recent[-1][1]) < .1 for stamp, point in recent)


def air_replan_retry_available(planner, flight_status, since_goal, retries):
    return (flight_status.startswith('HOLD: TABV planning unavailable:')
            and planner.get('input_ready', False) and planner.get('trajectory_fresh', False)
            and planner.get('planner_state') == 'PLAN_READY'
            and math.isfinite(since_goal) and since_goal >= 2.0 and 0 <= retries < 3)


def shared_sim_pose_close(truth_position, local_position, truth_quaternion, local_quaternion):
    values = [*truth_position, *local_position, *truth_quaternion, *local_quaternion]
    if any(not math.isfinite(value) for value in values) or math.dist(truth_position, local_position) > .12:
        return False
    truth_norm = math.sqrt(sum(value * value for value in truth_quaternion))
    local_norm = math.sqrt(sum(value * value for value in local_quaternion))
    if not .9 < truth_norm < 1.1 or not .9 < local_norm < 1.1:
        return False
    dot = abs(sum(first * second for first, second in zip(truth_quaternion, local_quaternion)) / (truth_norm * local_norm))
    return dot >= math.cos(math.radians(5) / 2)
