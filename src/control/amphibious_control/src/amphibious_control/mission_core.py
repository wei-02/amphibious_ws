import math


def validate_segments(document, allow_air=False):
    if not isinstance(document, dict) or document.get('frame') != 'camera_init':
        raise ValueError('Mission frame must be camera_init')
    segments = document.get('segments')
    if not isinstance(segments, list) or not 1 <= len(segments) <= 50:
        raise ValueError('Mission requires 1..50 segments')
    airborne, result = False, []
    for source in segments:
        if not isinstance(source, dict):
            raise ValueError('Segment must be a mapping')
        kind = source.get('type')
        if kind not in ('ground', 'takeoff', 'air', 'land'):
            raise ValueError('Unknown segment type')
        if kind != 'ground' and not allow_air:
            raise ValueError('Air segments require explicit enable_air_segments:=true')
        if kind == 'ground' and airborne or kind in ('air', 'land') and not airborne or kind == 'takeoff' and airborne:
            raise ValueError('Invalid ground/air transition order')
        target = source.get('target')
        if kind in ('ground', 'air'):
            count = 2 if kind == 'ground' else 3
            if not isinstance(target, list) or len(target) != count or any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) for value in target):
                raise ValueError('Invalid segment target')
            if any(abs(value) > 8.0 for value in target[:2]) or kind == 'air' and not 0.3 <= target[2] <= 2.5:
                raise ValueError('Target exceeds initial demo envelope')
        timeout = source.get('timeout', 120.0)
        if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or not 5 <= timeout <= 300:
            raise ValueError('Segment timeout must be 5..300 wall seconds')
        result.append(dict(type=kind, target=target, timeout=float(timeout)))
        if kind == 'takeoff':
            airborne = True
        elif kind == 'land':
            if len(result) < 2 or result[-2]['type'] != 'air':
                raise ValueError('Land must follow an explicit air destination')
            airborne = False
    if result[0]['type'] != 'ground' or airborne:
        raise ValueError('Mission must start with ground and end on ground')
    return result


class SegmentRunner:
    def __init__(self, segments):
        self.segments = segments
        self.state, self.index, self.reason = 'IDLE', -1, 'Explicit start required'
        self.started = None
        self.token = 0

    @property
    def current(self):
        return self.segments[self.index] if self.state == 'RUNNING' else None

    def start(self, now):
        if self.state == 'RUNNING':
            raise ValueError('Mission already running')
        self.state, self.index = 'RUNNING', 0
        self.started = now
        self.token += 1
        self.reason = 'Executing segment'

    def advance(self, now, token):
        if self.state != 'RUNNING' or token != self.token:
            return False
        self.index += 1
        self.token += 1
        self.started = now
        if self.index == len(self.segments):
            self.state, self.reason = 'SUCCEEDED', 'All segments confirmed'
        return True

    def check_timeout(self, now):
        if self.current and now - self.started > self.current['timeout']:
            self.fail('Segment wall-time timeout; explicit restart required')

    def fail(self, reason):
        self.state, self.reason = 'FAULT', reason
        self.token += 1
