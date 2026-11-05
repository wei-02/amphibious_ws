import math
from collections import deque


class GroundGate:
    def __init__(self, max_linear=0.3, max_angular=0.5, acceleration=0.5,
                 angular_acceleration=1.0, command_timeout=0.3):
        values = (max_linear, max_angular, acceleration, angular_acceleration, command_timeout)
        if not all(math.isfinite(value) and value > 0 for value in values):
            raise ValueError('Ground limits must be finite and positive')
        self.max_linear, self.max_angular, self.acceleration, self.angular_acceleration, self.timeout = values
        self.command = None
        self.enabled = False
        self.granted_at = float('inf')
        self.previous_time = None
        self.previous_stamp = None
        self.output = (0.0, 0.0)

    def receive(self, now, stamp, linear, angular):
        if not all(math.isfinite(value) for value in (now, stamp, linear, angular)):
            self.command = None
            return False
        self.command = (now, stamp, linear, angular)
        return True

    def step(self, now, stamp, allowed):
        delta = 0.0 if self.previous_time is None else min(max(now - self.previous_time, 0.0), 0.1)
        clock_reset = self.previous_stamp is not None and stamp < self.previous_stamp
        self.previous_time, self.previous_stamp = now, stamp
        if not allowed or clock_reset:
            self.enabled = False
            self.command = None
            self.output = (0.0, 0.0)
            return self.output
        if not self.enabled:
            self.enabled = True
            self.granted_at = now
            self.command = None
        if self.command is None:
            self.output = (0.0, 0.0)
            return self.output
        received, issued, linear, angular = self.command
        if received <= self.granted_at or not 0 <= now - received <= self.timeout or not 0 <= stamp - issued <= self.timeout:
            self.command = None
            self.output = (0.0, 0.0)
            return self.output
        target = (max(-self.max_linear, min(self.max_linear, linear)),
                  max(-self.max_angular, min(self.max_angular, angular)))
        self.output = tuple(previous + max(-limit * delta, min(limit * delta, desired - previous))
                            for previous, desired, limit in zip(self.output, target,
                                                                (self.acceleration, self.angular_acceleration)))
        return self.output


class ModeMachine:
    def __init__(self, flight_available=True, stationary_duration=1.0,
                 stopping_timeout=10.0, takeoff_timeout=45.0, landing_timeout=90.0):
        limits = (stationary_duration, stopping_timeout, takeoff_timeout, landing_timeout)
        if not all(math.isfinite(value) and value > 0 for value in limits):
            raise ValueError('Mode timeouts must be finite and positive')
        self.flight_available = flight_available
        self.stationary_duration, self.stopping_timeout, self.takeoff_timeout, self.landing_timeout = limits
        self.state = 'INITIALIZING'
        self.reason = 'Waiting for fresh disarmed, landed, stationary feedback'
        self.started = 0.0
        self.stationary_since = None

    @property
    def ground_allowed(self):
        return self.state in ('GROUND_IDLE', 'GROUND_DRIVING')

    @property
    def takeoff_allowed(self):
        return self.state in ('TAKING_OFF', 'AIRBORNE', 'LANDING')

    def transition(self, state, reason, now):
        self.state, self.reason, self.started = state, reason, now
        self.stationary_since = None

    def fault(self, reason, now):
        self.transition('FAULT', reason, now)

    def request_takeoff(self, now):
        if not self.flight_available or not self.ground_allowed:
            return False, 'Takeoff requires ground mode and an available flight executor'
        self.transition('STOPPING', 'Ground authority withdrawn; waiting for confirmed stop', now)
        return True, self.reason

    def request_land(self, now):
        if not self.flight_available or self.state not in ('AIRBORNE', 'FAULT'):
            return False, 'Land requires airborne mode or explicit fault recovery'
        self.transition('LANDING', 'Explicit landing request; ground remains disabled', now)
        return True, self.reason

    def reset_ground(self, observation, now):
        if not (observation['fresh'] and observation['grounded'] and not observation['armed']
                and observation['stationary'] and observation['flight'] in ('IDLE', 'LANDED', 'RELEASED')):
            return False, 'Reset requires fresh stationary, disarmed ground feedback and released flight control'
        self.transition('INITIALIZING', 'Explicit ground reset; new movement command required', now)
        return True, self.reason

    def stopped_long_enough(self, observation, now):
        if not observation['stationary']:
            self.stationary_since = None
            return False
        clock = observation.get('motion_time', now)
        if self.stationary_since is None or clock < self.stationary_since:
            self.stationary_since = clock
        duration = max(self.stationary_duration, 2.2) if self.state == 'STOPPING' and 'motion_time' in observation else self.stationary_duration
        return clock - self.stationary_since >= duration

    def tick(self, observation, now):
        if not observation['fresh']:
            self.stationary_since = None
            if self.state not in ('INITIALIZING', 'FAULT'):
                self.fault('Feedback stale, invalid, disconnected, or simulation clock stopped', now)
            return None
        on_ground = observation['grounded'] and not observation['armed']
        flight = observation['flight']
        if self.state == 'INITIALIZING':
            if observation['armed']:
                self.fault('Manager started while armed; explicit landing or inspection required', now)
            elif on_ground and flight in ('IDLE', 'LANDED', 'RELEASED') and self.stopped_long_enough(observation, now):
                self.transition('GROUND_IDLE', 'Ground control ready; waiting for a new command', now)
            elif not on_ground or flight not in ('IDLE', 'LANDED', 'RELEASED'):
                self.stationary_since = None
        elif self.ground_allowed:
            if not on_ground or flight not in ('IDLE', 'LANDED', 'RELEASED'):
                self.fault('Ground authority revoked: FCU or flight executor is not released', now)
            else:
                self.state = 'GROUND_IDLE' if observation['stationary'] else 'GROUND_DRIVING'
        elif self.state == 'STOPPING':
            if not on_ground or flight not in ('IDLE', 'LANDED'):
                self.fault('Vehicle or executor not ready for takeoff', now)
            elif now - self.started > self.stopping_timeout:
                self.fault('Stopping timed out; takeoff refused; ' + observation.get('stationary_detail', 'stationarity feedback not sustained'), now)
            elif self.stopped_long_enough(observation, now):
                self.transition('TAKING_OFF', 'Stop confirmed; requesting flight executor', now)
                return 'takeoff'
        elif self.state == 'TAKING_OFF':
            if flight in ('FAULT', 'RELEASED'):
                self.fault('Flight executor failed during takeoff', now)
            elif now - self.started > self.takeoff_timeout:
                self.fault('Takeoff timed out', now)
            elif flight in ('HOLD', 'TRACKING') and observation['armed']:
                self.transition('AIRBORNE', 'Flight executor owns control', now)
        elif self.state == 'AIRBORNE':
            if flight in ('FAULT', 'RELEASED') or not observation['armed']:
                self.fault('Airborne control lost; ground remains inhibited', now)
            elif flight == 'LANDING':
                self.transition('LANDING', 'Flight executor reports landing', now)
            elif flight not in ('HOLD', 'TRACKING'):
                self.fault('Unexpected airborne executor state; ground remains inhibited', now)
        elif self.state == 'LANDING':
            if now - self.started > self.landing_timeout:
                self.fault('Landing timed out; ground remains inhibited', now)
            elif flight in ('FAULT', 'RELEASED') and now - self.started > 2.0:
                self.fault('Landing executor failed; inspect FCU before reset', now)
            elif on_ground and flight == 'LANDED' and self.stopped_long_enough(observation, now):
                self.transition('GROUND_IDLE', 'Landed and disarmed; new ground command required', now)
            elif not on_ground or flight != 'LANDED':
                self.stationary_since = None
        return None


class StationarityWindow:
    def __init__(self, duration=0.5, max_linear=0.03, max_angular=0.1):
        values = (duration, max_linear, max_angular)
        if not all(math.isfinite(value) and value > 0 for value in values):
            raise ValueError('Stationarity limits must be finite and positive')
        self.duration, self.max_linear, self.max_angular = values
        self.samples = deque(maxlen=200)

    def update(self, stamp, linear, angular):
        values = (stamp,) + tuple(linear) + tuple(angular)
        if len(linear) != 3 or len(angular) != 3 or not all(math.isfinite(value) for value in values):
            self.samples.clear()
            return
        if self.samples and (stamp < self.samples[-1][0] or stamp - self.samples[-1][0] > self.duration):
            self.samples.clear()
        if self.samples and stamp == self.samples[-1][0]:
            return
        linear_squared = sum(value * value for value in linear)
        angular_squared = sum(value * value for value in angular)
        self.samples.append((stamp, linear_squared, angular_squared))
        while len(self.samples) > 2 and stamp - self.samples[1][0] >= self.duration:
            self.samples.popleft()

    def stationary(self):
        if len(self.samples) < 3 or self.samples[-1][0] - self.samples[0][0] < self.duration:
            return False
        if self.samples[-1][1] >= (5 * self.max_linear) ** 2 or self.samples[-1][2] >= (5 * self.max_angular) ** 2:
            return False
        duration = self.samples[-1][0] - self.samples[0][0]
        linear_energy = angular_energy = 0.0
        for previous, current in zip(self.samples, list(self.samples)[1:]):
            delta = current[0] - previous[0]
            linear_energy += 0.5 * (previous[1] + current[1]) * delta
            angular_energy += 0.5 * (previous[2] + current[2]) * delta
        return linear_energy / duration < self.max_linear ** 2 and angular_energy / duration < self.max_angular ** 2

    def describe(self):
        if len(self.samples) < 2:
            return 'waiting for ground velocity window'
        duration = self.samples[-1][0] - self.samples[0][0]
        if duration <= 0:
            return 'waiting for advancing ground timestamps'
        linear_energy = angular_energy = 0.0
        for previous, current in zip(self.samples, list(self.samples)[1:]):
            delta = current[0] - previous[0]
            linear_energy += 0.5 * (previous[1] + current[1]) * delta
            angular_energy += 0.5 * (previous[2] + current[2]) * delta
        return 'velocity window=%.2fs, linear RMS=%.4fm/s (limit %.3f), angular RMS=%.4frad/s (limit %.3f)' % (
            duration, math.sqrt(linear_energy / duration), self.max_linear,
            math.sqrt(angular_energy / duration), self.max_angular)
