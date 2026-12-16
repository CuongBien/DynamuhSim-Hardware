"""Pure single-owner policy. No ROS, GPIO or network access on import."""
import math
import secrets
import time
from threading import RLock

ZERO = (0., 0., 0.)


def velocity(values, limits):
    if len(values) != 3 or any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
        raise ValueError('Velocity must contain three finite numbers')
    if any(abs(v) > limit for v, limit in zip(values, limits)):
        raise ValueError('Velocity exceeds limits')
    return tuple(float(v) for v in values)


class Arbiter:
    def __init__(self, enabled=False, limits=(.10, .10, .30), timeout=.20, clock=time.monotonic):
        if not .05 <= timeout <= 1.0 or len(limits) != 3 or any(not math.isfinite(x) or x <= 0 for x in limits):
            raise ValueError('Invalid safety limits')
        self.lock = RLock()
        self.enabled, self.limits, self.timeout, self.clock = enabled, limits, timeout, clock
        self.ready, self.state, self.reason = False, 'OFFLINE', 'Not connected'
        self.lease, self.source, self.sequence = None, None, -1
        self.deadline, self.input_at = 0., None
        self.command = ZERO
        self.auto_authorized = False
        self.generation = 0

    def stop(self, reason='STOP requested'):
        with self.lock:
            self.generation += 1
            self.auto_authorized = False
            self.lease, self.source, self.sequence = None, None, -1
            self.command, self.deadline, self.input_at = ZERO, 0., None
            self.state = 'STOPPED' if self.ready else 'OFFLINE'
            self.reason = reason

    def connectivity(self, ready, conflict=False):
        with self.lock:
            ready = bool(ready and not conflict)
            if ready != self.ready or conflict:
                self.ready = ready
                self.stop('Publisher conflict' if conflict else 'Connection changed; acquire new lease')
            if conflict:
                self.state = 'FAULT'

    def claim(self, source):
        with self.lock:
            if source not in ('manual', 'autonomous'):
                raise ValueError('Invalid source')
            self.stop('Mode changed')
            if not self.enabled or not self.ready:
                raise PermissionError('Control disabled or not ready')
            self.lease, self.source = secrets.token_urlsafe(32), source
            self.state = source.upper()
            self.deadline = self.clock() + self.timeout
            return self.lease

    def _owner(self, token, seq):
        self.output()
        if not self.enabled or not self.ready or not self.lease or not secrets.compare_digest(str(token), self.lease):
            raise PermissionError('Invalid or expired ownership')
        if type(seq) is not int or seq <= self.sequence:
            raise ValueError('Sequence must increase')
        self.sequence = seq

    def heartbeat(self, token, seq):
        with self.lock:
            try:
                self._owner(token, seq)
                self.deadline = self.clock() + self.timeout
            except (ValueError, PermissionError):
                self.stop('Rejected heartbeat')
                raise

    def submit(self, token, seq, values):
        with self.lock:
            try:
                value = velocity(values, self.limits)
                self._owner(token, seq)
                if self.source != 'manual':
                    raise PermissionError('Autonomous owner rejects manual input')
                self.command = value
                self.input_at = None if value == ZERO else self.clock()
                self.deadline = self.clock() + self.timeout
            except (ValueError, PermissionError):
                self.stop('Rejected command')
                raise

    def authorize_autonomous(self, token):
        with self.lock:
            self.output()
            if self.source != 'autonomous' or not self.lease or not secrets.compare_digest(str(token), self.lease):
                raise PermissionError('No autonomous lease')
            self.auto_authorized = True

    def autonomous(self, values):
        with self.lock:
            try:
                finite = velocity(values, (float("inf"),)*3)
                value = tuple(max(-limit,min(limit,v)) for v,limit in zip(finite,self.limits))
            except ValueError:
                self.stop('Invalid Nav2 command')
                return False
            self.output()
            if self.source != 'autonomous' or not self.lease or not self.ready or not self.auto_authorized:
                return False
            self.command, self.input_at = value, self.clock()
            return True

    def output(self):
        with self.lock:
            now = self.clock()
            if self.lease and (now >= self.deadline or (self.input_at is not None and now-self.input_at >= self.timeout)):
                self.stop('Control dead-man expired')
            return self.command if self.enabled and self.ready and self.lease else ZERO

    def status(self):
        with self.lock:
            value = self.output()
            return dict(state=self.state, source=self.source, ready=self.enabled and self.ready,
                        generation=self.generation, velocity=value, reason=self.reason)
