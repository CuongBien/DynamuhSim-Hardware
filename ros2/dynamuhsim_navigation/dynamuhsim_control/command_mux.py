"""Prioritized command multiplexer unifying Website, Teleop, and Nav2 inputs.

No direct motor publishing exists here; output feeds the single CommandOwner.
"""

from dataclasses import dataclass
import math
import time

from .arbiter import ZERO


@dataclass
class SourceState:
    priority: int
    timeout_s: float
    velocity: tuple = ZERO
    updated_at: float = -1e9
    explicit_zero: bool = True


class CommandMultiplexer:
    """Arbitrate velocity requests strictly by source priority and freshness."""

    def __init__(self, clock=time.monotonic, web_timeout_s=0.35, teleop_timeout_s=0.45,
                 nav_timeout_s=0.50, release_hold_s=0.25):
        if min(web_timeout_s, teleop_timeout_s, nav_timeout_s) <= 0.0 or release_hold_s < 0.0:
            raise ValueError("Invalid multiplexer timeouts")
        self.clock = clock
        self.release_hold_s = release_hold_s
        self.sources = {
            "website": SourceState(priority=3, timeout_s=web_timeout_s),
            "teleop": SourceState(priority=2, timeout_s=teleop_timeout_s),
            "nav2": SourceState(priority=1, timeout_s=nav_timeout_s),
        }
        self._active = None
        self._hold_until = -1e9
        self._hold_priority = 0

    def submit(self, source, velocity, has_unsupported_axes=False):
        if source not in self.sources:
            raise ValueError(f"Unknown command source: {source}")
        now = self.clock()
        entry = self.sources[source]
        valid = (
            not has_unsupported_axes
            and len(velocity) == 3
            and all(type(v) in (int, float) and math.isfinite(v) for v in velocity)
        )
        if not valid:
            entry.velocity = ZERO
            entry.updated_at = now
            entry.explicit_zero = True
            if self._active == source:
                self._hold_until = max(self._hold_until, now + self.release_hold_s)
                self._hold_priority = max(self._hold_priority, entry.priority)
            return False
        vel = tuple(float(v) for v in velocity)
        is_zero = vel == ZERO
        if is_zero and not entry.explicit_zero and self._active == source and entry.priority > 1:
            self._hold_until = max(self._hold_until, now + self.release_hold_s)
            self._hold_priority = max(self._hold_priority, entry.priority)
        elif not is_zero and entry.priority >= self._hold_priority:
            self._hold_until = -1e9
            self._hold_priority = 0
        entry.velocity = vel
        entry.updated_at = now
        entry.explicit_zero = is_zero
        return True

    def clear(self, source=None):
        if source is None:
            for entry in self.sources.values():
                entry.velocity = ZERO
                entry.updated_at = -1e9
                entry.explicit_zero = True
            self._active = None
            self._hold_until = -1e9
            self._hold_priority = 0
            return
        entry = self.sources[source]
        entry.velocity = ZERO
        entry.updated_at = -1e9
        entry.explicit_zero = True
        if self._active == source:
            self._active = None

    def output(self):
        now = self.clock()
        # Pick highest-priority fresh non-zero source; hold zero briefly after higher-priority release.
        candidates = []
        for name, entry in self.sources.items():
            fresh = (now - entry.updated_at) <= entry.timeout_s
            if fresh and not entry.explicit_zero:
                candidates.append((entry.priority, name, entry.velocity))
            elif not fresh:
                entry.velocity = ZERO
                entry.explicit_zero = True
        if not candidates:
            self._active = None
            if now >= self._hold_until:
                self._hold_priority = 0
            return "idle", ZERO
        candidates.sort(reverse=True)
        top_priority, top_name, top_vel = candidates[0]
        if top_priority < self._hold_priority and now < self._hold_until:
            self._active = "hold"
            return "hold", ZERO
        self._hold_priority = 0
        self._active = top_name
        return top_name, top_vel
