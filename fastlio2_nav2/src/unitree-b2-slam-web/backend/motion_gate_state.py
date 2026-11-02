"""Structured C50C gate observations; never infer state from launch success."""
import json
import math
import re
import threading
import time


class MotionGateState:
    def __init__(self, stale_sec=2.5, clock=time.monotonic):
        self.stale_sec = stale_sec
        self.clock = clock
        self.lock = threading.Lock()
        self.state = None
        self.received_at = None

    @staticmethod
    def decode(payload):
        state = json.loads(payload)
        if (not isinstance(state, dict)
                or set(state) != {"instance", "generation", "enabled", "ready"}
                or type(state.get("ready")) is not bool
                or type(state.get("enabled")) is not bool
                or type(state.get("generation")) is not int or state["generation"] < 0
                or not isinstance(state.get("instance"), str)
                or not re.fullmatch("[0-9a-f]{32}", state["instance"])):
            raise ValueError("Invalid C50C motion state")
        return state

    def update(self, payload):
        try:
            state = self.decode(payload)
        except (TypeError, ValueError):
            return False
        now = self.clock()
        with self.lock:
            if (self.state is not None and state["instance"] == self.state["instance"]
                    and state["generation"] < self.state["generation"]):
                return False
            self.state, self.received_at = state, now
        return True

    def observed(self):
        now = self.clock()
        with self.lock:
            if (self.state is None or self.received_at is None
                    or not math.isfinite(now) or now < self.received_at
                    or now - self.received_at > self.stale_sec):
                return None
            return dict(self.state)

    def confirms(self, acknowledgement, requested_after):
        now = self.clock()
        with self.lock:
            return (self.state is not None and self.received_at is not None
                    and math.isfinite(now) and self.received_at <= now
                    and now - self.received_at <= self.stale_sec
                    and self.received_at >= requested_after
                    and all(self.state[k] == acknowledgement[k]
                            for k in ("instance", "generation", "enabled")))
