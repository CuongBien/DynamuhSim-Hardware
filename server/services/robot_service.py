import logging
import math
from threading import RLock
from uuid import uuid4

from fastapi import HTTPException
from server.models.schemas import Command, Direction, MoveRequest
from server.services.telemetry_service import TelemetryService

log = logging.getLogger("SAFETY")


class RobotService:
    def __init__(self, settings, clock):
        self.settings, self.clock = settings, clock
        self.lock = RLock()
        self.started = clock()
        self.server_id, self.epoch = uuid4(), uuid4()
        self.device_session = None
        self.last_poll = None
        self.last_seen = None
        self.was_online = False
        self.seq = 0
        self.direction, self.speed = Direction.STOP, 0
        self.deadline = clock()
        self.hold_id, self.client_seq = None, 0
        self.reason = "Waiting for device"
        self.telemetry = TelemetryService(settings, clock)

    def _online(self):
        return self.last_seen is not None and (self.clock() - self.last_seen) * 1000 < self.settings.device_timeout_ms

    def _poll_fresh(self):
        return self.last_poll is not None and (self.clock() - self.last_poll) * 1000 < self.settings.command_poll_timeout_ms

    def _stop(self, reason):
        self.seq += 1
        self.epoch = uuid4()
        self.direction, self.speed = Direction.STOP, 0
        self.hold_id, self.client_seq = None, 0
        self.deadline = self.clock()
        self.reason = reason
        log.warning("[SAFETY][WARN] %s", reason)

    def _sync(self):
        if self.was_online and not self._online():
            self.was_online = False
            self._stop("Device heartbeat timeout")
        if self.direction != Direction.STOP and not self._poll_fresh():
            self._stop("Command polling timeout")
        if self.direction != Direction.STOP and self.clock() >= self.deadline:
            self._stop("Browser command expired")

    def _command(self):
        remaining = max(0, math.floor((self.deadline - self.clock()) * 1000))
        if self.direction != Direction.STOP and remaining == 0:
            self._stop("Command lease exhausted")
        return Command(server_id=self.server_id, seq=self.seq, control_epoch=self.epoch,
                       direction=self.direction, speed=self.speed,
                       valid_for_ms=remaining if self.direction != Direction.STOP else 0).model_dump(mode="json")

    def stop(self, reason="Browser STOP"):
        with self.lock:
            self._stop(reason)
            return self._command()

    def move(self, move: MoveRequest):
        with self.lock:
            self._sync()
            if move.direction == Direction.STOP:
                return self.stop()
            if not self._online() or not self._poll_fresh():
                raise HTTPException(503, "ESP32 command channel unavailable")
            if move.control_epoch != self.epoch:
                raise HTTPException(409, "Control epoch changed: release and press again")
            if self.hold_id is not None and move.hold_id != self.hold_id:
                raise HTTPException(409, "Another hold owns control; STOP is always available")
            if move.client_seq <= self.client_seq:
                raise HTTPException(409, "Duplicate or out-of-order heartbeat")
            self.hold_id, self.client_seq = move.hold_id, move.client_seq
            self.seq += 1
            self.direction, self.speed = move.direction, move.speed
            self.deadline = self.clock() + self.settings.command_ttl_ms / 1000
            self.reason = None
            return self._command()

    def poll(self, session, require_stop=False):
        with self.lock:
            self._sync()
            if session != self.device_session:
                self.device_session = session
                self.telemetry.clear()
                self._stop("New device session; motion cleared")
            elif require_stop:
                # HTTP/Wi-Fi recovery keeps the boot identity and telemetry cache,
                # but must revoke the old browser hold before accepting movement.
                self._stop("Device recovery; motion cleared")
            self.last_poll = self.last_seen = self.clock()
            self.was_online = True
            return self._command()

    def receive(self, report):
        with self.lock:
            self._sync()
            if report.device_session != self.device_session:
                raise HTTPException(409, "Poll with a fresh device session before telemetry")
            if not self.telemetry.accept(report):
                raise HTTPException(409, "Duplicate or out-of-order telemetry")
            self.last_seen, self.was_online = self.clock(), True
            return {"ok": True}

    def snapshot(self):
        with self.lock:
            self._sync()
            command = self._command() # May retire a lease shorter than one millisecond.
            online = self._online()
            fresh = self.telemetry.fresh(online)
            # Retain explicitly aged metadata through a transient telemetry gap.
            # IMU/PWM readings still use their independent, shorter freshness limits.
            report = self.telemetry.report if online else None
            imu = self.telemetry.imu(online)
            return {
                "status": {"ok": True, "device_online": online, "imu_ok": imu["ok"],
                           "control_epoch": str(self.epoch), "server_id": str(self.server_id),
                           "state": report.state if report and fresh else "UNKNOWN",
                           "ip": report.ip if report else None,
                           "device_uptime_ms": report.uptime_ms if report else None,
                           "uptime_ms": int((self.clock() - self.started) * 1000),
                           "error": report.error if report and report.error else self.reason,
                           "stop_reason": report.stop_reason if report and fresh else None,
                           "telemetry_age_ms": self.telemetry.age(),
                           "telemetry_fresh": fresh,
                           "last_seen_age_ms": None if self.last_seen is None else int((self.clock() - self.last_seen) * 1000),
                           "last_poll_age_ms": None if self.last_poll is None else int((self.clock() - self.last_poll) * 1000),
                           "requested_command": command},
                "imu": imu, "motors": self.telemetry.motors(online),
            }
