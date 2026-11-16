from enum import Enum
from typing import Annotated, Literal
from uuid import UUID

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, StrictBool, model_validator

Percent = Annotated[int, Field(strict=True, ge=0, le=100)]
Counter = Annotated[int, Field(strict=True, ge=0)]
Sequence = Annotated[int, Field(strict=True, ge=1)]
Pwm = Annotated[int, Field(strict=True, ge=-255, le=255)]


class Schema(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class Direction(str, Enum):
    FORWARD = "FORWARD"
    BACKWARD = "BACKWARD"
    STRAFE_LEFT = "STRAFE_LEFT"
    STRAFE_RIGHT = "STRAFE_RIGHT"
    ROTATE_LEFT = "ROTATE_LEFT"
    ROTATE_RIGHT = "ROTATE_RIGHT"
    STOP = "STOP"


class MoveRequest(Schema):
    direction: Direction
    speed: Percent
    control_epoch: UUID
    hold_id: UUID
    client_seq: Sequence

    @model_validator(mode="after")
    def stop_has_zero_speed(self):
        if self.direction == Direction.STOP and self.speed != 0:
            raise ValueError("STOP requires speed=0")
        return self


class Command(Schema):
    server_id: UUID
    seq: Counter
    control_epoch: UUID
    direction: Direction
    speed: Percent
    valid_for_ms: Annotated[int, Field(ge=0, le=400)]


class ImuSample(Schema):
    connected: StrictBool = False
    # Optional metadata accepts old firmware reports without changing their schema.
    initialized: StrictBool | None = None
    has_sample: StrictBool | None = None
    sample_seq: Counter = 0
    read_error: StrictBool = False
    read_status: Literal["UNKNOWN", "INITIALIZING", "UNAVAILABLE", "WAITING_SAMPLE",
                         "OK", "NO_NEW_DATA", "I2C_ERROR", "INVALID_SAMPLE",
                         "NO_SAMPLE_TIMEOUT", "BUS_ERROR_TIMEOUT"] = "UNKNOWN"
    reason: Literal["OK", "NO_SAMPLE", "STALE", "READ_ERROR", "UNAVAILABLE",
                    "TELEMETRY_LOST"] = "NO_SAMPLE"
    valid: StrictBool = False
    last_update: Annotated[int, Field(strict=True, ge=0, le=4294967295)] | None = None
    age_ms: Counter | None = None
    ax: FiniteFloat | None = None
    ay: FiniteFloat | None = None
    az: FiniteFloat | None = None
    gx: FiniteFloat | None = None
    gy: FiniteFloat | None = None
    gz: FiniteFloat | None = None
    mag_valid: StrictBool = False
    mag_age_ms: Counter | None = None
    mx: FiniteFloat | None = None
    my: FiniteFloat | None = None
    mz: FiniteFloat | None = None

    @model_validator(mode="after")
    def check_validity(self):
        if self.valid and (not self.connected or self.initialized is False or self.has_sample is False or
                           self.last_update is None or self.age_ms is None or
                           any(getattr(self, key) is None for key in ("ax", "ay", "az", "gx", "gy", "gz"))):
            raise ValueError("Valid IMU requires connected, timestamp, age and six real axes")
        if self.mag_valid and (not self.valid or self.mag_age_ms is None or
                               any(getattr(self, key) is None for key in ("mx", "my", "mz"))):
            raise ValueError("Valid magnetometer requires age and three real axes")
        return self


class MotorSample(Schema):
    commanded_speed: Pwm
    applied_pwm: Pwm | None = None
    encoder_valid: StrictBool = False
    rpm: FiniteFloat | None = None

    @model_validator(mode="after")
    def valid_encoder_has_rpm(self):
        if self.encoder_valid and self.rpm is None:
            raise ValueError("Valid encoder requires measured RPM")
        return self


class MotorsSample(Schema):
    FL: MotorSample
    FR: MotorSample
    RL: MotorSample
    RR: MotorSample


class DeviceTelemetry(Schema):
    device_session: UUID
    telemetry_seq: Sequence
    uptime_ms: Annotated[int, Field(strict=True, ge=0, le=4294967295)]
    ip: Annotated[str, Field(max_length=45)] | None = None
    state: Annotated[str, Field(pattern="^(IDLE|MOVING|STOPPED|ERROR)$")]
    error: Annotated[str, Field(max_length=256)] | None = None
    stop_reason: Annotated[str, Field(max_length=256)] | None = None
    imu: ImuSample
    motors: MotorsSample


class ImuResponse(ImuSample):
    ok: StrictBool


class MotorReading(Schema):
    commanded_speed: Pwm | None
    applied_pwm: Pwm | None = None
    encoder_valid: StrictBool
    rpm: FiniteFloat | None


class MotorsResponse(Schema):
    ok: StrictBool
    age_ms: Counter | None
    FL: MotorReading
    FR: MotorReading
    RL: MotorReading
    RR: MotorReading


class StatusResponse(Schema):
    ok: StrictBool
    device_online: StrictBool
    imu_ok: StrictBool
    control_epoch: UUID
    server_id: UUID
    state: Literal["UNKNOWN", "IDLE", "MOVING", "STOPPED", "ERROR"]
    ip: str | None
    device_uptime_ms: Counter | None
    uptime_ms: Counter
    error: str | None
    stop_reason: str | None = None
    telemetry_age_ms: Counter | None
    telemetry_fresh: StrictBool
    last_seen_age_ms: Counter | None
    last_poll_age_ms: Counter | None
    requested_command: Command


class TelemetryFrame(Schema):
    status: StatusResponse
    imu: ImuResponse
    motors: MotorsResponse


class HealthResponse(Schema):
    ok: StrictBool
    service: str
    version: str
    phase: Literal[3]
    firmware_link_implemented: StrictBool
    uptime_ms: Counter
    error: str | None


class Acknowledgement(Schema):
    ok: StrictBool
