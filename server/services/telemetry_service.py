from server.models.schemas import DeviceTelemetry, ImuSample


class TelemetryService:
    """Cache device reports; never synthesize measurements from requested motion."""

    def __init__(self, settings, clock):
        self.settings, self.clock = settings, clock
        self.clear()

    def clear(self):
        self.report = None
        self.received = None

    def accept(self, report: DeviceTelemetry):
        if self.report and report.telemetry_seq <= self.report.telemetry_seq:
            return False
        self.report = report.model_copy(deep=True)
        self.received = self.clock()
        return True

    def age(self):
        return None if self.received is None else max(0, int((self.clock() - self.received) * 1000))

    def fresh(self, online):
        age = self.age()
        return online and age is not None and age < self.settings.telemetry_timeout_ms

    def imu(self, online):
        if not self.report or not self.fresh(online):
            reason = "TELEMETRY_LOST" if self.report else "NO_SAMPLE"
            return ImuSample().model_dump() | {"ok": False, "reason": reason}
        result = self.report.imu.model_dump()
        elapsed = self.age()
        for key in ("age_ms", "mag_age_ms"):
            if result[key] is not None:
                result[key] += elapsed
        result["valid"] = bool(result["valid"] and result["age_ms"] < self.settings.imu_stale_ms)
        if result["initialized"] is None:
            result["initialized"] = result["connected"]
        if result["has_sample"] is None:
            result["has_sample"] = result["last_update"] is not None
        # Age uses device-relative duration + cache residence on the monotonic
        # backend clock. Device millis is never compared with server timestamps.
        result["reason"] = (
            "STALE" if result["has_sample"] and result["age_ms"] is not None and
                       result["age_ms"] >= self.settings.imu_stale_ms else
            "UNAVAILABLE" if not result["initialized"] and result["read_status"] in ("INITIALIZING", "UNAVAILABLE") else
            "READ_ERROR" if result["read_error"] else
            "UNAVAILABLE" if not result["initialized"] and not result["connected"] else
            "NO_SAMPLE" if not result["has_sample"] else
            "STALE" if result["age_ms"] is None or result["age_ms"] >= self.settings.imu_stale_ms else
            "OK" if result["valid"] else "UNAVAILABLE"
        )
        result["mag_valid"] = bool(result["valid"] and result["mag_valid"] and
                                   result["mag_age_ms"] < self.settings.imu_stale_ms)
        for key in ("ax", "ay", "az", "gx", "gy", "gz"):
            if not result["valid"]:
                result[key] = None
        for key in ("mx", "my", "mz"):
            if not result["mag_valid"]:
                result[key] = None
        return result | {"ok": result["valid"]}

    def motors(self, online):
        fresh = self.fresh(online)
        result = {"ok": fresh, "age_ms": self.age()}
        for wheel in ("FL", "FR", "RL", "RR"):
            sample = getattr(self.report.motors, wheel) if self.report else None
            result[wheel] = {
                "commanded_speed": sample.commanded_speed if fresh else None,
                "applied_pwm": sample.applied_pwm if fresh else None,
                "encoder_valid": bool(fresh and sample.encoder_valid),
                "rpm": sample.rpm if fresh and sample.encoder_valid else None,
            }
        return result
