import os
from dataclasses import dataclass
from ipaddress import ip_address, ip_network


@dataclass(frozen=True)
class Settings:
    device_token: str
    command_ttl_ms: int = 300
    device_timeout_ms: int = 2000  # UI liveness, not permission to move.
    command_poll_timeout_ms: int = 500
    telemetry_timeout_ms: int = 500
    imu_stale_ms: int = 300
    trusted_networks: tuple[str, ...] = (
        "127.0.0.0/8", "::1/128", "10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "fc00::/7"
    )

    def __post_init__(self):
        if len(self.device_token) < 32:
            raise ValueError("Set DYNAMUHSIM_DEVICE_TOKEN to a random token of at least 32 characters")
        if not 100 <= self.command_ttl_ms <= 400:
            raise ValueError("Command TTL must be 100..400 ms")
        if not 500 <= self.device_timeout_ms <= 10000:
            raise ValueError("Device liveness timeout must be 500..10000 ms")
        if not 100 <= self.command_poll_timeout_ms <= 500:
            raise ValueError("Command polling timeout must be 100..500 ms")
        if not 100 <= self.telemetry_timeout_ms <= 1000:
            raise ValueError("Telemetry timeout must be 100..1000 ms")
        for network in self.trusted_networks:
            ip_network(network)

    @classmethod
    def from_env(cls):
        options = {}
        if value := os.environ.get("DYNAMUHSIM_TRUSTED_NETWORKS"):
            options["trusted_networks"] = tuple(part.strip() for part in value.split(","))
        return cls(device_token=os.environ.get("DYNAMUHSIM_DEVICE_TOKEN", ""), **options)

    def trusts(self, host: str) -> bool:
        try:
            address = ip_address(host)
            return any(address in ip_network(network) for network in self.trusted_networks)
        except ValueError:
            return False
