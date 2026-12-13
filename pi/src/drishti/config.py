"""DRISHTI Configuration - Pydantic Settings.

Loads configuration from .env file and environment variables.
Priority: environment variables > .env file > defaults.

All settings are configurable via environment variables prefixed with DRISHTI_.
"""

from __future__ import annotations

from pydantic import Field
from pydantic_settings import BaseSettings, SettingsConfigDict


class SafetySettings(BaseSettings):
    """Safety-critical configuration."""

    deadman_required: bool = Field(
        default=True,
        description="Deadman switch required for motor commands",
    )
    estop_pin: int = Field(default=4, description="GPIO pin for E-stop")
    sos_pin: int = Field(default=2, description="GPIO pin for SOS")
    command_timeout_ms: int = Field(default=300, description="Command timeout ms")


class SensorSettings(BaseSettings):
    """Sensor configuration."""

    # LiDAR
    lidar_device: str = Field(
        default="/dev/ttyUSB0",
        description="LiDAR serial device path",
    )
    lidar_baud: int = Field(default=115200, description="LiDAR baud rate")
    lidar_mock: bool = Field(default=False, description="Use simulated LiDAR data")

    # Camera
    camera_device: str = Field(default="/dev/video0", description="V4L2 device path")
    camera_width: int = Field(default=640, description="Camera width")
    camera_height: int = Field(default=480, description="Camera height")
    camera_fps: int = Field(default=30, description="Camera FPS")
    camera_mock: bool = Field(default=False, description="Use simulated camera data")

    # ESP32
    esp32_device: str = Field(
        default="/dev/serial/by-id/usb-Espressif_ESP32_XXXXXXXX",
        description="ESP32 serial device path",
    )
    esp32_baud: int = Field(default=115200, description="ESP32 baud rate")
    esp32_mock: bool = Field(default=False, description="Use simulated ESP32")


class NetworkSettings(BaseSettings):
    """Network and bandwidth configuration."""

    bandwidth_cap_bps: int = Field(
        default=0,
        description="Bandwidth cap in bits per second (0 = measurement-only)",
    )
    bandwidth_burst_bps: int = Field(default=0, description="Burst allowance in bps")
    radio_interface: str = Field(default="", description="Constrained radio interface")
    serial_interface: str = Field(default="", description="Internal serial interface")

    # Camera preview
    camera_preview_enabled: bool = Field(default=False, description="Enable camera preview")
    camera_preview_width: int = Field(default=320, description="Preview width")
    camera_preview_height: int = Field(default=480, description="Preview height")
    camera_preview_quality: int = Field(default=40, description="JPEG quality")
    camera_preview_max_fps: float = Field(default=5.0, description="Max preview FPS")


class TelemetrySettings(BaseSettings):
    """Telemetry reporting rates in Hz."""

    lidar_hz: float = Field(default=10.0, description="LiDAR sector publish rate")
    obstacle_hz: float = Field(default=5.0, description="Obstacle cluster publish rate")
    detection_hz: float = Field(default=5.0, description="Object detection publish rate")
    imu_hz: float = Field(default=10.0, description="IMU publish rate")
    gnss_hz: float = Field(default=1.0, description="GNSS publish rate")
    health_hz: float = Field(default=1.0, description="Health publish rate")
    map_hz: float = Field(default=0.5, description="Map summary publish rate")


class CommandSettings(BaseSettings):
    """Drive command configuration."""

    rate_hz: float = Field(default=10.0, description="Command publish rate")
    watchdog_timeout_s: float = Field(default=1.0, description="Watchdog timeout seconds")
    ttl_s: float = Field(default=0.5, description="Command TTL seconds")


class MappingSettings(BaseSettings):
    """Occupancy grid mapping configuration."""

    resolution_m: float = Field(default=0.05, description="Grid resolution in metres")
    width_m: float = Field(default=10.0, description="Map width in metres")
    height_m: float = Field(default=10.0, description="Map height in metres")
    map_dir: str = Field(default="data/maps", description="Map save directory")


class Ros2Settings(BaseSettings):
    """ROS 2 configuration (optional)."""

    enabled: bool = Field(default=False, description="Enable ROS 2 bridge")
    domain_id: int = Field(default=0, description="ROS 2 domain ID")


class Settings(BaseSettings):
    """Top-level settings aggregating all configuration groups."""

    model_config = SettingsConfigDict(
        env_file=".env",
        env_file_encoding="utf-8",
        env_prefix="DRISHTI_",
        case_sensitive=False,
        extra="ignore",
    )

    env: str = Field(default="development", description="Environment name")
    log_level: str = Field(default="INFO", description="Logging level")
    host: str = Field(default="0.0.0.0", description="Bind host")
    port: int = Field(default=8000, description="Bind port")
    workers: int = Field(default=1, description="Number of workers")

    safety: SafetySettings = Field(default_factory=SafetySettings)
    sensor: SensorSettings = Field(default_factory=SensorSettings)
    network: NetworkSettings = Field(default_factory=NetworkSettings)
    telemetry: TelemetrySettings = Field(default_factory=TelemetrySettings)
    command: CommandSettings = Field(default_factory=CommandSettings)
    mapping: MappingSettings = Field(default_factory=MappingSettings)
    ros2: Ros2Settings = Field(default_factory=Ros2Settings)


_settings: Settings | None = None


def get_settings() -> Settings:
    """Get cached settings instance (singleton)."""
    global _settings
    if _settings is None:
        _settings = Settings()
    return _settings


def reset_settings() -> None:
    """Reset settings (primarily for testing)."""
    global _settings
    _settings = None


__all__ = ["Settings", "get_settings", "reset_settings"]