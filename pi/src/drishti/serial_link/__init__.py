"""DRISHTI Serial Link Module.

ESP32 serial communication - mock and real implementations.
All commands go through the SafetySupervisor before reaching motors.
"""

from .mock_serial import MockSerialLink
from .real_serial import RealSerialLink

__all__ = ["MockSerialLink", "RealSerialLink"]