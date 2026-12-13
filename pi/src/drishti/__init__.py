"""DRISHTI - Rover Perception & Teleoperation Application.

Raspberry Pi 5-based perception system for STARFORGE 2026 Bandwidth-Capped
Teleoperation challenge.

Level 2 Assisted Teleoperation - NOT autonomous navigation.
Human operator retains full control at all times.
"""

__version__ = "0.2.0"
__application__ = "DRISHTI"

from .config import Settings, get_settings

__all__ = ["Settings", "get_settings"]