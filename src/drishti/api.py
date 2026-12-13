"""DRISHTI FastAPI application.

Extends the original starter API with the perception system:
  * existing starter routes (/ , /health, /readiness, /ws/telemetry) preserved
  * new perception telemetry + control routes
  * camera preview, map image, WebSocket snapshot stream

The PerceptionManager is constructed here (sensors are NOT started until
POST /api/v1/perception/start is called) so that importing this module never
touches hardware.
"""

from __future__ import annotations

import os
import sys

# Ensure the DRISHTI project root is importable (the `pi` package lives there,
# not under src/). Works whether uvicorn is launched with --app-dir src or not.
_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from pi.api.perception_api import create_app
from pi.services.perception_manager import PerceptionManager

# Construct the manager once at import time. Hardware acquisition stays idle
# until /api/v1/perception/start is invoked.
_manager = PerceptionManager()

app = create_app(manager=_manager)

__all__ = ["app", "_manager"]
