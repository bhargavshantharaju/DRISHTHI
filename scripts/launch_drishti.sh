#!/usr/bin/env bash
# =============================================================================
# DRISHTI - Full Perception System Launch Script
#
# Launches the complete perception system in a tmux session with 7 panes:
#   1. API Server (FastAPI backend on port 8000)
#   2. LiDAR Driver (YDLIDAR X2 acquisition)
#   3. Camera Driver (USB webcam capture)
#   4. Object Detection (MobileNet SSD)
#   5. Mapping (ICP occupancy grid)
#   6. Sensor Fusion (Camera-LiDAR association)
#   7. Dashboard (WebSocket client)
#
# Usage:
#   ./scripts/launch_drishti.sh [attach|detach|kill]
#
# Default: attach to the tmux session.
# =============================================================================

set -euo pipefail

DRISHTI_DIR="${DRISHTI_DIR:-$HOME/DRISHTI}"
SESSION_NAME="drishti"
VENV_ACTIVATE="$DRISHTI_DIR/.venv/bin/activate"

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

log_info()  { echo -e "${GREEN}[INFO]${NC}  $*"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC}  $*"; }
log_error() { echo -e "${RED}[ERROR]${NC} $*"; }

# Check if tmux is available
if ! command -v tmux &> /dev/null; then
    log_error "tmux is not installed. Install it with: sudo apt install tmux"
    exit 1
fi

# Check if venv exists
if [[ ! -f "$VENV_ACTIVATE" ]]; then
    log_error "Virtual environment not found at $VENV_ACTIVATE"
    log_info "Run: python3 -m venv $DRISHTI_DIR/.venv && source $VENV_ACTIVATE && pip install -r $DRISHTI_DIR/requirements.txt"
    exit 1
fi

# Check if session already exists
session_exists() {
    tmux has-session -t "$SESSION_NAME" 2>/dev/null
}

start_session() {
    if session_exists; then
        log_warn "Session '$SESSION_NAME' already exists. Use 'attach' to connect or 'kill' to stop."
        return 1
    fi

    log_info "Starting DRISHTI perception system in tmux session '$SESSION_NAME'..."

    # Create the session with the first pane (API Server)
    tmux new-session -d -s "$SESSION_NAME" -n "api" \
        "source $VENV_ACTIVATE && export PYTHONPATH=\$DRISHTI_DIR/pi/src:\$PYTHONPATH && cd $DRISHTI_DIR && python3 -m drishti.main"

    # Wait for API server to start
    sleep 3

    # Pane 2: LiDAR Driver
    tmux new-window -t "$SESSION_NAME" -n "lidar" \
        "source $VENV_ACTIVATE && export PYTHONPATH=\$DRISHTI_DIR/pi/src:\$PYTHONPATH && cd $DRISHTI_DIR && echo 'LiDAR driver starting...' && python3 -c '
from pi.sensors.lidar_driver import LidarDriver, LidarConfig
import sys
sys.path.insert(0, \"$DRISHTI_DIR/pi/src\")
cfg = LidarConfig(\"$DRISHTI_DIR/config/lidar.yaml\")
driver = LidarDriver(config=cfg)
driver.start()
print(\"LiDAR driver started, device:\", driver.health.device)
while True:
    import time; time.sleep(1)
'"

    # Pane 3: Camera Driver
    tmux new-window -t "$SESSION_NAME" -n "camera" \
        "source $VENV_ACTIVATE && export PYTHONPATH=\$DRISHTI_DIR/pi/src:\$PYTHONPATH && cd $DRISHTI_DIR && echo 'Camera driver starting...' && python3 -c '
from pi.sensors.usb_camera import UsbCamera, CameraConfig
cfg = CameraConfig(\"$DRISHTI_DIR/config/camera.yaml\")
cam = UsbCamera(config=cfg)
cam.start()
print(\"Camera driver started, device:\", cam.health.device)
while True:
    import time; time.sleep(1)
'"

    # Pane 4: Object Detection
    tmux new-window -t "$SESSION_NAME" -n "detection" \
        "source $VENV_ACTIVATE && export PYTHONPATH=\$DRISHTI_DIR/pi/src:\$PYTHONPATH && cd $DRISHTI_DIR && echo 'Object detection starting...' && python3 -c '
from pi.perception.object_detection import ObjectDetector
det = ObjectDetector()
det.load()
print(\"Object detection model loaded\")
while True:
    import time; time.sleep(1)
'"

    # Pane 5: Mapping
    tmux new-window -t "$SESSION_NAME" -n "mapping" \
        "source $VENV_ACTIVATE && export PYTHONPATH=\$DRISHTI_DIR/pi/src:\$PYTHONPATH && cd $DRISHTI_DIR && echo 'Mapping starting...' && python3 -c '
from pi.perception.mapping import Mapper
mapper = Mapper(resolution_m=0.05, width_m=10.0, height_m=10.0)
print(\"Mapper initialized\")
while True:
    import time; time.sleep(1)
'"

    # Pane 6: Sensor Fusion
    tmux new-window -t "$SESSION_NAME" -n "fusion" \
        "source $VENV_ACTIVATE && export PYTHONPATH=\$DRISHTI_DIR/pi/src:\$PYTHONPATH && cd $DRISHTI_DIR && echo 'Fusion starting...' && python3 -c '
from pi.perception.sensor_fusion import SensorFusion, Calibration
cal = Calibration()
fusion = SensorFusion(calibration=cal)
print(\"Fusion initialized, calibrated:\", cal.loaded)
while True:
    import time; time.sleep(1)
'"

    # Pane 7: Dashboard (browser)
    tmux new-window -t "$SESSION_NAME" -n "dashboard" \
        "echo 'Dashboard available at: http://localhost:8000/dashboard' && echo 'Press Ctrl+C to exit' && sleep infinity"

    log_info "DRISHTI system started in tmux session '$SESSION_NAME'"
    log_info "Use 'tmux attach -t $SESSION_NAME' to view"
    log_info "Use 'tmux detach' to detach from the session"
    log_info "Dashboard: http://localhost:8000/dashboard"
}

stop_session() {
    if ! session_exists; then
        log_warn "Session '$SESSION_NAME' is not running"
        return 1
    fi
    tmux kill-session -t "$SESSION_NAME"
    log_info "DRISHTI system stopped"
}

attach_session() {
    if ! session_exists; then
        log_error "Session '$SESSION_NAME' is not running. Start it first with: $0 start"
        exit 1
    fi
    tmux attach -t "$SESSION_NAME"
}

# Main logic
case "${1:-attach}" in
    start)
        start_session
        ;;
    stop)
        stop_session
        ;;
    restart)
        stop_session
        sleep 2
        start_session
        ;;
    attach)
        attach_session
        ;;
    *)
        echo "Usage: $0 {start|stop|restart|attach}"
        echo ""
        echo "  start   - Start the DRISHTI perception system in a tmux session"
        echo "  stop    - Stop the DRISHTI system"
        echo "  restart - Restart the DRISHTI system"
        echo "  attach  - Attach to the running tmux session (default)"
        exit 1
        ;;
esac