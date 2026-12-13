#!/usr/bin/env bash
set -e
source "$HOME/DRISHTI/.venv/bin/activate"
export PYTHONPATH="$HOME/DRISHTI:${PYTHONPATH:-}"
export DRISHTI_ESP32_URL="${DRISHTI_ESP32_URL:-http://10.247.240.238}"
export DRISHTI_ROVER_MOTION_ENABLED="${DRISHTI_ROVER_MOTION_ENABLED:-0}"
export DRISHTI_ESP32_TIMEOUT_S="${DRISHTI_ESP32_TIMEOUT_S:-0.45}"
export DRISHTI_AUTO_START_PERCEPTION="${DRISHTI_AUTO_START_PERCEPTION:-1}"
exec uvicorn drishti.api:app \
    --app-dir "$HOME/DRISHTI/src" \
    --host 0.0.0.0 \
    --port 8000
