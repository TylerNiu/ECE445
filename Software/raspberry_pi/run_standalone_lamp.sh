#!/bin/sh
set -eu

app_dir=$(CDPATH= cd "$(dirname "$0")" && pwd)
lamp_python=${LAMP_PYTHON:-"$HOME/gesture_lamp/.venv/bin/python"}
gesture_model=${LAMP_GESTURE_MODEL:-"$HOME/gesture_lamp/gesture_recognizer.task"}
calibration=${LAMP_CALIBRATION:-"$app_dir/camera-ray-fit.json"}

for argument in "$@"; do
    case "$argument" in
        --realign-home|--recover-home)
            exec "$lamp_python" "$app_dir/standalone_lamp.py" --calibration "$calibration" "$@"
            ;;
    esac
done

camera_ready() {
    "$lamp_python" -c '
import json
import urllib.request

try:
    with urllib.request.urlopen("http://127.0.0.1:8765/status", timeout=.3) as response:
        ready = json.load(response).get("brightness_gestures", False)
except (OSError, ValueError):
    ready = False
raise SystemExit(not ready)
'
}

camera_pid=
cleanup() {
    if [ -n "$camera_pid" ]; then
        kill "$camera_pid" 2>/dev/null || true
        wait "$camera_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if ! camera_ready; then
    "$lamp_python" "$app_dir/camera_alignment_stream.py" --rotate 180 \
        --flip-horizontal --flip-vertical --gesture-model "$gesture_model" \
        --brightness-gestures >"$app_dir/standalone-camera.log" 2>&1 &
    camera_pid=$!
    attempts=0
    until camera_ready; do
        if ! kill -0 "$camera_pid" 2>/dev/null || [ "$attempts" -ge 25 ]; then
            echo "Brightness camera failed to start. See $app_dir/standalone-camera.log." >&2
            exit 1
        fi
        sleep .2
        attempts=$((attempts+1))
    done
fi

"$lamp_python" "$app_dir/standalone_lamp.py" --calibration "$calibration" "$@"
