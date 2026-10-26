#!/usr/bin/env bash
# Host-only PICO 4 Ultra -> Tianji dual-arm launcher. Run from any directory.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENV="$ROOT/.venv"
SERVICE="$ROOT/.local/pico-service/opt/apps/roboticsservice"
PICO_SDK="$ROOT/src/input_devices/pico_input/prebuilt/x86_64"
CONFIG="$ROOT/src/input_devices/pico_input/config/pico_input.yaml"
LOCAL_ENV="$ROOT/.local/pico-teleop.env"

# The normal arm entry points all use the same tracker mapping, reference,
# MuJoCo IK and joint limits. Only the destination of joint commands differs.
case "${1:-}" in
  body|body-preview)
    mode="$1"
    shift
    body_args=(--input-source body --backend sim)
    if [[ "$mode" == "body-preview" ]]; then body_args+=(--preview-body); fi
    exec "$ROOT/tools/marvin_sim.sh" "$@" "${body_args[@]}"
    ;;
  sim|calibrate)
    mode="$1"
    shift
    if [[ "$mode" == "calibrate" ]]; then
      exec "$ROOT/tools/marvin_sim.sh" "$@" --calibrate --backend sim
    fi
    exec "$ROOT/tools/marvin_sim.sh" "$@" --backend sim
    ;;
  arms|both)
    mode="$1"
    shift
    robot_args=()
    if [[ -f "$LOCAL_ENV" ]]; then
      source "$LOCAL_ENV"
      if [[ -n "${TIANJI_ROBOT_IP:-}" ]]; then
        robot_args=(--robot-ip "$TIANJI_ROBOT_IP")
      fi
    fi
    has_robot_ip=false
    for arg in "$@"; do
      if [[ "$arg" == --robot-ip || "$arg" == --robot-ip=* ]]; then
        has_robot_ip=true
      fi
    done
    if [[ ${#robot_args[@]} -eq 0 && "$has_robot_ip" == false ]]; then
      echo "Set TIANJI_ROBOT_IP in $LOCAL_ENV or pass --robot-ip." >&2
      exit 1
    fi
    backend=robot
    if [[ "$mode" == "both" ]]; then backend=both; fi
    exec "$ROOT/tools/marvin_sim.sh" "${robot_args[@]}" "$@" --backend "$backend"
    ;;
esac

if [[ ! -x "$VENV/bin/python" || ! -f "$ROOT/install/setup.bash" ]]; then
  echo "Missing .venv or ROS workspace build; see docs/PICO.md host setup." >&2
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"
set -u
source "$VENV/bin/activate"
export PYTHONPATH="$PICO_SDK:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$PICO_SDK:$SERVICE:$SERVICE/lib:$SERVICE/SDK/x64:$ROOT/.local/pico-service/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"

check_config() {
  [[ -f "$CONFIG" ]] || { echo "Missing $CONFIG" >&2; return 1; }
  python - "$CONFIG" "$LOCAL_ENV" "${1:-preview}" <<'PY'
import ipaddress
import pathlib
import sys
import yaml

config = yaml.safe_load(pathlib.Path(sys.argv[1]).read_text())["pico_input_node"]["ros__parameters"]
roles = ("left_wrist", "right_wrist", "left_arm", "right_arm")
serials = [str(config.get(f"tracker_sn_{role}", "")).strip() for role in roles]
missing = [role for role, sn in zip(roles, serials) if not sn or sn.startswith("YOUR_")]
if missing:
    print("Tracker SN missing:", ", ".join(missing), file=sys.stderr)
if len(set(serials)) != len(serials):
    print("Tracker SN values must be unique", file=sys.stderr)
    missing.append("duplicate")
if sys.argv[3] != "arms":
    sys.exit(bool(missing))
env_file = pathlib.Path(sys.argv[2])
env = {}
if env_file.exists():
    for line in env_file.read_text().splitlines():
        if line.startswith("TIANJI_ROBOT_IP="):
            env["TIANJI_ROBOT_IP"] = line.partition("=")[2].strip().strip("'\"")
ip = env.get("TIANJI_ROBOT_IP", "")
try:
    ipaddress.ip_address(ip)
except ValueError:
    print(f"Set TIANJI_ROBOT_IP in {env_file}", file=sys.stderr)
    missing.append("robot_ip")
sys.exit(bool(missing))
PY
}

case "${1:-}" in
  env)
    echo "source $VENV/bin/activate"
    echo "source /opt/ros/humble/setup.bash"
    echo "source $ROOT/install/setup.bash"
    ;;
  service)
    [[ -x "$SERVICE/RoboticsServiceProcess" ]] || { echo "PC Service is not installed in $SERVICE" >&2; exit 1; }
    cd "$SERVICE"
    exec ./RoboticsServiceProcess
    ;;
  scan)
    python - "${@:2}" <<'PY'
import argparse
import socket
import time
import xrobotoolkit_sdk as sdk

parser = argparse.ArgumentParser(description="Read PICO tracking data without connecting to a robot")
parser.add_argument("--duration", type=float, default=0, help="Stop after this many seconds (0: until Ctrl+C)")
args = parser.parse_args()
try:
    with socket.create_connection(("127.0.0.1", 60061), timeout=2):
        pass
except OSError:
    parser.exit(1, "PC Service is not listening on 127.0.0.1:60061. Run tools/pico_uv.sh service first.\n")

sdk.init()
try:
    start = time.monotonic()
    previous_frame = 0
    while args.duration <= 0 or time.monotonic() - start < args.duration:
        time.sleep(1)
        frame = sdk.get_time_stamp_ns()
        receiving = frame != 0 and frame != previous_frame
        previous_frame = frame
        serials = list(sdk.get_motion_tracker_serial_numbers())
        count = sdk.num_motion_data_available()
        print(f"receiving={receiving} trackers={count} SNs={serials}", flush=True)
        if not receiving:
            print("No fresh tracking frames: check USB adb reverse tcp:63901 tcp:63901, "
                  "PC Service WORKING, and Send in XRoboToolkit.", flush=True)
        elif count == 0:
            print("Frames received, but no Motion trackers: select Object / Motion Tracking "
                  "(independent trackers), enable Send, and complete tracker calibration. "
                  "Full body sends Body skeleton data, not tracker SNs. "
                  "Start BodyTracking 0 is a successful API return, not a tracker count.", flush=True)
except KeyboardInterrupt:
    pass
finally:
    sdk.close()
PY
    ;;
  preview)
    check_config preview
    echo "Legacy ROS pose preview (YAML initial pose); unified simulation: tools/pico_uv.sh sim" >&2
    exec python "$ROOT/src/input_devices/pico_input/pico_input/pico_input_node.py" --ros-args --params-file "$CONFIG"
    ;;
  monitor)
    check_config preview
    echo "Legacy ROS mapping monitor; unified IK goal/model diagnostics: tools/pico_uv.sh sim" >&2
    exec python "$ROOT/tools/pico_pose_window.py"
    ;;
  ros-arms)
    echo "Legacy ROS arm pipeline: separate mapping/IK. Unified hardware entry: tools/pico_uv.sh arms" >&2
    check_config arms
    # shellcheck disable=SC1090
    source "$LOCAL_ENV"
    python "$ROOT/src/input_devices/pico_input/pico_input/pico_input_node.py" --ros-args --params-file "$CONFIG" &
    input_pid=$!
    trap 'kill "$input_pid" 2>/dev/null || true; wait "$input_pid" 2>/dev/null || true' EXIT INT TERM
    python "$ROOT/src/output_devices/tianji_world_output/tianji_world_output/tianji_world_output_node.py" --robot-ip "$TIANJI_ROBOT_IP"
    ;;
  *)
    echo "Usage: $0 {sim|body|body-preview|calibrate|arms|both|env|service|scan|preview|monitor|ros-arms}" >&2
    exit 2
    ;;
esac
