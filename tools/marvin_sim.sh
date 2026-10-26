#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIM="$ROOT/.local/marvin-sim-venv"
SDK="$ROOT/src/input_devices/pico_input/prebuilt/x86_64"
SERVICE="$ROOT/.local/pico-service/opt/apps/roboticsservice"

if [[ ! -x "$SIM/bin/python" ]]; then
  echo "Install the Marvin simulation environment as described in docs/PICO.md" >&2
  exit 1
fi
export PYTHONPATH="$SDK:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$SDK:$SERVICE:$SERVICE/lib:$SERVICE/SDK/x64:$ROOT/.local/pico-service/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
# ROS is optional; only the Body hand-command bridge needs its Python paths.
body_hand_ros=false
previous_arg=""
for arg in "$@"; do
  if [[ "$arg" == --hand-input=ros || ( "$previous_arg" == --hand-input && "$arg" == ros ) ]]; then
    body_hand_ros=true
  fi
  previous_arg="$arg"
done
if [[ "$body_hand_ros" == true ]]; then
  if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "--hand-input ros requires ROS 2 Humble." >&2
    exit 1
  fi
  set +u
  source /opt/ros/humble/setup.bash
  if [[ -f "$ROOT/install/setup.bash" ]]; then source "$ROOT/install/setup.bash"; fi
  set -u
fi
exec "$SIM/bin/python" "$ROOT/tools/marvin_sim/teleop.py" "$@"
