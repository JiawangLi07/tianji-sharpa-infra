#!/usr/bin/env bash
# Host-side launcher for PICO Object / Full Body teleop — no root, no Docker.
# Uses the machine-local PICO SDK, PC Service and MuJoCo Python environment.
# The default direct invocation is Full Body (`pico`); tools/teleop-up.sh
# explicitly selects `both` for the current Object sim + real-arm workflow.
#
# Usage:
#   scripts/pico-teleop-local.sh sim --demo --duration 15
#   scripts/pico-teleop-local.sh sim
#   scripts/pico-teleop-local.sh both
#   scripts/pico-teleop-local.sh calibrate
#   scripts/pico-teleop-local.sh pico --demo --duration 15
#
# With a headset on USB the launcher keeps `adb reverse tcp:63901` alive
# itself (headset USB sleep/reconnect wipes the forward silently).
# WiFi mode needs no adb — enter the PC LAN IP in XRoboToolkit instead.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PARENT_REPO="${PARENT_REPO:-$(cd "${SCRIPT_DIR}/../.." && pwd)}"

VENV_PYTHON="${MUJOCO_MARVIN_VENV:-${PARENT_REPO}/.local/marvin-sim-venv/bin/python}"
PICO_PREBUILT="${PICO_PREBUILT_DIR:-${PARENT_REPO}/src/input_devices/pico_input/prebuilt/x86_64}"
PICO_SERVICE="${PICO_SERVICE_DIR:-${PARENT_REPO}/.local/pico-service/opt/apps/roboticsservice}"
TELEOP_ENV="${PICO_TELEOP_ENV:-${PARENT_REPO}/.local/pico-teleop.env}"

[[ -x "${VENV_PYTHON}" ]]   || { echo "venv python not found: ${VENV_PYTHON}" >&2; exit 1; }
[[ -d "${PICO_PREBUILT}" ]] || { echo "PICO SDK not found: ${PICO_PREBUILT}" >&2; exit 1; }
[[ -d "${PICO_SERVICE}" ]]  || { echo "PICO PC Service not found: ${PICO_SERVICE}" >&2; exit 1; }

export PICO_SDK_DIR="${PICO_SDK_DIR:-${PICO_PREBUILT}}"
export PYTHONPATH="${PICO_SDK_DIR}${PYTHONPATH:+:${PYTHONPATH}}"
export MARVIN_SDK_DIR="${MARVIN_SDK_DIR:-${PARENT_REPO}/.local/marvin-sdk-vendor}"
export LD_LIBRARY_PATH="${PICO_SDK_DIR}:${PICO_SERVICE}:${LD_LIBRARY_PATH:-}"

# Optional per-machine settings (e.g. TIANJI_ROBOT_IP) without touching the repo.
if [[ -f "${TELEOP_ENV}" ]]; then
    set -a; # shellcheck disable=SC1090
    source "${TELEOP_ENV}"; set +a
fi

# Mode selection: direct invocation defaults to "pico" (5-point Full Body).
# The main Object workflow selects an explicit subcommand, e.g.
#   scripts/pico-teleop-local.sh both
#   scripts/pico-teleop-local.sh calibrate
MODE="pico"
case "${1:-}" in
    pico|body|preview|sim|calibrate|arms|both) MODE="$1"; shift ;;
esac

# The adb reverse forward dies silently on headset USB sleep/reconnect;
# re-add it for the lifetime of this process (harmless without a device).
if command -v adb >/dev/null 2>&1; then
    (
        while true; do
            adb reverse --list 2>/dev/null | grep -q "tcp:63901" || \
                adb reverse tcp:63901 tcp:63901 >/dev/null 2>&1 || true
            sleep 3
        done
    ) &
    WATCHDOG=$!
    trap 'kill "${WATCHDOG}" 2>/dev/null || true' EXIT
fi

"${VENV_PYTHON}" -m mujoco_marvin.cli "${MODE}" "$@"
