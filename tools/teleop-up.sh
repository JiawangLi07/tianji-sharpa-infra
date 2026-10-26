#!/usr/bin/env bash
# teleop-up.sh — one-entry orchestrator for the dual-chain teleop
# (Marvin dual arms via PICO trackers + Sharpa Wave hands via MANUS gloves).
#
# Usage:
#   tools/teleop-up.sh all     # preflight + bring up both chains
#   tools/teleop-up.sh arm     # arm chain only (PICO -> MuJoCo -> Tianji arms)
#   tools/teleop-up.sh hand    # hand chain only (MANUS -> retargeting -> Sharpa)
#   tools/teleop-up.sh status  # health report of every component
#   tools/teleop-up.sh stop    # graceful stop (arm chain via SIGINT -> robot released)
#   tools/teleop-up.sh recalibrate  # direction re-calibration (operator changed
#                                   # facing), then real arms come up automatically
#
# Manual steps that can NOT be automated (the script reminds you):
#   - Headset: XRoboToolkit -> Connect 127.0.0.1 -> Motion Tracker page -> Object -> Send
#   - Pilot:   set each hand's control source to Glove
#
# Learned the hard way (2026-10-16):
#   - adb reverse entries vanish on headset USB sleep/replug -> the arm launcher
#     now self-heals (watchdog); this script also re-arms it in preflight.
#   - PC Service needs LD_LIBRARY_PATH covering its own dir + the extracted
#     package's usr/lib (Qt6). Restarted automatically here if port 63901 is down.
#   - MANUS client exits by design if either glove disappears -> both gloves must
#     be powered on (left glove auto-sleeps when left idle on a table).
#   - Never SIGKILL the teleop or the MANUS client: the robot session would linger
#     and the MANUS dongle can wedge with a license error (replug to recover).

set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SHARPA_REPO="${SHARPA_REPO:-$WS/.local/Sharpa-Manus-Haptic}"
PICO_SERVICE_DIR="$WS/.local/pico-service/opt/apps/roboticsservice"
PICO_SERVICE_ROOT="$WS/.local/pico-service"
ROBOT_IP="${TIANJI_ROBOT_IP:-}"
SHARPA_LEFT_IP="${SHARPA_LEFT_IP:-}"
SHARPA_RIGHT_IP="${SHARPA_RIGHT_IP:-}"
SHARPA_LEFT_SN="${SHARPA_LEFT_SN:-}"
SHARPA_RIGHT_SN="${SHARPA_RIGHT_SN:-}"
MANUS_LEFT_ID="${MANUS_LEFT_ID:-}"
MANUS_RIGHT_ID="${MANUS_RIGHT_ID:-}"
LOG_DIR=/tmp

green() { printf '\033[32m%s\033[0m\n' "$*"; }
red()   { printf '\033[31m%s\033[0m\n' "$*"; }
yellow(){ printf '\033[33m%s\033[0m\n' "$*"; }

require_settings() {
    local missing=()
    local name
    for name in "$@"; do
        [[ -n "${!name:-}" ]] || missing+=("$name")
    done
    ((${#missing[@]} == 0)) || {
        red "缺少本机配置: ${missing[*]}；请加载 .local/pico-teleop.env"
        return 1
    }
}

pc_service_up() { ss -tln 2>/dev/null | grep -q ':63901 '; }

ensure_pc_service() {
    if pc_service_up; then green "  PC Service: 63901 监听中"; return 0; fi
    yellow "  PC Service 不在，自动重启…"
    ( cd "$PICO_SERVICE_DIR" && \
      LD_LIBRARY_PATH="$PICO_SERVICE_DIR:$PICO_SERVICE_DIR/lib:$PICO_SERVICE_ROOT/usr/lib/x86_64-linux-gnu:$PICO_SERVICE_ROOT/usr/lib" \
      nohup ./RoboticsServiceProcess > "$WS/.local/pico-service-runtime.log" 2>&1 & )
    for _ in $(seq 1 10); do pc_service_up && break; sleep 0.5; done
    pc_service_up && green "  PC Service: 已重启" || { red "  PC Service 启动失败，见 $WS/.local/pico-service-runtime.log"; return 1; }
}

ensure_adb_reverse() {
    if adb reverse --list 2>/dev/null | grep -q "tcp:63901"; then
        green "  adb reverse: 已生效"
    else
        adb reverse tcp:63901 tcp:63901 >/dev/null 2>&1 && green "  adb reverse: 已补回" \
            || { red "  adb reverse 失败（头显 USB 没连？）"; return 1; }
    fi
}

preflight_arm() {
    echo "== 臂链路预检 =="
    require_settings TIANJI_ROBOT_IP || return 1
    local camera_settings=()
    [[ "${WRIST_CAMERA:-0}" == "1" ]] && camera_settings+=(WRIST_CAMERA_SN)
    [[ "${MAIN_CAMERA:-0}" == "1" ]] && camera_settings+=(MAIN_CAMERA_SN)
    [[ "${WRIST2_CAMERA:-0}" == "1" ]] && camera_settings+=(WRIST2_CAMERA_SN)
    require_settings "${camera_settings[@]}" || return 1
    if [[ "${PICO_TRANSPORT:-usb}" == "wifi" ]]; then
        require_settings PICO_PC_IP || return 1
        green "  头显使用 WiFi 直连（跳过 adb 检查）"
    else
        adb devices 2>/dev/null | grep -q "device$" && green "  头显 adb 连接正常" || { red "  头显 adb 未连接"; return 1; }
        ensure_adb_reverse
    fi
    ensure_pc_service
    ping -c 1 -W 1 "$ROBOT_IP" >/dev/null 2>&1 && green "  机器人 $ROBOT_IP 可达" \
        || { red "  机器人 $ROBOT_IP 不可达"; return 1; }
}

preflight_hand() {
    echo "== 手链路预检 =="
    require_settings SHARPA_LEFT_IP SHARPA_RIGHT_IP SHARPA_LEFT_SN SHARPA_RIGHT_SN \
        MANUS_LEFT_ID MANUS_RIGHT_ID || return 1
    [[ -x "$SHARPA_REPO/client/SharpaManusClient.out" ]] || {
        red "找不到外部 MANUS client，请设置 SHARPA_REPO: $SHARPA_REPO"; return 1; }
    lsusb 2>/dev/null | grep -qi "manus" && green "  MANUS dongle 在线" || { red "  MANUS dongle 不在"; return 1; }
    for ip in "$SHARPA_LEFT_IP" "$SHARPA_RIGHT_IP"; do
        ping -c 1 -W 1 "$ip" >/dev/null 2>&1 && green "  Sharpa $ip 可达" || { red "  Sharpa $ip 不可达"; return 1; }
    done
    pgrep -f pilot_sdk >/dev/null && green "  Pilot 在运行（触觉 PUB 源）" \
        || yellow "  注意：Pilot 没在跑——触觉反馈桥没有数据源，遥操本身不受影响"
}

arm_up() {
    # A dying previous instance (SIGINT release takes a couple of seconds) must
    # not be mistaken for a running one: give it a moment to disappear first.
    for _ in $(seq 1 10); do pgrep -f "mujoco_marvin.cli" >/dev/null || break; sleep 1; done
    if pgrep -f "mujoco_marvin.cli" >/dev/null; then yellow "  臂链路已在运行"; return 0; fi
    echo "== 启动臂链路（真机双臂 + 仿真窗口）=="
    local cam_args=()
    [[ "${WRIST_CAMERA:-0}" == "1" ]] && \
        cam_args+=(--wrist-camera --wrist-camera-serial "$WRIST_CAMERA_SN")
    [[ "${MAIN_CAMERA:-0}" == "1" ]] && \
        cam_args+=(--main-camera --main-camera-serial "$MAIN_CAMERA_SN")
    [[ "${WRIST2_CAMERA:-0}" == "1" ]] && \
        cam_args+=(--wrist2-camera --wrist2-camera-serial "$WRIST2_CAMERA_SN")
    ( cd "$WS" && DISPLAY="${DISPLAY:-:1}" nohup MuJoCo-Marvin/scripts/pico-teleop-local.sh both \
        "${cam_args[@]}" ${TELEOP_EXTRA_ARGS:-} > "$LOG_DIR/teleop-real.log" 2>&1 & )
    echo "  日志: $LOG_DIR/teleop-real.log"
    if [[ "${PICO_TRANSPORT:-usb}" == "wifi" ]]; then
        yellow "  >> 头显请确认：Connect $PICO_PC_IP -> Motion Tracker 页 Object -> Send <<"
    else
        yellow "  >> 头显请确认：Connect 127.0.0.1 -> Motion Tracker 页 Object -> Send <<"
    fi
    for _ in $(seq 1 30); do
        grep -q "Four trackers acquired" "$LOG_DIR/teleop-real.log" 2>/dev/null && {
            green "  臂链路已上线（参考姿态已记录）"; return 0; }
        grep -qE "Traceback|RuntimeError" "$LOG_DIR/teleop-real.log" 2>/dev/null && {
            red "  臂链路启动失败，看日志"; return 1; }
        sleep 1
    done
    yellow "  还没等到 tracker 数据——检查头显 Send（Motion Tracker 页，Object 模式）"
}

hand_up() {
    echo "== 启动手链路 =="
    if ! pgrep -f "SharpaManusClient" >/dev/null; then
        ( cd "$SHARPA_REPO/client" && nohup ./SharpaManusClient.out --headless \
            --left-glove-id "$MANUS_LEFT_ID" --right-glove-id "$MANUS_RIGHT_ID" \
            > "$LOG_DIR/manus-client.log" 2>&1 & )
        echo "  等双手套上线（30s 超时）…"
        for _ in $(seq 1 30); do
            if grep -c "Successfully loaded glove calibration" "$LOG_DIR/manus-client.log" 2>/dev/null | grep -q 2; then
                green "  双手套校准加载成功"; break
            fi
            grep -q "identity check failed" "$LOG_DIR/manus-client.log" 2>/dev/null && {
                red "  手套身份校验失败——双手套都开机了吗？"; return 1; }
            sleep 1
        done
    else
        green "  MANUS 采集已在跑"
    fi
    if ! pgrep -f "retargeting_manus_demo_multiprocess" >/dev/null; then
        ( cd "$SHARPA_REPO/retargeting" && nohup ../.venv/bin/python \
            retargeting_manus_demo_multiprocess.py -wave > "$LOG_DIR/retargeting.log" 2>&1 & )
        sleep 8
        pgrep -f "retargeting_manus_demo_multiprocess" >/dev/null \
            && green "  重定向已起（CasADi 优化线程初始化见日志）" \
            || { red "  重定向启动失败，看 $LOG_DIR/retargeting.log"; return 1; }
    else
        green "  重定向已在跑"
    fi
    if ! pgrep -f "standalone_haptic_feedback" >/dev/null; then
        ( cd "$SHARPA_REPO/teleop" && nohup ../.venv/bin/python standalone_haptic_feedback.py \
            --left-serial "$SHARPA_LEFT_SN" --right-serial "$SHARPA_RIGHT_SN" \
            > "$LOG_DIR/haptic-bridge.log" 2>&1 & )
        sleep 2
        green "  触觉反馈桥已起（Pilot PUB 48008 -> 手套振动 2045）"
    else
        green "  触觉反馈桥已在跑"
    fi
    # 手每次断电重启后都会回到未使能状态——这里自动使能，免得手不动
    if python3 - "$SHARPA_LEFT_SN" "$SHARPA_RIGHT_SN" <<'EOF' 2>/dev/null
import os, sys, time
sys.path.insert(0, os.environ.get('SHARPA_SDK_PY', '/opt/sharpa-wave-sdk/python'))
from sharpa import SharpaWaveManager
mgr = SharpaWaveManager.get_instance()
time.sleep(4)
ok = True
for sn in sys.argv[1:]:
    try:
        dev = mgr.connect(sn)
        if not dev.get_enable_state()[1]:
            dev.set_enable_state(True)
            print(f"  {sn}: 已使能")
        else:
            print(f"  {sn}: 本来就已使能")
    except Exception as e:
        print(f"  {sn}: 使能失败 {e}"); ok = False
mgr.disconnect_all()
sys.exit(0 if ok else 1)
EOF
    then green "  双手使能状态已确认"; else yellow "  注意：手使能确认失败，手动在 Pilot 里检查 Enable"; fi
    yellow "  >> Pilot 里确认双手控制源 = Glove <<"
}

status() {
    echo "== 组件状态 =="
    pgrep -f "mujoco_marvin.cli" >/dev/null && green "  臂链路: 运行中" || red "  臂链路: 未运行"
    pc_service_up && green "  PC Service: 63901 监听" || red "  PC Service: 未监听"
    adb reverse --list 2>/dev/null | grep -q "tcp:63901" && green "  adb reverse: 生效" || red "  adb reverse: 缺失"
    pgrep -f "SharpaManusClient" >/dev/null && green "  MANUS 采集: 运行中" || red "  MANUS 采集: 未运行"
    pgrep -f "retargeting_manus_demo_multiprocess" >/dev/null && green "  重定向: 运行中" || red "  重定向: 未运行"
    pgrep -f "standalone_haptic_feedback" >/dev/null && green "  触觉桥: 运行中" || red "  触觉桥: 未运行"
    pgrep -f pilot_sdk >/dev/null && green "  Pilot: 运行中" || red "  Pilot: 未运行"
}

stop_all() {
    echo "== 优雅停止 =="
    pkill -TERM -f "retargeting_manus_demo_multiprocess" 2>/dev/null && echo "  重定向: 已停" || true
    pkill -TERM -f "standalone_haptic_feedback" 2>/dev/null && echo "  触觉桥: 已停" || true
    pkill -TERM -f "SharpaManusClient" 2>/dev/null && echo "  MANUS 采集: 已停" || true
    # 臂链路: SIGINT 走 KeyboardInterrupt -> finally -> Robot released（同关窗口效果）
    pkill -INT -f "mujoco_marvin.cli" 2>/dev/null && echo "  臂链路: 已发 SIGINT（等机器人释放）" || true
    sleep 2
    status
}

recalibrate() {
    echo "== 方向重标定（遥操员换了朝向）=="
    if pgrep -f "mujoco_marvin.cli" >/dev/null; then
        yellow "  先停当前臂链路（SIGINT，机器人正常释放）…"
        pkill -INT -f "mujoco_marvin.cli" 2>/dev/null || true
        for _ in $(seq 1 10); do pgrep -f "mujoco_marvin.cli" >/dev/null || break; sleep 1; done
    fi
    preflight_arm || return 1
    yellow "  >> 标定窗口操作：左手停住点『记录零点』-> 前/左/上各移动 10-20cm 停住采集 ->『保存方向标定并继续』"
    yellow "  >> 保存后进仿真遥操，确认方向对了直接叉掉窗口，真机双臂会自动接上 <<"
    yellow "  >> 注意：做动作时以你现在的朝向为'前' <<"
    if ( cd "$WS" && DISPLAY="${DISPLAY:-:1}" MuJoCo-Marvin/scripts/pico-teleop-local.sh calibrate ); then
        arm_up
    else
        red "  标定被取消或失败，遥操未启动"
        return 1
    fi
}

case "${1:-all}" in
    all)    preflight_arm && preflight_hand && hand_up && arm_up ;;
    arm)    preflight_arm && arm_up ;;
    hand)   preflight_hand && hand_up ;;
    status) status ;;
    stop)   stop_all ;;
    recalibrate) recalibrate ;;
    *) echo "用法: $0 [all|arm|hand|status|stop|recalibrate]"; exit 1 ;;
esac
