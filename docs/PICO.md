
# PICO Teleoperation Solution

Full Body has a separate input path sharing the arm IK and output backends:
`tools/pico_uv.sh body` / `body-preview`. See the
[implementation and commands](pico-full-body-implementation.md) and
[control design](pico-full-body-control-plan.md).
The PC implementation has only had static checks; device integration remains
pending. Hardware Body output waits for explicit source quality information.
The default `tools/pico_uv.sh sim` continues to use Object trackers.

## Ubuntu 22.04 host setup with `uv venv` (dual Tianji arms only)

### Marvin dual-arm MuJoCo preview

`tools/marvin_sim.sh` loads the complete
`Marvin/marvin_dual_arm/urdf/marvin_dual_arm.urdf`, including its stand,
mount plate and both seven-joint arms. It uses the four PICO Motion Trackers
configured in `pico_input.yaml`: wrist trackers command end-effector position
and orientation; upper-arm trackers guide the elbow within the wrist task's
remaining null space. It uses the same relative-pose approach as
`XRoboToolkit-Teleop-Sample-Python`, with MuJoCo Jacobian IK. The viewer is
kinematic; the CAD inertias have not been validated for physics simulation.

Install the separate simulator environment once:

```bash
uv venv --python /usr/bin/python3.10 .local/marvin-sim-venv
uv pip install --python .local/marvin-sim-venv/bin/python \
  'mujoco==3.3.7' 'numpy>=1.24,<2' 'scipy>=1.14,<1.16' pyyaml
```

Start PC Service with `tools/pico_uv.sh service`, connect the headset over USB
with `adb reverse tcp:63901 tcp:63901`, and in XRoboToolkit choose
**PICO Motion Tracker → Object → Send**. Confirm `tools/pico_uv.sh scan
--duration 5` reports four serial numbers. Then run:

```bash
tools/marvin_sim.sh                      # live trackers and MuJoCo window
tools/marvin_sim.sh --calibrate          # record operator forward/left/up directions
tools/marvin_sim.sh --demo --duration 10 # moving demo without headset
tools/marvin_sim.sh --headless --duration 10 # live receive check
tools/marvin_sim.sh --backend robot      # stream IK joint targets to the real arms
tools/marvin_sim.sh --backend both       # same joint targets go to viewer and robot
tools/marvin_sim.sh --home-profile elbows_90  # compare the earlier 90-degree home
tools/marvin_sim.sh --elbow-gain 0        # disable elbow guidance for comparison
```

The default home is a symmetric posture with modest upper-arm abduction and
palms facing down, thumbs inward. Both sim and hardware read `init_joints`
from `src/output_devices/tianji_world_output/config/tianji_robot.yaml`:

```text
left:  [-94.16, 70.01, 106.42, -97.91, -20.45, 5.88, 18.17] degrees
right: [ 94.16, 70.01,-106.42, -97.91,  20.45, 5.88,-18.17] degrees
```

The earlier requested `[-90,90,90,-90,0,0,0]` / `[90,90,-90,-90,0,0,0]`
home is saved as `elbows_90`. `--home-profile` selects the same angles for
both backends. The hand-to-TCP mount stays fixed across profiles. The offline
comparison and limits of its evidence are in [the home-pose study](teleop-home-pose.md).
E toggles elbow guidance in the viewer; the wrist task retains priority.

On first live start, a graphical calibration window asks for the left-hand
reference position and three separate strokes from that same position:
forward, left, and up (10–20 cm each, relative to **your** body). Hold still
at each endpoint and capture it. A helper can click while you wear the trackers.
The measured rotation is saved to `.local/pico-axis-calibration.json` and
used for both wrist position/orientation and upper-arm motion, for every backend.
Repeat `--calibrate` after recentering PICO, rebuilding its tracking space, or
changing the direction you face. `--tracker-yaw N` is an explicit manual
override of the YAML axes and bypasses the saved calibration; there is no
automatic fixed 90-degree correction.

After calibration, the viewer opens from **behind** the robot: robot-left is
screen-left. Red/green/blue arrows denote operator X-forward/Y-left/Z-up;
cyan/orange spheres show the left/right TCP targets. The overlay compares
target and IK-model displacement in these axes, in cm. This helps distinguish
input-axis errors from IK tracking errors or an unfamiliar camera angle.

The first complete tracker frame starts a 5-second reference countdown
(`--ref-delay`); match the robot posture during that interval. Press R to
pause tracking and smoothly return both arms to the selected home profile.
Once the reset command reaches home, the same countdown starts before recording
all four tracker references against that home pose. The reset uses the same
joint commands for simulation and hardware, with a nominal 60-degree/s limit;
the viewer shows commanded poses. Saved direction calibration is preserved.
When the tracking
timestamp stops for 250 ms, the model holds its current joint command. If the
app omits the Motion timestamp (the SDK returns zero), the reader uses the
overall packet timestamp; that compatibility mode cannot detect a frozen
individual tracker while other data packets keep arriving.
The overlay lists each configured wrist/upper-arm tracker and its SN suffix.
Position (`XYZ`) and orientation (`ROT`) have separate activity indicators.
`XYZ UNCHANGED / ROT UPDATING` exposes repeated positions even while the
quaternion changes. `UNCHANGED` means no accumulated motion beyond 0.1 mm
or 0.1 degree for two seconds. It can also describe a genuinely stationary
component; the app does not currently supply a per-tracker position-valid flag.
`NO FRESH PACKETS` means this tracker's valid pose is absent or packets stopped.
These diagnostics do not change the control mapping or invent missing motion.
Close the viewer or press Ctrl+C to stop.

To record one operation without typing while wearing trackers:

```bash
tools/pico_uv.sh sim --ref-delay 5 --live-duration 30 --record .local/my-operation.jsonl
```

The 30-second timer starts after the first reference is captured and appears
in the viewer. The window closes automatically. Use a new file path for each
recording; it stores every control tick's received poses, goals, joint commands,
joint margins and tracking errors. See the [30-second diagnosis](pico-30s-analysis.md)
for a case where repeated XYZ values, rather than IK failure, prevented motion.

The following entry points share `MarvinTeleop`, its reference posture,
calibration, IK, joint limits and resulting 14 joint targets:

| Command | Output |
| --- | --- |
| `tools/pico_uv.sh sim` | Same as `tools/marvin_sim.sh --backend sim` |
| `tools/pico_uv.sh calibrate` | Direction calibration followed by simulation |
| `tools/pico_uv.sh arms` | Same core, Tianji joint-position SDK output |
| `tools/pico_uv.sh both` | Same core, SDK output plus command visualization |

The hardware adapter converts radians to degrees and sends the joints; it
does not run another pose mapping or IK. The viewer displays commanded model
poses, not measured hardware feedback. Model joint zeros and physical mounting
still need to match the real robot. The old ROS path (`pico_teleop.launch.py`,
`tools/pico_uv.sh ros-arms`) uses the separate `IncrementalController` and
vendor IK; it is **not** this unified path. The older `preview`/`monitor`
tools likewise display the ROS mapping, not the unified solver.

By default the script only updates MuJoCo. `--backend robot` additionally
connects to the Tianji controller and streams the same solved joint angles to
the real arms through the SDK joint-position interface (the viewer is skipped
unless `--backend both` is given); `--robot-ip` overrides the controller
address from `tianji_world_output/config/tianji_robot.yaml`. The real-robot
path connects, enters position mode, ramps to the shared home and checks
measured joint feedback against it (2-degree maximum error on every joint).
It then enters joint-impedance mode and checks home again before streaming.
Failure to reach home or switch modes ends startup. On exit it servos off
and releases the TCP session. The YAML `init_joints` / selected profile is
the single source for model keyframes and hardware ramps. `--demo` is refused on the real-robot
backend. Note the zero-position convention is shared with the vendor URDFs;
verify it once by comparing `get_current_joints()` feedback against MuJoCo FK
before the first live run. The Marvin URDFs
and XRoboToolkit sample are supplied in this workspace; keep those directories
beside `tools/` when copying the project.

This path uses PICO tracking for the two Tianji arms without Docker, hand drivers, or cameras. The host needs ROS 2 Humble, `uv`, and the XRoboToolkit app on the headset. Use Python 3.10 because the vendored PICO binding is built for CPython 3.10.

```bash
cd /path/to/wuji-hand-teleop
uv venv --python /usr/bin/python3.10 --system-site-packages .venv
uv pip install --python .venv/bin/python 'numpy>=1.24,<2' 'scipy>=1.11,<2' pyyaml
cp -n src/input_devices/pico_input/config/pico_input.yaml.template \
      src/input_devices/pico_input/config/pico_input.yaml
mkdir -p .local
cp -n tools/pico-teleop.env.example .local/pico-teleop.env
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src --packages-select \
  tianji_output tianji_world_output pico_input
```

Install the host PC Service with `sudo apt install ./docker/prebuilt/XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb`, then start it with `/opt/apps/roboticsservice/runService.sh`. For an entirely project-local installation, extract the service and its Ubuntu 22.04 Qt dependencies as follows:

```bash
mkdir -p .local/pico-service
dpkg-deb -x docker/prebuilt/XRoboToolkit_PC_Service_1.0.0_ubuntu_22.04_amd64.deb .local/pico-service
cd /tmp
apt download libqt6core6 libqt6network6 libqt6core5compat6 libb2-1
cd -
for deb in /tmp/libqt6core6_*.deb /tmp/libqt6network6_*.deb \
           /tmp/libqt6core5compat6_*.deb /tmp/libb2-1_*.deb; do
  dpkg-deb -x "$deb" .local/pico-service
done
```

`tools/pico_uv.sh service` starts this local copy with the extracted libraries on its search path. The PICO SDK libraries are loaded directly from `src/input_devices/pico_input/prebuilt/x86_64` by the script.

Fill the four `tracker_sn_*` values in `src/input_devices/pico_input/config/pico_input.yaml` with their actual full serial numbers. Set `TIANJI_ROBOT_IP` in `.local/pico-teleop.env` to the real controller address. The launch script checks both before moving the robot. Do not use the example `192.168.1.190` address without verifying it is your controller.

For a USB headset, run `adb devices`, then `adb reverse tcp:63901 tcp:63901`. On the headset, open XRoboToolkit, press **Connect**, set **PC Service** host to `127.0.0.1` until status is **WORKING**, and under **Pico Motion Tracker** choose **Object** (Motion Tracking / independent trackers) and enable **Send**. Four trackers require PICO OS 5.14 or later. Run `tools/pico_uv.sh scan` in a second terminal to list detected serial numbers and whether fresh frames arrive. For a bounded check, use `tools/pico_uv.sh scan --duration 10`.

```bash
# Terminal 1: keep PC Service running
tools/pico_uv.sh service   # or /opt/apps/roboticsservice/runService.sh

# Terminal 2: verify input, with no robot connection
tools/pico_uv.sh preview

# Terminal 2: live read-only tracker and arm target pose display
tools/pico_uv.sh monitor

# After verifying tracker roles, initial pose, clear workspace and robot IP:
tools/pico_uv.sh arms
```

`preview` and `monitor` are diagnostics for the legacy ROS mapping.
`preview` publishes ROS target topics; `monitor` is a graphical read-only view
of that mapping with R to rebase and Q to quit. For the unified calibrated
control path use `sim`, `calibrate`, `arms` or `both` above. `arms` now uses
the same `MarvinTeleop` calculation as simulation; the previous two-node ROS
hardware launcher is available explicitly as `ros-arms`.

PICO 4 / 4 Ultra VR Headset + 4 PICO Motion Trackers for arm pose tracking + Wuji Glove (default; MANUS supported via `wujihand_ik.yaml::input_source`), head stereo H.264 real-time streaming to VR display.

This is the single entry-point user guide. Architecture, tracker math, and package internals live in the package READMEs linked at the bottom.

## Prerequisites

- Complete [README.md](README.md) steps 1-5 (Docker installation, build, startup).
- **PICO OS >= 5.14.** Streaming all 4 Motion Trackers requires PICO OS 5.14 or later; earlier versions (e.g. 5.11.x) silently cap at 2 trackers and `pico_input_node` will report fewer trackers than expected. Verify via headset Settings -> About this device -> Software version. Upgrade through Settings -> About this device -> System update before going further.
- PICO 4 Motion Trackers paired with the headset (use the PICO Motion Tracker app on the headset itself; one-time pairing).
- USB-C data cable (PICO headset to PC). WiFi mode is supported but wired is recommended for latency.

## 1. PICO Preparation

### Enable Developer Mode

PICO 4 / 4 Ultra do not expose Developer Mode under General Settings. The toggle is unlocked by tapping the software version number:

1. Headset Settings -> **About this device**.
2. Tap **Software version** repeatedly (~7 times) until a toast confirms developer mode is unlocked.
3. A new **Developer** entry appears in the left navigation. Open it and enable **USB debugging**.
4. Some firmware revisions additionally require binding a PICO developer account before the toggle becomes writable; sign in via Settings -> Account if the USB debugging switch is greyed out.

### Install XRoboToolkit

XRoboToolkit is the PICO-side teleoperation application. The v1.4 APK is vendored via Git LFS at `src/input_devices/pico_input/apk/XRoboToolkit-v1.4.apk`. After `git lfs pull`, sideload it:

```bash
# From the repo root, with PICO USB connected and USB debugging enabled
adb install -r -g src/input_devices/pico_input/apk/XRoboToolkit-v1.4.apk
```

### USB Connection

Connect the PICO headset to the PC via USB cable:

```bash
# Verify connection on host
adb devices
# Should show: XXXXXXXXXX    device
```

> PICO requires confirming "Allow USB debugging" in the headset on first connection.

### Configure tracker serial numbers

Each PICO Motion Tracker has a unique SN. The four slots in `src/input_devices/pico_input/config/pico_input.yaml` (seeded from `pico_input.yaml.template` on first container start — see README §5) wire each physical tracker to its role on the body:

```yaml
tracker_sn_left_wrist:  "PC2310MLKC190058G"   # back of left hand
tracker_sn_right_wrist: "PC2310MLKC190600G"   # back of right hand
tracker_sn_left_arm:    "PC2310MLKC190046G"   # outer left upper arm
tracker_sn_right_arm:   "PC2310MLKC190023G"   # outer right upper arm
```

Use the full SN string the way the headset prints it — no digit-counting. Find each SN in the XRoboToolkit PC Service tab once the trackers are streaming, or in `pico_input_node`'s boot log when a tracker first arrives. An empty placeholder or a duplicate makes the node refuse to start with a `RuntimeError` pointing at the offending slot.

## 2. Operation Workflow

### Step 1: Start Container

```bash
cd ~/ros2_ws/src/wuji-hand-teleop/docker
docker compose up -d

# Wait for build to complete (about 2 minutes on first run)
docker logs -f wuji-hand-teleop
# Ready when you see "SDK Status:"
```

### Step 2: Confirm ADB Status

```bash
docker exec -it wuji-hand-teleop bash

# Check inside container
adb devices                 # Should show PICO device
adb reverse --list          # Should show two ports:
                            #   (reverse) tcp:63901 tcp:63901
                            #   (reverse) tcp:13579 tcp:13579
```

If `adb reverse --list` is empty, set up manually:

```bash
adb reverse tcp:63901 tcp:63901    # PC-Service control channel
adb reverse tcp:13579 tcp:13579    # Camera command channel
```

> ADB reverse ports are automatically managed by `adb_watchdog` inside the container (checks every 5 seconds). If PICO disconnects and reconnects, the watchdog will automatically restore the ports.

### Step 3: Connect XRoboToolkit on the headset

Sideloading the APK and pressing Connect alone is not enough — tracker data only starts flowing once the PC Service link is up *and* you push trackers from the Motion Tracker tab. Do all three:

1. **PICO Headset:** open the XRoboToolkit app and press **Connect**. Wait for the connection success prompt.
2. **PICO Headset:** open the **PC Service** tab, enter host **`127.0.0.1`** (USB / ADB reverse mode; use the PC LAN IP in WiFi mode), and confirm status reads **WORKING**.
3. **PICO Headset:** open the **Pico Motion Tracker** tab, select **Object** (Motion Tracking / independent trackers), accept any system prompt to switch tracking mode/calibrate, then enable **Send**. The status should read `Start MotionTracking`.

The Object / legacy ROS pipeline requires the `Motion` stream with each tracker's serial number. **Full body** produces the separate `Body` skeleton stream, which cannot fill the four `tracker_sn_*` slots; use `tools/pico_uv.sh body` for the new Body adapter. `Start BodyTracking 0` means the body-tracking start API returned success; `0` is not a tracker count. The upstream [tracking code](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/main/Assets/Scripts/TrackingData.cs) selects these two streams separately.

If Send is disabled or the wrong tracking mode is selected, the SDK reports 0 Motion Trackers even when PC Service is WORKING. The input node waits for all four configured serial numbers with valid poses before starting the initialization delay; missing or late trackers cannot complete an empty initialization. Head tracking is optional and only used for visualization.

### Step 4: Start Teleoperation Nodes

```bash
# Inside container
ros2 launch wuji_teleop_bringup pico_teleop.launch.py
```

After launch, a parameter overview and IP information will be displayed. The system automatically:
1. Waits for all four configured Motion Trackers with valid poses
2. Auto-initializes after the configured delay (5 seconds by default) with all four trackers available
3. Begins incremental control

### Step 5: Verify

```bash
# Enter container from another terminal
docker exec -it wuji-hand-teleop bash

# Check topics
ros2 topic list | grep -E "arm_target|stereo|wrist"
ros2 topic hz /stereo/left/compressed         # Head stereo (~30fps)
```

### Step 6: Enable Stereo Vision

1. **PICO Headset:** Select connection mode in XRoboToolkit:
   - **ADB (USB wired):** Select ADB mode, enter IP address **127.0.0.1**
   - **WiFi (wireless):** Select WiFi mode, enter the PC's LAN IP (e.g., `192.168.1.100`)
2. **PICO Headset:** Press the **Listen** button
3. PC-side logs should show `OPEN_CAMERA` -> `MEDIA_DECODER_READY` -> `H.264 streaming active`
4. You should see the real-time stereo view from the head cameras in the PICO headset

> If PICO disconnects and reconnects, the system automatically falls back to ROS2-only mode; Connect -> Listen again to resume H.264 streaming.

## 3. Launch Commands

| Launch Method | Description |
|---------------|-------------|
| `ros2 launch wuji_teleop_bringup pico_teleop.launch.py` | Full PICO pipeline (cameras + Wuji Hand + Tianji Arm). |
| `ros2 launch wuji_teleop_bringup pico_teleop.launch.py enable_hand:=false` | Arm only (skip hand controllers). |
| `ros2 launch wuji_teleop_bringup pico_teleop.launch.py enable_camera:=false` | Skip cameras + H.264 stream (CI / no headset). |

### pico_teleop.launch.py Parameters

```bash
# Preview mode (RViz visualization only, no robot control)
ros2 launch wuji_teleop_bringup pico_teleop.launch.py \
    enable_robot:=false enable_camera:=false enable_hand:=false enable_rviz:=true
```

| Parameter | Default | Description |
|-----------|---------|-------------|
| `enable_robot` | `true` | Tianji Arm output |
| `enable_camera` | `true` | Cameras (head stereo + wrist D405) |
| `enable_hand` | `true` | Hand input + dexterous hand output (hand source via `wujihand_ik.yaml::input_source`) |
| `enable_rviz` | `false` | RViz visualization |

> **Coordinate system:** The PICO solution uses **world coordinate system IK** (`tianji_world_output`); PICO tracking data is solved directly in the world coordinate system.

## 4. Head Stereo H.264 Streaming (Stereo Vision)

Exclusive to the PICO solution: head stereo camera images are encoded in real-time H.264 and streamed to the PICO VR headset for display.

### Data Flow

```text
Head stereo camera (USB) -> OpenCV MJPEG 60fps
  |-- ROS2: split L/R -> JPEG -> /stereo/{left,right}/compressed (30fps)
  +-- PICO: BGR24 -> FFmpeg -> H.264 -> TCP:12345 -> PICO VR display (60fps)
```

### Auto-Negotiation Flow

1. PICO XRoboToolkit sends `OPEN_CAMERA` command via TCP:13579
2. PICO sends `MEDIA_DECODER_READY` (with video port number)
3. PC starts FFmpeg H.264 encoding
4. PC connects to PICO video port (via ADB forward or WiFi direct)
5. H.264 frame stream begins

### Test Steps

Complete stereo vision test workflow:

```bash
# === Host ===

# 1. Confirm PICO USB is connected
adb devices

# === Inside Container ===
docker exec -it wuji-hand-teleop bash

# 2. Confirm ADB reverse ports
adb reverse --list
# Should show:
#   (reverse) tcp:63901 tcp:63901
#   (reverse) tcp:13579 tcp:13579
# If empty: adb reverse tcp:63901 tcp:63901 && adb reverse tcp:13579 tcp:13579

# 3. Start camera node (test mode, camera only)
ros2 launch camera camera_launch.py enable_pico:=true

# 4. PICO Headset: Open XRoboToolkit -> Connect -> Listen
# Logs should show:
#   PICO client connected: 127.0.0.1:xxxxx
#   OPEN_CAMERA: 2560x720 @ 60fps, 30Mbps
#   MEDIA_DECODER_READY, video port=12345
#   ADB forward tcp:12345 -> PICO:12345
#   TCP connected: 127.0.0.1:12345
#   H.264 streaming active
#   PICO H.264: xxx frames | 60.0fps

# 5. Verify ROS2 topics are working simultaneously
ros2 topic hz /stereo/left/compressed      # ~30fps
```

> If PICO disconnects and reconnects, the system automatically falls back to ROS2-only mode; Connect again to resume H.264 streaming.

## 5. ADB Management

### Architecture

PICO wired mode communicates via ADB:

```text
Host USB <- PICO Headset
        |
    Docker Container
        |-- adb_watchdog (background daemon, checks every 5s)
        |     |-- adb reverse tcp:63901 (PC-Service control)
        |     +-- adb reverse tcp:13579 (camera commands)
        |-- PC-Service (port 63901, XRoboToolkit Connect)
        +-- unified_stereo (port 13579 commands + dynamic forward video)
              +-- adb forward tcp:12345 (H.264 video, dynamically created per stream)
```

### Port Description

| Direction | Port | Purpose | Management |
|-----------|------|---------|------------|
| `reverse` | 63901 | PC-Service control channel | watchdog automatic |
| `reverse` | 13579 | Camera command channel (XRobo protocol) | watchdog automatic |
| `forward` | 12345 | H.264 video stream (PC->PICO) | Dynamically created per stream |

- **reverse** (PICO->PC): Persistent, session-level, lost on disconnect, watchdog auto-recovers
- **forward** (PC->PICO): Dynamically created per video connection, port number specified by PICO `MEDIA_DECODER_READY`

### Manual Diagnostics

```bash
# Check PICO connection
adb devices

# Check reverse port mappings
adb reverse --list

# Manual setup (when watchdog fails)
adb reverse tcp:63901 tcp:63901
adb reverse tcp:13579 tcp:13579

# Check forward port mappings
adb forward --list

# Check watchdog logs
docker logs wuji-hand-teleop 2>&1 | grep "ADB watchdog"
```

### ADB Troubleshooting

| Problem | Solution |
|---------|----------|
| `adb devices` shows no device | Is PICO developer mode enabled? Is it a data cable? Confirm USB debugging authorization in the headset |
| `adb reverse --list` is empty | Wait 5 seconds (watchdog cycle), or manually `adb reverse tcp:63901 tcp:63901` |
| `unauthorized` device | Tap "Allow USB debugging" in the PICO headset |
| Cannot connect after PICO unplug/replug | `adb kill-server && sudo adb start-server`, wait for watchdog to recover |

## 6. WiFi Mode (No USB Cable)

PICO also supports WiFi wireless connection (no ADB needed):

1. Connect PC and PICO to the same LAN.
2. In the XRoboToolkit **PC Service** tab, enter the PC's LAN IP (e.g. `192.168.1.100`) instead of `127.0.0.1`; status should read **WORKING**.
3. In the **Pico Motion Tracker** tab, select **Object** (Motion Tracking / independent trackers) and enable **Send** as in the USB workflow.
4. When launching the camera node, the system auto-detects no ADB device and uses WiFi direct connection.

> In WiFi mode, all ADB-related steps are skipped. Video stream connects directly via LAN TCP, no ADB forward needed.
>
> WiFi has higher latency (RTT ~5-15ms vs USB ~1ms); wired mode is recommended.

## 7. FAQ

| Problem | Solution |
|---------|----------|
| Fewer than 4 trackers in PICO Motion Tracker tab | Upgrade PICO OS to >= 5.14 (5.11.x caps at 2 trackers) |
| `Cannot find role mapping for tracker PCxxxx...` log spam | Paste the full SN string into the matching `tracker_sn_<slot>` line in `pico_input.yaml`. See [Configure tracker serial numbers](#configure-tracker-serial-numbers). |
| `Start BodyTracking 0`, but `trackers=0` | `0` is the successful Body API return. Use `tools/pico_uv.sh body` for Full Body skeleton input. The Object / legacy ROS path instead needs **Object** mode and independent tracker SNs. |
| `Waiting for valid Motion Tracker data` | Check PC Service is running, USB reverse port 63901, headset status WORKING, Object mode and Send. Compare the received SNs in the warning with `tracker_sn_*`; all four poses must be valid |
| PC Service status is not `WORKING` | Check the host field is `127.0.0.1` (USB) or the PC LAN IP (WiFi); for USB also verify `adb reverse --list` shows port 63901 |
| Developer Mode toggle missing | Tap Settings -> About this device -> Software version ~7 times; some firmware also requires a PICO developer account |
| PICO Connect fails | Confirm `adb reverse --list` shows port 63901 |
| H.264 no image | Confirm `adb reverse --list` shows 13579, check container logs for `OPEN_CAMERA` |
| Video stream interrupted | System auto-falls back to ROS2-only; reconnect PICO to resume |
| `TCP connect failed` | ADB forward port not established, check USB connection |
| NVENC encoding failure | Auto-falls back to libx264 when container has no GPU, no impact on functionality |
| MANUS Gloves no data | Run `git lfs pull` on host to ensure SDK files are complete |
| `pico_input` initialization timeout | Is PICO XRoboToolkit connected and Send pressed? Check PC-Service logs |

## Further reading

This guide is the single user-facing entry point for the PICO solution. Deeper material lives in the package READMEs:

- [`src/input_devices/pico_input/README.md`](../src/input_devices/pico_input/README.md) — package internals: tracker role table and wearing positions, incremental control, PC-Service `.deb` install on the host (non-Docker), `pico_input.yaml` reference, output topics / TF tree, build & rebuild rules.
- [`src/input_devices/pico_input/ARCHITECTURE.md`](../src/input_devices/pico_input/ARCHITECTURE.md) — coordinate systems (PICO OpenXR -> world -> chest), incremental control derivation, arm-angle geometry, and the full mathematical transform chain. Read this if you're modifying `incremental_controller.py` / `xrobotoolkit_client.py` or chasing a coordinate-frame bug.
