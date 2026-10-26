# Tianji / Sharpa 遥操与 Episode 数采

本工作区用于搭建 **PICO + Tianji/Marvin 双臂 + MANUS 手套 + Sharpa Wave 双手 + MuJoCo + RealSense** 遥操与 episode 数据采集链路。当前默认路径是 PICO **Object 模式四 tracker**；五点 Full Body 是独立的备选输入路径，不是默认流程。

这是面向研发和联调的工作区，不是开箱即用的发行版。厂商 SDK、设备配置和外部 Sharpa 工程需要单独准备；部署者应完成自己的仿真、真机和数据质量验证。

> **安全警告**
>
> - `tools/teleop-up.sh all` 和 `arm` 会连接并使能真实设备；`hand` 也会启动手部控制并尝试使能 Sharpa。`recalibrate` 成功后会自动接上真机双臂。
> - 真机前必须清场，确认急停可用，采用低速/小动作，并先在纯仿真中验证方向、home 姿态和工作空间。不要让人员处于机械臂或灵巧手运动范围内。
> - `both` 表示 **MuJoCo 仿真 + 真机双臂同时输出**，不表示 Full Body。
> - 停止优先使用 `tools/teleop-up.sh stop`，让臂链路收到 SIGINT 并正常释放机器人。不要对遥操或 MANUS client 使用 SIGKILL。

## 链路概览

```text
默认 Object 臂链路
PICO 头显 + 4 个 Motion Tracker
  → XRoboToolkit / PICO PC Service
  → tracker 相对位姿 + 持久方向标定
  → MuJoCo Marvin 双臂 IK
  → 仿真，或 Tianji SDK 真机，或 both（两者同时）

手链路
左右 MANUS 手套
  → 外部 Sharpa MANUS client + 重定向
  → Sharpa Wave 双手
Sharpa Pilot 触觉 PUB → 外部触觉反馈桥 → MANUS 振动

统一 episode（Object 且启用至少一路 RealSense）
C 键 / 相机窗口按钮
  → 所有相机 RGB + depth + 时间戳
  → PICO/双臂状态 HDF5 + Sharpa 关节反馈 + Sharpa 触觉
  → manifest.json
```

主双链路不需要 ROS 2。原 Wuji Glove / Wuji Hand 的 ROS 2、Docker 和 Monitor 流程已完整归档到 [上游 README](docs/wuji-hand-teleop-upstream.md)，不要与当前默认链路混用。

## 目录

- `tools/teleop-up.sh`：当前双链路总入口。
- `MuJoCo-Marvin/`：独立 Python 包，包含 MuJoCo 模型、PICO Object/Full Body 输入、IK、Tianji 后端、RealSense 与 episode 录制。
- `MuJoCo-Marvin/scripts/pico-teleop-local.sh`：本机 PICO/SDK/venv 启动器。
- `tools/pico-teleop.env.example`：机器相关环境变量模板。
- `MuJoCo-Marvin/config/pico_input.yaml.template`：Object tracker 配置模板。
- `Marvin/`、`MuJoCo-Marvin/assets/`：机械臂模型与相关素材；再分发限制见下文。

## 准备环境

### 克隆工作区

安装 Git 和 Git LFS，然后递归克隆第三方子模块：

```bash
git lfs install
git clone --recurse-submodules https://github.com/JiawangLi07/tianji-sharpa-infra.git
cd tianji-sharpa-infra
git submodule update --init --recursive
git submodule foreach --recursive 'git lfs pull'
```

`XRoboToolkit-Teleop-Sample-Python`、`src/wujihandros2` 和 `src/wuji-retargeting` 固定为各自上游提交；后者含 LFS 资源及下级子模块。`MuJoCo-Marvin` 作为普通源码随本仓库发布，不需要另行克隆。

### Python 与数采依赖

在工作区根目录创建独立虚拟环境并安装本地包：

```bash
python3 -m venv .local/marvin-sim-venv
.local/marvin-sim-venv/bin/python -m pip install -e ./MuJoCo-Marvin
```

使用 editable 安装，让模型与配置从工作区读取；当前不提供包含这些资源的独立 wheel。纯仿真核心不需要 ROS 2。RealSense/episode 录制可改装 `.local/marvin-sim-venv/bin/python -m pip install -e './MuJoCo-Marvin[episode]'`，其中包括 `pyrealsense2`、`imageio`、`imageio-ffmpeg`、`Pillow`、`h5py` 和 `pyzmq`；方向标定及相机窗口使用 tkinter（Debian/Ubuntu 通常为 `python3-tk`）。

### 厂商软件与外部工程

以下组件不包含为可直接安装的一体化依赖：

- **PICO**：XRoboToolkit、PICO PC Service，以及与 Python 匹配的 PICO SDK/prebuilt 库。本机启动器默认从工作区的 `.local/pico-service/` 和 `src/input_devices/pico_input/prebuilt/x86_64/` 查找，可用对应环境变量覆盖。
- **Tianji/Marvin**：与控制柜固件匹配的 Tianji SDK。启动器默认探测 `.local/marvin-sdk-vendor/`，也可用 `MARVIN_SDK_DIR` 指定。
- **Sharpa**：Sharpa Wave SDK、Sharpa Pilot。
- **外部 Sharpa 工程**：用 `SHARPA_REPO` 指向包含定制 MANUS client、重定向代码及 `teleop/standalone_haptic_feedback.py` 的检出。总入口会调用其中的 client，并传入双手套 ID；它不是本仓库内的子模块。

### 本机配置

不要提交真实 IP、序列号、手套 ID 或个人绝对路径。复制模板后只修改本机文件：

```bash
cp tools/pico-teleop.env.example .local/pico-teleop.env
cp MuJoCo-Marvin/config/pico_input.yaml.template \
   MuJoCo-Marvin/config/pico_input.yaml
```

Object 模式必须在 YAML 中填写四个互不相同的 tracker SN。支持两种布局：

- `left/right_wrist + left/right_arm`：腕部 + 上臂 tracker，上臂提供肘部方向提示。
- `left/right_wrist + left/right_wrist_aux`：每条前臂两个约 180° 相对的 tracker，用于遮挡冗余；此时删除或注释 `*_arm` 项，只保留要求的四个 SN 键。

总入口及其启动的进程需要同一组环境变量。启动前在**当前 shell** 导出本机配置：

```bash
set -a
source .local/pico-teleop.env
set +a
```

常用变量如下；Sharpa/MANUS 字段以 `tools/pico-teleop.env.example` 的当前模板为准。

| 变量 | 用途 |
| --- | --- |
| `TIANJI_ROBOT_IP` | Tianji 控制柜地址；`arm`/`all` 真机输出必需 |
| `SHARPA_REPO` | 外部 Sharpa/MANUS 工程根目录 |
| `SHARPA_LEFT_IP`、`SHARPA_RIGHT_IP` | 双手网络预检地址 |
| `SHARPA_LEFT_SN`、`SHARPA_RIGHT_SN` | Sharpa 设备序列号，用于使能、触觉桥和关节反馈 |
| `MANUS_LEFT_ID`、`MANUS_RIGHT_ID` | 传给外部 MANUS client 的左右手套 ID |
| `PICO_TRANSPORT` | `usb`（默认）或 `wifi` |
| `PICO_PC_IP` | WiFi 模式下手显连接的 PC 地址 |
| `WRIST_CAMERA`、`MAIN_CAMERA`、`WRIST2_CAMERA` | 对应 RealSense 开关，`1` 启用，默认关闭 |
| `WRIST_CAMERA_SN`、`MAIN_CAMERA_SN`、`WRIST2_CAMERA_SN` | 各机位序列号；多相机建议明确指定，避免自动分配错机位 |
| `SHARPA_HAPTIC_PY` | 触觉解码脚本；便携配置应指向 `$SHARPA_REPO/teleop/standalone_haptic_feedback.py` |
| `SHARPA_SDK_PY` | Sharpa Python SDK 目录；仅非默认安装位置需要覆盖 |

## 先验证纯仿真

不连接 PICO 或机械臂的合成 Object 输入：

```bash
.local/marvin-sim-venv/bin/python -m mujoco_marvin.cli sim --demo --duration 10
```

接入真实 tracker 后，使用本机启动器做 Object 仿真；首次运行会进入方向标定，之后进入仿真遥操：

```bash
MuJoCo-Marvin/scripts/pico-teleop-local.sh calibrate
# 已有有效方向标定时：
MuJoCo-Marvin/scripts/pico-teleop-local.sh sim
```

`sim` 只驱动 MuJoCo；`arms` 只驱动真机；`both` 同时驱动二者。更多 CLI 和 SDK 说明见 [MuJoCo-Marvin/README.md](MuJoCo-Marvin/README.md)。

## 默认双链路操作

### 头显与 Sharpa Pilot

1. USB 模式连接头显，在 XRoboToolkit 中 **Connect `127.0.0.1`**；WiFi 模式设置 `PICO_TRANSPORT=wifi`，并连接本机 `PICO_PC_IP`。
2. 打开 **Motion Tracker → Object → Send**。Full Body 页面的 Send 不能替代 Object 数据。
3. USB 模式由脚本维护 `adb reverse tcp:63901 tcp:63901`；头显睡眠或重插后仍应检查 tracker 数据是否恢复。
4. 两只 MANUS 手套都保持开机，在 Sharpa Pilot 中将左右手控制源都设为 **Glove**。

### 总入口

```bash
tools/teleop-up.sh status        # 查看组件状态，不启动设备
tools/teleop-up.sh hand          # 仅 MANUS → Sharpa 手链路
tools/teleop-up.sh arm           # 仅 PICO → MuJoCo + Tianji 真机双臂
tools/teleop-up.sh all           # 预检后启动手、臂双链路
tools/teleop-up.sh stop          # 优雅停止
tools/teleop-up.sh recalibrate   # 重做 Object 方向标定，成功后自动启动真机臂链路
```

主要日志为 `/tmp/teleop-real.log`、`/tmp/manus-client.log`、`/tmp/retargeting.log` 和 `/tmp/haptic-bridge.log`。启动真机前再次确认清场、急停和低速验证均已完成。

### 运行按键

在 MuJoCo 窗口中：

| 按键 | Object 模式行为 |
| --- | --- |
| `Space` | 暂停并保持当前命令；恢复时经过倒计时重新采集参考姿态 |
| `R` | 双臂回 home，随后重新采集参考 |
| `E` | 开关肘部零空间引导 |
| `C` | 启用相机时，统一开始/停止一个 episode；也可用相机窗口按钮 |

启动后默认有 5 秒参考姿态倒计时。以下三者不是同一项标定：

- **Object 方向持久标定**：通过前/左/上运动求坐标变换，默认保存到进程当前目录下的 `.local/pico-axis-calibration.json`；操作者改变朝向时用 `recalibrate` 重做。
- **启动/恢复倒计时参考**：每次启动、恢复或回 home 后建立相对遥操参考，不替代方向标定。
- **MANUS `.mcal`**：外部 MANUS/Sharpa 手链路的手套标定，与上述两项无关。

## RealSense 与 Episode 数据

### 开始与停止录制

统一 episode 仅在 **Object 模式且至少启用一路相机** 时配置。相机启动后默认不录制；确认所有画面都有新帧，再按 `C`。同一动作会统一起停所有已启用机位及 HDF5 流。任一相机帧过期时，录制会拒绝开始，而不是生成缺相机的静默数据段。

默认输出根目录是**启动遥操进程的当前工作目录**下的 `.local/episodes/`。总入口从工作区根目录启动时，通常得到：

```text
.local/episodes/episode_000N/
├── manifest.json
├── robot_states.h5
├── wrist/                  # 启用该机位时
│   ├── color_take001.mp4
│   ├── timestamps_take001.jsonl
│   └── depth/depth_*.png
├── main/                   # 可选
└── wrist2/                 # 可选
```

每次 `C` 开始会选择下一个未使用的四位编号，停止时关闭文件并写 manifest。每路 RealSense 包含：

- RGB MP4，默认 30 fps；
- 16-bit depth PNG，默认 10 Hz，数值单位为 mm；
- 时间戳 JSONL，包含 wall-clock 与 monotonic 时间，以及对应深度帧路径。

`robot_states.h5` 的流位于：

| HDF5 路径 | 内容 |
| --- | --- |
| `robot_state/pico_teleop` | 帧号、双臂 14 维 `command_rad`、tracker 位姿、仿真 TCP；真机后端存在时另含左右臂实际关节角 |
| `robot_state/sharpa_joints` | 左右 Sharpa 各 22 维关节**反馈** `left_rad`/`right_rad`，单位弧度 |
| `robot_state/sharpa_tactile/<key>` | 各触觉键的力向量、手别、手指与设备序列号 |

各组包含 `sys_time_ns` 和 `field_order`；`manifest.json` 记录起止时间、相机帧数/深度帧数，以及 `robot_rows`、`tactile_rows`、`sharpa_joint_rows` 等行数。

Sharpa 关节流通过独立 SDK 线程**只读反馈**，尚未经过真实 Sharpa 手验证。可将 `SHARPA_JOINT_AUTO=0` 关闭该线程。触觉流依赖 Pilot PUB 和外部解码脚本；缺失时会告警，不能保证每段都有全部流。采集后必须检查 manifest、实际文件和 stream 行数。

### 对齐与当前缺口

所有流使用软件采集时间戳，通过共同 monotonic 时钟做离线对齐，同时保留 wall-clock；**这不是硬件同步，也不保证固定延迟或严格同帧对应**。

当前 episode **不包含**：MANUS 原始骨架、下发到 Sharpa 的实际 22 维命令、相机内参/外参、任务元数据或标定快照。`sharpa_joints` 是反馈，不能当作动作标签；下游训练或复现前需补充所需元数据并验证时间对齐。

## 备选：五点 Full Body

Full Body 使用头显、左右脚踝 tracker 和双手柄，经 PXREA SDK 输出 24 节点骨架。它是独立输入路径，不读取 Object tracker SN 或 Object 方向标定，也不属于 `teleop-up.sh` 的默认双链路。

头显完成身体标定后，在 XRoboToolkit 选择 **Full Body → Send**：

```bash
MuJoCo-Marvin/scripts/pico-teleop-local.sh preview
MuJoCo-Marvin/scripts/pico-teleop-local.sh pico
MuJoCo-Marvin/scripts/pico-teleop-local.sh pico --demo --duration 10
```

`pico`/`body` 是 Full Body 仿真遥操，`preview` 是只读骨架预览。不要把这里的 `pico` 与默认 Object 的 `sim` 混为一谈。统一 RealSense episode 当前由 Object 主循环管理。

## 排查与停止

- **没有 tracker 数据**：确认 PC Service 的 63901 端口、Object + Send、USB adb reverse 或 WiFi 地址；查看 `/tmp/teleop-real.log`。
- **方向不对**：先停止真机，使用 `recalibrate` 重做方向标定并先在仿真确认。该命令成功后会自动启动真机臂链路。
- **MANUS client 退出**：确认 dongle、双手套均已开机且未休眠，并检查手套 ID 与 `.mcal`。避免 SIGKILL；必要时按厂商流程恢复 dongle。
- **无法开始 episode**：检查相机窗口是否有新帧、RealSense 是否稳定使用 USB 3.x、序列号是否分配正确。
- **关节或触觉为空**：检查 Sharpa SDK、双手 SN、Pilot、外部解码脚本和对应日志；不要把缺失流默认为有效零值。

```bash
tools/teleop-up.sh status
tools/teleop-up.sh stop
```

## 许可证、素材与致谢

代码仓库根 [LICENSE](LICENSE) 为 MIT；`vendor/` 等第三方目录保留各自许可证，不能一概按根许可证处理。

- 原项目：Wuji Hand Teleop；原 Wuji Glove / ROS 2 文档见 [归档](docs/wuji-hand-teleop-upstream.md)。
- 映射/IK 设计部分参考 [XRoboToolkit Teleop Sample](https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python)（MIT）。
- PICO vendor 来源包括 [XRoboToolkit-PC-Service](https://github.com/XR-Robotics/XRoboToolkit-PC-Service)（Apache-2.0）和 [XRoboToolkit-PC-Service-Pybind](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind)（MIT）。
- Tianji Arm controller 基于 [TJ_FX_ROBOT_CONTRL_SDK](https://github.com/cynthia-you/TJ_FX_ROBOT_CONTRL_SDK)。
- 相关开源项目：[wuji-retargeting](https://github.com/wuji-technology/wuji-retargeting)、[wujihandros2](https://github.com/wuji-technology/wujihandros2)。
- StereoVR stereo vision module：Liang ZHU。

Marvin/Tianji CAD、Wuji hand description 及其他厂商素材可能具有独立权利限制；来源见 [MuJoCo-Marvin/assets/README.md](MuJoCo-Marvin/assets/README.md)。**公开再分发前，发布者必须自行确认相应授权；根 MIT 许可证不自动授予这些 CAD/网格或厂商 SDK 的再分发权。**
