# PICO Full Body：代码入口与接入说明

2026-09-27。已完成 PC 端代码接入；按本次要求未启动窗口、未连接头显或机械臂，
未新增或运行测试。只完成 Python AST、Shell 语法及 diff 空白检查。
设备侧数据、可视化运行与硬件动作仍待联调，不能将本页当作运行验证结论。

## 1. 已实现的代码

| 模块 | 内容 |
| --- | --- |
| `tools/marvin_sim/body_input.py` | 直接接收 PXREA SDK 原子 JSON 回调；独立 Body 序号、时间戳、节点完整性；录制回放与合成 demo |
| `tools/marvin_sim/body_retarget.py` | 肩中点参考、前左上坐标、躯干 yaw 随动 / 固定模式、双腕相对位姿及双肘引导；跳变和骨长检查 |
| `tools/marvin_sim/input_state.py` | 输入新鲜度、质量状态、预测时长、暂停与显式恢复 |
| `tools/marvin_sim/body_teleop.py` | 共享 IK 调度、sim/robot/both、R 复位、空格离合、JSONL 控制文件、自动录制 |
| `tools/marvin_sim/body_view.py` | 24 节点骨架、肩肘腕坐标轴与机械臂同时显示 |
| `tools/marvin_sim/hand_input.py` | 消费一次重定向的手指目标，限位/限速后共享给仿真与真手 |
| `src/input_devices/pico_input/config/pico_body.yaml` | Body 独立配置 |
| `src/controller/controller/wujihand_node.py --targets-only` | 只发布手指目标，不创建真手命令接口 |
| `wuji_hand_targets.launch.py` / `wuji_hand_drivers.launch.py` | 手套重定向与真手驱动分别启动 |

原 Object 模式仍为 `tools/pico_uv.sh sim` 默认输入。
Body 使用同一个 `MarvinTeleop` 求解器、同一个最新机械臂 URDF、同一个 home 配置及
`TianjiJointBackend`。新增手指时模型有 54 个运动关节，但天机后端只接收按名称提取的
14 个机械臂角度；后端对长度和有限值再校验。

## 2. 启动命令

下面命令已接入启动脚本，但本次没有执行它们。

```bash
# 只读全身骨架预览，保持机械臂在 home。
tools/pico_uv.sh body-preview

# Body 输入控制双臂仿真；不使用四个 Object tracker 的 SN。
tools/pico_uv.sh body
# 等价：
tools/pico_uv.sh sim --input-source body

# 完整骨架开始接收后准备 5 秒，再录制 30 秒并退出。
tools/pico_uv.sh body --ref-delay 5 --live-duration 30

# 明确标记的合成骨架演示，不连接 PICO 或机械臂。
tools/pico_uv.sh body --demo --duration 15

# Body JSONL 记录回放；仅仿真，保持原始输入的时间顺序。
tools/pico_uv.sh body --replay .local/body-recordings/<record>.jsonl
```

默认每次写入独立的 `.local/body-recordings/<日期时间>.jsonl`。
`--record /path/new.jsonl` 可指定文件；已存在文件拒绝覆盖。
Body 模式不读取 Object 的方向标定；会保存本次参考到 `.local/pico-body-reference.json`，
下次启动仍采集新参考。

同一 SDK 原子回调包含完整 `Body.joints` 时才算一个 Body 包。Head / Controller 包不会
刷新 Body 新鲜度。若有 Body 时间戳，重复时间戳超过 250 ms 也会保持。
无 Body 时间戳时只能证明 Body 载荷被再次收到；位置/姿态停更提示仍显示，不能把载荷到达等同于定位有效。

### 头显准备

官方 Body 配置：头显、左右脚踝 tracker、双手柄；完成身体标定，XRoboToolkit 选择
Full Body 并启用 Send。PC Service 和 USB `adb reverse tcp:63901 tcp:63901` 沿用原流程。
独立 Object tracker 数据不会自动转换为 Body 骨架。

## 3. 控制与坐标

- **R**：双臂平滑回到选择的 home，再等待 5 秒采集参考。手指不回零。
- **空格**：暂停；再按一次开始等待和重新记录参考，机器人从当前姿态接续。
  暂停也可中止 R 的回 home 动作。
- **E**：开启 / 关闭肘部零空间引导。
- 缺帧、源明确无效、位置突变或骨长异常后保持。已经接合过的遥操不会自动恢复；
  按空格恢复或 R 回 home。
- 默认身体原点为肩中点，Y 指向人体左肩，Z 为配置的向上轴，X = Y × Z；
  头部四元数不参与身体方向。
- `raw_up_axis` 默认 `[0,1,0]`，需用实际 Full Body 数据核实。
- `orientation_joint: wrist` 默认使用 20/21 节点的姿态，可改为 `hand` 使用 22/23。
  当前 APK 的骨段四元数约定需要接收真数据后确认。
- 位置使用腕部相对胸口增量。`--body-scale` 或配置 `scale` 设置比例；
  同样支持非默认 `--scale`，显式 `--body-scale` 优先。
- 肘部采用胸部坐标下的位置增量，默认增益 0.35；预测状态临时关闭肘引导。
  肘平面与机器人段长的进一步重定向仍是后续优化项。

Body 控制按实际 `dt` 限速，默认关节速度 60°/s、回 home 30°/s、单步时间最多 40 ms。
周期按截止时间调度。名义 90 Hz 不代表实测可达；运行记录应据实统计。

### 无窗口 / 脚踏控制接入

使用 `--control-file .local/body-control.jsonl`。程序忽略启动前已有的行，
运行期间接收追加的 JSON 行：

```json
{"action":"pause"}
{"action":"resume"}
{"action":"reset"}
{"action":"stop"}
```

这是本机接口，脚踏适配进程可追加行；脚踏硬件本身的驱动未在本次实现。
没有窗口的 `--backend robot` 也可通过此文件恢复，避免进入 HOLD 后没有操作入口。

## 4. 真机质量门控与源协议

已实现真机输出路径，但默认只有**源明确提供有效性且完整骨架通过校验**后才连接机械臂。
启动 home 仍使用实际关节反馈确认；R 复位新增反馈误差不超过 2° 的确认，超时则结束会话。

```bash
# 待设备联调与源状态接入后使用；本次未执行。
tools/pico_uv.sh both --input-source body --robot-ip <实际控制器地址>
tools/pico_uv.sh arms --input-source body --robot-ip <实际控制器地址> \
  --control-file .local/body-control.jsonl
```

当前原生 `Body` JSON 没有在本项目中核实过的测量/预测有效性字段，接收端显示 `UNKNOWN`。
UNKNOWN 可用于仿真观察，不连接真机。源码没有提供把 UNKNOWN 强行标为有效的参数。

支持一个**本项目定义的**发送端扩展，放在同一 `Body` 对象中：

```json
{
  "timeStampNs": 123456789,
  "len": 24,
  "joints": ["这里应为 24 个包含 p 字段的节点对象"],
  "teleop_tracking": {
    "schema_version": 1,
    "calibrated": true,
    "state": "TRACKING"
  }
}
```

`state` 可为 TRACKING / PREDICTED / INVALID；前两者还要求 `calibrated: true`。
这是待 Unity 发送端对接的协议，**不是声称 PICO 当前 APK 已有这些字段**。
发送端必须把实际确认过的源状态映射到该扩展；不能硬编码 TRACKING。
现有仓库未包含 Unity 客户端源码，此处没有修改或生成 APK。

预测状态最多允许 250 ms，且不能用于采集新参考；超时保持并等待显式恢复。
接入以后还需核实这些预测是否对应真正的 Body 腕部补偿，而非仅 Avatar 层的外观重建。

## 5. 手套与可动手指

新增手指模型保持原 URDF 的 20 关节/手、关节范围与惯量；仍用于运动学显示。
模型与手部硬件的动力学、碰撞和实际安装精度未验证。

### 编译安装新的 ROS launch 文件

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src \
  --packages-select controller wujihand_output wuji_teleop_bringup
source install/setup.bash
```

### 纯仿真手指

```bash
# 终端 1：手套重定向，仅发布语义目标。
ros2 launch wuji_teleop_bringup wuji_hand_targets.launch.py

# 终端 2：Body + 可动手指模型。
tools/pico_uv.sh body --hand-input ros
```

手套来源仍由 `wujihand_ik.yaml::input_source` 决定；MANUS 输入需要
`start_manus:=true`，Wuji Glove 直接使用进程内现有 SDK。
若使用新建命令入口但未安装 launch 文件，也可各起一个已有 controller executable：

```bash
ros2 run controller wujihand_controller --side left --targets-only
ros2 run controller wujihand_controller --side right --targets-only
```

目标话题：`/teleop/left_hand/joint_targets`、`/teleop/right_hand/joint_targets`。
消息为带源端时间戳的 `sensor_msgs/JointState`，位置单位弧度；按五指、每指四关节排列，
并附带 `left_finger1_joint1` 等显式名称。

### 真手驱动单独接入

```bash
# 此命令会连接真手；本次未执行。Body Bridge 是唯一关节命令发布者。
ros2 launch wuji_teleop_bringup wuji_hand_drivers.launch.py
tools/pico_uv.sh both --input-source body --hand-input ros --robot-ip <实际控制器地址>
```

此路线不要同时运行原 `wuji_teleop_hand.launch.py`，因为它会直接发布真手命令，
绕过 Body 离合和输入状态。新 drivers launch 固定命名空间为 `left_hand` / `right_hand`，
与桥接器一致；关节反馈用于首次命令对齐，缺反馈或反馈超模型范围时不发该手新命令。

手指目标过期后保持最后目标，恢复要求新目标；Body 暂停同时暂停手指跟随。
两个后端消费同一份限位、限速后的目标。真实硬件内部滤波和跟随误差仍需独立测量。

## 6. 尚待联调的范围

1. 真实 `Body` 载荷的坐标、24 节点有效性、骨段旋转及时间戳行为。
2. 实际遮挡时原始 Body 是否持续给出有效腕部位置；本代码不会生成不存在的预测。
3. Unity 发送端的追踪质量扩展；在此之前真机模式按设计等待。
4. 手柄与手套的佩戴和骨架偏移、真机与模型零位、动态手指模型运行。
5. 无头显 demo、回放、控制状态和后端一致性的运行验证。

本次按“先写好代码”完成实现和静态检查，未声称上述项目已通过。
