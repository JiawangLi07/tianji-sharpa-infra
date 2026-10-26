# Tianji / Sharpa 工作区维护交接

## 本次整理范围

发布目标：[JiawangLi07/tianji-sharpa-infra](https://github.com/JiawangLi07/tianji-sharpa-infra)，分支 `main`。
原上游历史从 `6478013` 继续保留，没有重置工作区或重写历史。

- 根 README 已改为当前 PICO Object + Tianji/Marvin + MANUS/Sharpa + RealSense episode 主链路的中文入口。
- 原根 README 原样保存为 `docs/wuji-hand-teleop-upstream.md`；旧 ROS 2 / Docker 流程仍可参考。
- 补充递归克隆、Git LFS、editable 安装、外部依赖、本机配置、启动步骤与录制限制。
- `MuJoCo-Marvin` 按当前工作树作为普通源码与模型资源发布，不是旧 HEAD 的 gitlink。
- 清除主入口和 episode 中的真实设备默认值及个人路径；触觉数据缺少本机 SN 时记为 `unknown`。
- 关节反馈测试使用显式 fake SN，覆盖触觉 SN 缺失时的标记行为。
- 补齐缺失配置提示、SDK 路径覆盖和 DISPLAY 的一致处理。
- CAD 导出文件保留原始字节；STEP 按二进制处理，避免巨量文本差异。导入模型沿用原有格式。

## 仓库与本机文件

保留原 `origin`，新增单独的 `publish`：

```text
origin   https://github.com/wuji-technology/wuji-hand-teleop
publish  https://github.com/JiawangLi07/tianji-sharpa-infra
```

三个第三方子模块固定为：

```text
79e5cb8a56e3455515ce1b476e993c764ec58739  XRoboToolkit-Teleop-Sample-Python
95000ed979779c5c7edb6b9d5748d5f40b68fb04  src/wujihandros2
531f6ed4250b475d2e9231f54e988fc9b1c5b4ea  src/wuji-retargeting
```

现有嵌套 `.git` 均保留。当前本机 `MuJoCo-Marvin` 的独立索引仍跟踪
`config/pico_input.yaml`；根发布索引已明确排除该文件。以后整理时不能仅依赖
嵌套仓库的 `git ls-files --cached`，还须用 ignore 规则过滤并审核根索引。

保留但不发布：`.local/pico-teleop.env`、真实 Object tracker YAML、标定、episode、
日志、虚拟环境及 SDK 本机目录。新机器只复制模板填写自己的值。不要删除这些运行资料。

## 离线验证（2026-10-26）

没有启动、连接或使能真机、真手。以下均为软件测试或合成输入：

- MuJoCo 包测试：**76 passed, 1 skipped**。在本机源码和仅含 staged 文件的隔离副本中均通过；隔离副本没有真实 tracker 配置。
- 跳过项为 `tests/test_teleop.py` 中需要 Tianji vendor SDK 的测试。
- 旧 `tools/marvin_sim`：**45 passed**。
- PICO startup 回归：**8 passed**，通过 fake tracker/SDK 测试，不创建 ROS node。
- headless Object synthetic demo：本机运行 10 秒、隔离副本运行 2 秒，均正常退出。
- Shell 语法、缺失配置 helper、diff 空白和本地 Git LFS 对象完整性检查通过。
- staged 审核确认三处 gitlink、MuJoCo 普通文件、模板替代真实配置；未新增 ELF SDK 二进制或凭据。

本机 ROS 的自动 pytest 插件缺少 `lark`，因此验证使用
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`。示例：

```bash
cd MuJoCo-Marvin
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ../.local/marvin-sim-venv/bin/python -m pytest -q -rs
cd ..
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .local/marvin-sim-venv/bin/python -m pytest -q tools/marvin_sim
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  PYTHONPATH="src/input_devices/pico_input:src/output_devices/tianji_world_output${PYTHONPATH:+:$PYTHONPATH}" \
  .venv/bin/python -m pytest -q src/input_devices/pico_input/test/test_tracker_startup.py
.local/marvin-sim-venv/bin/python -m mujoco_marvin.cli sim --demo --headless --duration 10
```

相机测试当前有 Pillow `mode` 参数弃用提示，测试仍通过。

## 部署限制

- `tools/teleop-up.sh` 是总入口。`both` 表示仿真 + 真机；Object 是当前默认链路，Full Body 是独立备选。
- `all`、`arm`、`hand` 和 `recalibrate` 会操作真实设备，不可作为离线冒烟命令。
- 外部 `SHARPA_REPO` 和厂商 SDK 仍需另行准备，当前仓库不能独立复现手链路。
- 安装使用 `pip install -e ./MuJoCo-Marvin` 或 episode extra；当前 wheel 不包含独立运行所需的模型与配置资源。
- 统一 episode 只在 Object 且至少启用一路相机时配置；软件时间戳对齐不是硬件同步。
- Sharpa 关节反馈只做过 fake SDK 测试，未验证真手读取；它是反馈，不是下发命令标签。
- 未录制 MANUS 原始骨架、实际 Sharpa 22 维命令、相机内外参、任务元数据或标定快照。
- 根上游历史及当前树已有 SDK `.so` / `.a` 和 LFS 对象，不能宣称仓库完全不含厂商二进制。
- 模型与 CAD 的来源、专有权利及再分发限制见 `MuJoCo-Marvin/assets/README.md`；根 MIT 不代替这些资源的授权。

## 发布与核对

本次已授权 commit/push。目标在发布前检查为空仓库；始终保留原上游 remote，禁止 force push。
后续可用下列命令核对本地提交与 GitHub 的 `main`，两个 hash 应相同：

```bash
git rev-parse HEAD
git ls-remote publish refs/heads/main
```

GitHub 凭据只使用现有认证设施，不写入仓库。远端已有内容时先检查、整合，不能覆盖。
