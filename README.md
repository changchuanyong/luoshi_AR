# ar_project — 珞石 AR 双臂控制

基于珞石 xCore Python SDK（v0.7.1.ar_14）的 AR10 双臂（7 轴协作臂）二次开发项目，含乐白 LMG-90 夹爪驱动（末端 xPanel RS485 透传，协议 V1.5）与 RCI 实时控制测试。

> **安全警告：本项目直接控制真实机械臂。** 运行任何运动/夹爪脚本前确认现场安全、急停可达。`examples/` 下脚本一运行就动真机，无 dry-run 模式。

## 目录结构

```
ar_project/
├── src/
│   ├── main.py               # 双臂只读连接与状态读取（安全，可常跑）
│   └── drivers/
│       ├── arm_control.py    # 真实运动使能 + 单关节慢速运动（NRT）
│       └── lebai_gripper.py  # 乐白夹爪驱动 + CLI（status/init/open/close）
├── examples/
│   ├── example_rci.py           # RCI 实时模式各关节小幅度往返示例
│   └── example_lebai_gripper.py # 夹爪全指令真机示例
├── third_party/              # xCore Python SDK（git 忽略，需自备，见下）
└── .gitignore
```

## 环境要求

- Linux x86_64（Ubuntu 18.04+），Python 3.8–3.13（本机 3.12 验证）
- xCore 控制器版本 ≥ v3.2.1
- SDK 不入仓库：将 `xcoresdk_python-v0.7.1.ar_14` 解压目录放到 `third_party/` 下（厂商随附 zip），无需 pip 安装

## 网络约定

| 节点 | IP |
|---|---|
| 左臂控制器 | 192.168.2.161 |
| 右臂控制器 | 192.168.2.160 |
| 本机网卡 | 192.168.2.100 |

**实时模式（RCI）必须显式传本机 IP**：`ArRobot(ip, local_ip)` 空串会报 `1338 Failed to open UDP socket`；非实时模式可省略。

## 快速开始

```bash
# 只读：双臂关节角 / TCP 位姿
python3 src/main.py
python3 src/main.py --left-ip 192.168.2.161 --right-ip 192.168.2.160

# 夹爪 CLI（真机动作）
python3 src/drivers/lebai_gripper.py status
python3 src/drivers/lebai_gripper.py open
python3 src/drivers/lebai_gripper.py close --force 30

# RCI 实时示例：左臂 7 关节各 2° 往返，结束自动恢复 manual+上电
python3 examples/example_rci.py --delta-deg 2 --duration 2

# 夹爪全指令示例（--flash / --address 为可选项，默认跳过）
python3 examples/example_lebai_gripper.py
```

## 控制模式说明

- **NRT（非实时）**：`arm_control.prepare()` 使能顺序：退出仿真 → 下电 → 上电（跳变才真实使能）→ automatic → `NrtCommandMode` → 倍率 1.0。仿真模式下上电/运动全空转。
- **RT/RCI（实时）**：`setRtNetworkTolerance(20)` 须在切 `RtCommandMode` 前调用（Linux 建议 ≥20，HMI 默认 0 过严）；RCI 只在**自动模式+上电**后生效，生效后 HMI 点动/拖动被禁止，属正常。
- SDK 内部单位为**弧度/米**，显示换算 deg/mm。
- 错误检查约定：API 传入 `ec={}`，调用后 `ec["ec"] != 0` 即失败。

## 已知限制

- AR 不支持 `setxPanelRS485`（-290）：末端供电/485 模式须在 RobotAssist 的 xPanel 页设置并保存。
- 夹爪从站地址两臂均已写 flash 为 2；地址命令会触发夹爪重启，驱动禁止下发（`set_slave_address` 抛 NotImplementedError）。
- SDK 切过 `RtCommandMode` 后原 RCI 客户端被占用：须切回非实时并调 `useRciClient(true)`（仅 C++ SDK 提供）。
- `examples/example_lebai_gripper.py` 无 argparse，带任何参数都会直接跑真机。

## 参考

- 网络与 RCI 配置：[config.yaml](config.yaml)
- xCore SDK 在线文档：https://docs.rokae.com/docs/SDK/cpp
- 随附手册：AR10 硬件安装、xCore 控制系统使用手册 V3.2、末端透传使用手册（见上级目录 `ar机械臂/`）