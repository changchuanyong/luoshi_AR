"""珞石 AR 真实运动使能与关节慢速运动（退出仿真+上电跳变+倍率=1）"""
import math
import sys
import time
from pathlib import Path

SDK_ROOT = Path(__file__).resolve().parent.parent.parent / "third_party" / "xcoresdk_python-v0.7.1.ar_14"
sys.path.insert(0, str(SDK_ROOT / "Release" / "linux"))

import xCoreSDK_python as sdk


def _ck(ec, step):
    if ec.get("ec", 0) != 0:
        raise RuntimeError(f"{step}: {ec}")


def prepare(robot):
    # 仿真模式下上电/运动全是空转；退出仿真后必须下电->上电跳变驱动器才真实使能
    ec = {}
    robot.setSimulationMode(False, ec)
    _ck(ec, "setSimulationMode")
    robot.setPowerState(False, ec)
    _ck(ec, "power off")
    time.sleep(1)
    robot.setOperateMode(sdk.OperateMode.automatic, ec)
    _ck(ec, "operate")
    robot.setPowerState(True, ec)
    _ck(ec, "power on")
    robot.setMotionControlMode(sdk.MotionControlMode.NrtCommandMode, ec)
    _ck(ec, "mode")
    # 全局倍率低会把运动压成看不见的爬行，HMI 底栏"程序速度"即此值
    robot.adjustSpeedOnline(1.0, ec)
    _ck(ec, "speed scale")
    time.sleep(1)


def move_joint(robot, index, delta_deg, speed=20, timeout=180):
    ec = {}
    joints = list(robot.jointPos(ec))[:7]
    _ck(ec, "jointPos")
    target = joints[:]
    target[index] += math.radians(delta_deg)
    cid = sdk.PyString()
    robot.moveAppend([sdk.MoveAbsJCommand(target, speed, 0)], cid, ec)
    _ck(ec, "append")
    robot.moveStart(ec)
    _ck(ec, "start")
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        time.sleep(0.3)
        ec = {}
        if robot.operationState(ec) in (sdk.OperationState.idle, sdk.OperationState.unknown):
            return time.monotonic() - t0
    raise TimeoutError("运动等待超时（连接需保持到运动结束）")