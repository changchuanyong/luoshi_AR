"""珞石 AR 运动控制驱动

非实时 NRT（控制器规划轨迹，不依赖 RCI 通道），含两种：
  点对点: automatic+上电; moveAppend/moveStart 发目标点, 轮询 operationState 至 idle
  点动  : manual+上电; startJog 按速率/步长寸动, 步长到位自行停止但必须 stop() 结束 jog 状态
实时 RT/RCI（1kHz 外部闭环）：
  automatic+上电; RtCommandMode; ArRobot 必须显式传本机 IP(空串报 1338 UDP 错误);
  包丢失阈值须在切模式前设置; 生效后 HMI 点动被禁止, 回点动须先退 RT 切 manual;
  不依赖 HMI RCI 使能开关(关着实测可跑, 该开关只约束原 RCI 客户端)
"""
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
    """NRT 点对点：指定关节相对当前角运动 delta_deg 度，等待完成"""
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


def jog_joint(robot, index, step_deg=2.0, rate=0.05, direction=True, timeout=60):
    """NRT 点动：manual 下指定关节寸动 step_deg 度；步长到位自停后仍必须 stop()"""
    ec = {}
    robot.setOperateMode(sdk.OperateMode.manual, ec)
    _ck(ec, "manual")
    robot.setPowerState(True, ec)
    _ck(ec, "power on")
    robot.startJog(sdk.JogOptSpace.jointSpace, rate, step_deg, index, direction, ec)
    _ck(ec, "startJog")
    state = None
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        time.sleep(0.1)
        ec = {}
        state = robot.operationState(ec)
        _ck(ec, "operationState")
        if state == sdk.OperationState.idle:
            break
    robot.stop(ec)
    _ck(ec, "stop")
    if state != sdk.OperationState.idle:
        raise TimeoutError("点动等待超时")


def rci_enter(robot):
    """进入 RCI 实时模式，返回 RT 控制器；构造 ArRobot 时须已显式传本机 IP"""
    ec = {}
    robot.setOperateMode(sdk.OperateMode.automatic, ec)
    _ck(ec, "automatic")
    robot.setRtNetworkTolerance(20, ec)
    _ck(ec, "setRtNetworkTolerance")
    robot.setMotionControlMode(sdk.MotionControlMode.RtCommandMode, ec)
    _ck(ec, "RtCommandMode")
    robot.setPowerState(True, ec)
    _ck(ec, "power on")
    rt_con = robot.getRtMotionController()
    rt_con.setFilterLimit(True, 10)
    return rt_con


def rci_joint_bump(robot, rt_con, q0, index, amp_rad, duration):
    """RCI：指定关节以升余弦走 amp_rad 弧度往返，返回峰值偏差 deg"""
    t0 = time.perf_counter()

    def callback():
        t = time.perf_counter() - t0
        cmd = sdk.JointPosition()
        q = list(q0)
        if t >= duration:
            cmd.joints = q
            cmd.setFinished()
            return cmd
        q[index] += amp_rad * (1 - math.cos(2 * math.pi * t / duration)) / 2
        cmd.joints = q
        return cmd

    rt_con.setControlLoopJoi(callback)
    rt_con.startMove(sdk.RtControllerMode.jointPosition)
    rt_con.startLoop(False)
    peak = None
    while time.perf_counter() - t0 < duration + 0.5:
        if rt_con.hasMotionError():
            raise RuntimeError(f"J{index + 1} 实时运动报错")
        time.sleep(0.05)
        if peak is None and time.perf_counter() - t0 >= duration / 2:
            ec = {}
            q = list(robot.jointPos(ec))[:7]
            _ck(ec, f"J{index + 1} jointPos")
            peak = math.degrees(q[index] - q0[index])
    # 非阻塞循环必须 stopLoop 后才能开始下一段
    rt_con.stopLoop()
    rt_con.stopMove()
    return peak


def rci_exit(robot, rt_con):
    """退出 RCI，恢复 manual+上电（可点动状态）"""
    ec = {}
    try:
        rt_con.stopLoop()
        rt_con.stopMove()
    except Exception:
        pass
    if rt_con.hasMotionError():
        rt_con.automaticErrorRecovery(ec)
    robot.setMotionControlMode(sdk.MotionControlMode.NrtCommandMode, ec)
    robot.setOperateMode(sdk.OperateMode.manual, ec)
    robot.setPowerState(True, ec)