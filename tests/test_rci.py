"""RCI 实时模式测试：左臂各关节小幅度往返运动（SDK RtCommandMode）"""
import argparse
import math
import sys
import time
from pathlib import Path

SDK_ROOT = Path(__file__).resolve().parent.parent / "third_party" / "xcoresdk_python-v0.7.1.ar_14"
sys.path.insert(0, str(SDK_ROOT / "Release" / "linux"))

import xCoreSDK_python as sdk


def _ck(ec, step):
    if ec.get("ec", 0) != 0:
        raise RuntimeError(f"{step}: {ec}")


def run_joint(robot, rtCon, q0, index, amp_rad, duration):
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

    rtCon.setControlLoopJoi(callback)
    rtCon.startMove(sdk.RtControllerMode.jointPosition)
    rtCon.startLoop(False)

    peak = None
    while time.perf_counter() - t0 < duration + 0.5:
        if rtCon.hasMotionError():
            raise RuntimeError(f"J{index + 1} 实时运动报错")
        time.sleep(0.05)
        if peak is None and time.perf_counter() - t0 >= duration / 2:
            ec = {}
            q = list(robot.jointPos(ec))[:7]
            _ck(ec, f"J{index + 1} jointPos")
            peak = math.degrees(q[index] - q0[index])
    # 非阻塞循环必须 stopLoop 后才能开始下一段
    rtCon.stopLoop()
    rtCon.stopMove()
    return peak


def main():
    parser = argparse.ArgumentParser(description="RCI 实时模式各关节小幅度往返测试")
    parser.add_argument("--ip", default="192.168.2.161")
    parser.add_argument("--local-ip", default="192.168.2.100")
    parser.add_argument("--delta-deg", type=float, default=2.0)
    parser.add_argument("--duration", type=float, default=2.0)
    args = parser.parse_args()

    robot = sdk.ArRobot(args.ip, args.local_ip)
    ec = {}
    q0 = list(robot.jointPos(ec))[:7]
    _ck(ec, "jointPos")
    print(f"连接 {args.ip}，初始关节角(deg): {[round(math.degrees(q), 2) for q in q0]}")

    rtCon = None
    try:
        robot.setSimulationMode(False, ec)
        _ck(ec, "setSimulationMode")
        robot.setOperateMode(sdk.OperateMode.automatic, ec)
        _ck(ec, "automatic")
        robot.setRtNetworkTolerance(20, ec)
        _ck(ec, "setRtNetworkTolerance")
        robot.setMotionControlMode(sdk.MotionControlMode.RtCommandMode, ec)
        _ck(ec, "RtCommandMode")
        robot.setPowerState(True, ec)
        _ck(ec, "power on")
        print("已进入实时模式(RCI)，上电完成")

        rtCon = robot.getRtMotionController()
        rtCon.setFilterLimit(True, 10)
        amp = math.radians(args.delta_deg)
        for i in range(7):
            peak = run_joint(robot, rtCon, q0, i, amp, args.duration)
            print(f"J{i + 1}: 峰值偏差 {peak:.2f} deg（目标 {args.delta_deg} deg）")

        ec = {}
        q1 = list(robot.jointPos(ec))[:7]
        _ck(ec, "final jointPos")
        dev = max(abs(a - b) for a, b in zip(q0, q1))
        print(f"回到起点，最大残差 {math.degrees(dev):.3f} deg")
    finally:
        if rtCon is not None:
            try:
                rtCon.stopLoop()
                rtCon.stopMove()
            except Exception:
                pass
            if rtCon.hasMotionError():
                rtCon.automaticErrorRecovery(ec)
        robot.setMotionControlMode(sdk.MotionControlMode.NrtCommandMode, ec)
        robot.setOperateMode(sdk.OperateMode.manual, ec)
        robot.setPowerState(True, ec)
        print("已恢复：非实时模式 + manual + 上电")


if __name__ == "__main__":
    main()