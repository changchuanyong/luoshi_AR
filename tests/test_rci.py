"""RCI 实时模式测试：左臂各关节小幅度往返运动（复用 drivers.arm_control 的 RCI 路径）"""
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from drivers.arm_control import _ck, rci_enter, rci_exit, rci_joint_bump

import xCoreSDK_python as sdk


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

    rt_con = None
    try:
        rt_con = rci_enter(robot)
        print("已进入实时模式(RCI)，上电完成")
        for i in range(7):
            peak = rci_joint_bump(robot, rt_con, q0, i, math.radians(args.delta_deg), args.duration)
            print(f"J{i + 1}: 峰值偏差 {peak:.2f} deg（目标 {args.delta_deg} deg）")

        ec = {}
        q1 = list(robot.jointPos(ec))[:7]
        _ck(ec, "final jointPos")
        dev = max(abs(a - b) for a, b in zip(q0, q1))
        print(f"回到起点，最大残差 {math.degrees(dev):.3f} deg")
    finally:
        if rt_con is not None:
            rci_exit(robot, rt_con)
            print("已恢复：非实时模式 + manual + 上电")


if __name__ == "__main__":
    main()