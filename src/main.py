import argparse
import math
import sys
from pathlib import Path

SDK_ROOT = Path(__file__).resolve().parent.parent / "third_party" / "xcoresdk_python-v0.7.1.ar_14"
sys.path.insert(0, str(SDK_ROOT / "Release" / "linux"))

import xCoreSDK_python as sdk

LEFT_IP = "192.168.2.161"
RIGHT_IP = "192.168.2.160"


def check(ec, step):
    if ec.get("ec", 0) != 0:
        raise RuntimeError(f"{step} 失败: {ec}")


def read_arm(name, ip, local_ip):
    robot = sdk.ArRobot(ip, local_ip)
    ec = {}

    joints = robot.jointPos(ec)
    check(ec, f"{name} jointPos")
    pos = robot.posture(sdk.CoordinateType.endInRef, ec)
    check(ec, f"{name} posture")

    print(f"[{name} {ip}]")
    print("  关节角(deg):", [round(math.degrees(q), 3) for q in joints[:7]])
    print("  TCP 位置(mm):", [round(v * 1000, 3) for v in pos[:3]])
    print("  TCP 姿态(deg):", [round(math.degrees(v), 3) for v in pos[3:]])


def main():
    parser = argparse.ArgumentParser(description="双臂 AR 连接与状态读取（只读，不下发运动）")
    parser.add_argument("--left-ip", default=LEFT_IP, help="左臂控制器 IP")
    parser.add_argument("--right-ip", default=RIGHT_IP, help="右臂控制器 IP")
    parser.add_argument("--local-ip", default="", help="本机网卡 IP，可省略")
    args = parser.parse_args()

    failed = False
    for name, ip in (("左臂", args.left_ip), ("右臂", args.right_ip)):
        try:
            read_arm(name, ip, args.local_ip)
        except Exception as e:
            failed = True
            print(f"[{name} {ip}] 错误: {e}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()