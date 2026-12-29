"""乐白夹爪全指令真机验证（协议 V1.5；运动项在前，flash 保存项 --flash 可选最后跑）"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from drivers.lebai_gripper import GRIPPER_ARM_IP, GRIPPER_SLAVE, LebaiGripper

import xCoreSDK_python as sdk

RESULTS = []


def check(name, ok, detail=""):
    RESULTS.append(bool(ok))
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")


def main():
    robot = sdk.ArRobot(GRIPPER_ARM_IP)
    g = LebaiGripper(robot, GRIPPER_SLAVE)
    g.setup_panel()
    check("xPanel 485 初始化", True)

    check("读保存速度 0x9C4B", 0 <= g.speed(save=True) <= 100, f"={g.speed(save=True)}")

    s = g.state()
    check(
        "读状态 0x9C45/46/47/49",
        0 <= s["position"] <= 100 and 0 <= s["torque"] <= 100,
        str(s),
    )

    g.set_force(30)
    check("写力度 0x9C41", True)

    g.set_speed(40)
    check("写速度+读回 0x9C4A", g.speed() == 40, f"={g.speed()}")
    g.set_speed(50)

    g.set_auto_calibrate(False)
    check("关自动找行程(不保存) 0x9C9A=1", True)

    g.calibrate()
    g.wait_done(20)
    check("找行程 0x9C48", g.state()["homed"])

    g.move_to(50)
    p = g.state()["position"]
    check("幅度 50 0x9C40", abs(p - 50) <= 3, f"={p}")

    g.open()
    p = g.state()["position"]
    check("全开", p >= 98, f"={p}")

    g.close(30)
    p = g.state()["position"]
    check("闭合", p <= 2, f"={p}")
    check("空夹 grasped=False", not g.grasped())

    for bad, fn in ((101, g.set_force), (-1, g.move_to), (0, g.set_slave_address)):
        try:
            fn(bad)
            check(f"越界拒绝 {fn.__name__}({bad})", False)
        except ValueError:
            check(f"越界拒绝 {fn.__name__}({bad})", True)

    if "--address" in sys.argv:
        try:
            g.set_slave_address(2)
        except NotImplementedError:
            print("UNSUPPORTED  地址切换 0x9C9B：下发触发重启换地址，驱动禁止随意发送")
        else:
            s = g.state()
            check("改地址 2+读回 0x9C9B", 0 <= s["position"] <= 100, str(s))
            g.set_slave_address(1)
            s = g.state()
            check("恢复地址 1+读回", 0 <= s["position"] <= 100, str(s))
    else:
        print("SKIP  地址切换 0x9C9B（加 --address 查看结论）")

    if "--flash" in sys.argv:
        g.set_speed(60, save=True)
        check("保存速度+读回 0x9C4B", g.speed(save=True) == 60, f"={g.speed(save=True)}")
        g.set_speed(50, save=True)
        check("恢复保存速度=50", g.speed(save=True) == 50)
        g.set_auto_calibrate(False, save=True)
        check("关自动找行程+保存 0x9C9A=2", True)
        g.set_auto_calibrate(True, save=True)
        check("恢复自动找行程+保存(出厂) 0x9C9A=3", True)
        print("NOTE  flash 项已写；若后续运动异常，断电重启夹爪恢复")
    else:
        print("SKIP  flash 保存项 0x9C4B/0x9C9A=2,3（加 --flash 单独测）")

    print(f"\n{sum(RESULTS)}/{len(RESULTS)} 通过")
    sys.exit(0 if all(RESULTS) else 1)


if __name__ == "__main__":
    main()