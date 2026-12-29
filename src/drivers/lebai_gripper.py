"""乐白 LMG-90 夹爪驱动（珞石 AR 末端 xPanel RS485 透传，协议 V1.5）"""
import argparse
import sys
import time
from contextlib import contextmanager
from pathlib import Path

SDK_ROOT = Path(__file__).resolve().parent.parent.parent / "third_party" / "xcoresdk_python-v0.7.1.ar_14"
sys.path.insert(0, str(SDK_ROOT / "Release" / "linux"))

import xCoreSDK_python as sdk

REG_POSITION = 0x9C40
REG_FORCE = 0x9C41
REG_CUR_POS = 0x9C45
REG_CUR_TRQ = 0x9C46
REG_DONE = 0x9C47
REG_HOME = 0x9C48
REG_NOT_HOMED = 0x9C49
REG_SPEED = 0x9C4A
REG_SPEED_SAVE = 0x9C4B
REG_AUTO_HOME = 0x9C9A
REG_SLAVE_ADDR = 0x9C9B

GRIPPER_ARM_IP = "192.168.2.160"
# 验证期间地址写已存 flash，重启后两臂夹爪均在 2；地址命令会触发重启，禁止再改
GRIPPER_SLAVE = 2


def _pct(value):
    value = int(value)
    if not 0 <= value <= 100:
        raise ValueError(f"参数超出 0-100: {value}")
    return value


class LebaiGripper:
    def __init__(self, robot, slave=1):
        self._robot = robot
        self._slave = slave

    @staticmethod
    def _check(ec, step):
        if ec.get("ec", 0) != 0:
            raise RuntimeError(f"{step} 失败: {ec}")

    def setup_panel(self):
        # AR 不支持 setxPanelRS485（-290）；供电/485 模式在 RobotAssist xPanel 页设置并保存
        ec = {}
        self._robot.xPanelRS485Init(
            sdk.xPanelCommOptRs485Baud.baud115200,
            sdk.xPanelCommOptCheckBit.none,
            sdk.xPanelCommOptStopBit.stopbit1,
            ec,
        )
        self._check(ec, "xPanelRS485Init")
        # 与 RL 例程一致用 300ms；长超时会在设备忙时堵队列、指令延迟执行
        self._robot.setxPanelRS485Overtime(300, ec)
        self._check(ec, "setxPanelRS485Overtime")

    def _xfer(self, fun, addr, data):
        # 设备在 flash 提交/找行程期间忙，-1 为瞬态，重试
        for attempt in range(3):
            ec = {}
            self._robot.XPRWModbusRTUReg(self._slave, fun, addr, "int16", 1, data, False, ec)
            if ec.get("ec", 0) == 0:
                return
            if ec.get("ec") != -1 or attempt == 2:
                raise RuntimeError(f"寄存器 {addr:#x} 功能码 {fun:#x} 失败: {ec}")
            time.sleep(0.3)

    def _write(self, addr, value):
        self._xfer(0x10, addr, sdk.PyTypeVectorInt([value]))

    def _flash_write(self, addr, value):
        with self._flash_overtime():
            self._write(addr, value)

    @contextmanager
    def _flash_overtime(self):
        # flash 寄存器读写都慢，单独放宽超时，完毕恢复 300ms
        ec = {}
        self._robot.setxPanelRS485Overtime(5000, ec)
        self._check(ec, "setxPanelRS485Overtime")
        try:
            yield
        finally:
            ec = {}
            self._robot.setxPanelRS485Overtime(300, ec)

    def _read(self, addr):
        data = sdk.PyTypeVectorInt([0])
        # 透传读必须用 int16：uint16 不回填结果（实测）
        self._xfer(0x03, addr, data)
        return data.content()[0]

    def state(self):
        return {
            "position": self._read(REG_CUR_POS),
            "torque": self._read(REG_CUR_TRQ),
            "done": self._read(REG_DONE) == 1,
            "homed": self._read(REG_NOT_HOMED) == 0,
        }

    def set_force(self, force):
        self._write(REG_FORCE, _pct(force))

    def set_speed(self, speed, save=False):
        if save:
            self._flash_write(REG_SPEED_SAVE, _pct(speed))
        else:
            self._write(REG_SPEED, _pct(speed))

    def speed(self, save=False):
        if save:
            with self._flash_overtime():
                return self._read(REG_SPEED_SAVE)
        return self._read(REG_SPEED)

    def set_slave_address(self, addr):
        addr = int(addr)
        if not 1 <= addr <= 10000:
            raise ValueError(f"从站地址超出 1-10000: {addr}")
        # 实测：下发 0x9C9B 会触发夹爪重启并按新地址生效，重启窗口全程无响应；非必要禁止下发
        raise NotImplementedError("地址切换会触发夹爪重启，当前地址见 GRIPPER_SLAVE，禁止随意下发")

    def calibrate(self):
        self._write(REG_HOME, 1)

    def set_auto_calibrate(self, enable, save=False):
        value = 3 if enable else (2 if save else 1)
        if save:
            self._flash_write(REG_AUTO_HOME, value)
        else:
            self._write(REG_AUTO_HOME, value)

    def wait_done(self, timeout=6.0):
        deadline = time.monotonic() + timeout
        # 先等指令启动(done=0)，避免读到上一条指令残留的 done=1 提前返回
        start_deadline = min(deadline, time.monotonic() + 2)
        while time.monotonic() < start_deadline:
            if self._read(REG_DONE) == 0:
                break
            time.sleep(0.05)
        while time.monotonic() < deadline:
            if self._read(REG_DONE) == 1:
                return
            time.sleep(0.1)
        raise TimeoutError("等待夹爪指令完成超时")

    def init(self, speed=50, timeout=20.0):
        self.set_auto_calibrate(False)
        self.set_speed(speed)
        self.calibrate()
        time.sleep(0.5)
        self.wait_done(timeout)

    def move_to(self, position, timeout=6.0, tol=3):
        position = _pct(position)
        self._write(REG_POSITION, position)
        # 中间幅度到位后 done 不置 1（实测），按位置到位且稳定判完成
        deadline = time.monotonic() + timeout
        stable = 0
        while time.monotonic() < deadline:
            if abs(self._read(REG_CUR_POS) - position) <= tol:
                stable += 1
                if stable >= 2:
                    return
            else:
                stable = 0
            time.sleep(0.1)
        raise TimeoutError(f"幅度未到位: 目标 {position}")

    def open(self, timeout=6.0):
        self.move_to(100, timeout)

    def close(self, force=50, timeout=6.0):
        self.set_force(force)
        self.move_to(0, timeout)

    def grasped(self):
        # 零位噪声 0-1，留 2% 死区防误判
        return self._read(REG_CUR_POS) > 2


def main():
    parser = argparse.ArgumentParser(description="乐白夹爪控制（AR 末端 RS485 透传）")
    parser.add_argument("action", choices=["status", "init", "open", "close"])
    parser.add_argument("--ip", default=GRIPPER_ARM_IP, help="夹爪所挂机械臂 IP")
    parser.add_argument("--local-ip", default="")
    parser.add_argument("--slave", type=int, default=GRIPPER_SLAVE)
    parser.add_argument("--force", type=int, default=50, help="闭合力度 0-100")
    parser.add_argument("--speed", type=int, default=50, help="初始化速度 0-100")
    args = parser.parse_args()

    robot = sdk.ArRobot(args.ip, args.local_ip)
    g = LebaiGripper(robot, args.slave)
    g.setup_panel()
    if args.action == "init":
        g.init(args.speed)
    elif args.action == "open":
        g.open()
    elif args.action == "close":
        g.close(args.force)
    print(g.state())


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"错误: {e}")
        raise SystemExit(1)