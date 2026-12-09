"""
Dynamixel MX-64AT skeleton for the U2D2 (Dynamixel SDK, Python).

Ready for when the U2D2 arrives. It can:
  - scan / ping the three servos
  - read present position (and current)
  - enable torque and send a goal position, one servo or all three at once
  - convert between Delta joint angles (radians, from delta_kinematics) and
    servo ticks, with a per-servo zero offset and direction

Protocol: MX-64 servos can run Protocol 1.0 (factory firmware, what the CM-530
uses) or Protocol 2.0 (needs a firmware update in DYNAMIXEL Wizard 2.0). Both
control tables are below; pick with --protocol. 2.0 is preferred because it
gives current-based control modes (needed for force-control work later).

Usage examples (U2D2 on /dev/ttyUSB0 on Linux, COM3 etc. on Windows):
  python3 dxl_servo.py --port /dev/ttyUSB0 scan
  python3 dxl_servo.py --port /dev/ttyUSB0 read
  python3 dxl_servo.py --port /dev/ttyUSB0 move --deg 0 0 0      # Delta joint angles
  python3 dxl_servo.py --port /dev/ttyUSB0 off                   # torque off

Install:  pip install dynamixel-sdk
Safety: start with the arms disconnected from the rods, low profile velocity,
and a hand on the power switch. Set ZERO_OFFSET_TICKS after measuring where
each horn reads when its upper arm is horizontal.
"""

import argparse
import sys
import time

import numpy as np

try:
    from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler, PortHandler
except ImportError:  # lets the conversion helpers be imported without the SDK
    PortHandler = None

# ---------------------------------------------------------------- config
SERVO_IDS = [1, 2, 3]  # arm 1, 2, 3 (phi = 0, 120, 240 deg). Factory ID is 1: set unique IDs in Wizard.
BAUDRATE = 57600  # factory default for MX-64; raise to 1 Mbps later in Wizard
TICKS_PER_REV = 4096  # 0.088 deg per tick
CENTER_TICK = 2048  # 180 deg, middle of the range
ZERO_OFFSET_TICKS = [2048, 2048, 2048]  # tick reading when each upper arm is horizontal (theta = 0). MEASURE.
DIRECTION = [1, 1, 1]  # +1 or -1 so that +theta (arm down) matches servo direction. CHECK.
PROFILE_VELOCITY = 30  # Protocol 2.0 units of 0.229 rpm -> ~7 rpm, slow and safe for first tests
PROFILE_ACCEL = 10

# Control tables (address, size in bytes). From the Robotis e-manual for MX-64.
CONTROL_TABLE = {
    2.0: {
        "torque_enable": (64, 1),
        "goal_position": (116, 4),
        "present_position": (132, 4),
        "present_current": (126, 2),
        "profile_velocity": (112, 4),
        "profile_accel": (108, 4),
        "operating_mode": (11, 1),
    },
    1.0: {
        "torque_enable": (24, 1),
        "goal_position": (30, 2),
        "present_position": (36, 2),
        "present_current": (68, 2),  # MX-64 "Current" register in 1.0
        "moving_speed": (32, 2),
    },
}


# ---------------------------------------------------------------- conversions
def rad_to_ticks(theta, k):
    """Delta joint angle of arm k [rad] -> servo goal position [ticks]."""
    t = ZERO_OFFSET_TICKS[k] + DIRECTION[k] * theta * TICKS_PER_REV / (2 * np.pi)
    return int(round(np.clip(t, 0, TICKS_PER_REV - 1)))


def ticks_to_rad(ticks, k):
    """Servo present position [ticks] -> Delta joint angle of arm k [rad]."""
    return DIRECTION[k] * (ticks - ZERO_OFFSET_TICKS[k]) * 2 * np.pi / TICKS_PER_REV


def _signed(value, size):
    bits = 8 * size
    return value - (1 << bits) if value >= 1 << (bits - 1) else value


# ---------------------------------------------------------------- driver
class DeltaServos:
    def __init__(self, port, protocol=2.0, baud=BAUDRATE, ids=SERVO_IDS):
        if PortHandler is None:
            sys.exit("dynamixel_sdk not installed: pip install dynamixel-sdk")
        self.ids = list(ids)
        self.protocol = protocol
        self.tbl = CONTROL_TABLE[protocol]
        self.port = PortHandler(port)
        self.pkt = PacketHandler(protocol)
        try:
            opened = self.port.openPort()
        except Exception as e:  # pyserial raises if the port does not exist
            sys.exit(f"could not open {port}: {e}\nIs the U2D2 plugged in? (Linux: ls /dev/ttyUSB*, Windows: Device Manager)")
        if not opened:
            sys.exit(f"could not open {port}")
        if not self.port.setBaudRate(baud):
            sys.exit(f"could not set baud rate {baud}")

    def close(self):
        self.port.closePort()

    def _check(self, comm, err, what):
        if comm != COMM_SUCCESS:
            raise IOError(f"{what}: {self.pkt.getTxRxResult(comm)}")
        if err:
            raise IOError(f"{what}: {self.pkt.getRxPacketError(err)}")

    def _write(self, dxl_id, name, value):
        addr, size = self.tbl[name]
        fn = {1: self.pkt.write1ByteTxRx, 2: self.pkt.write2ByteTxRx, 4: self.pkt.write4ByteTxRx}[size]
        comm, err = fn(self.port, dxl_id, addr, value)
        self._check(comm, err, f"write {name} id {dxl_id}")

    def _read(self, dxl_id, name):
        addr, size = self.tbl[name]
        fn = {1: self.pkt.read1ByteTxRx, 2: self.pkt.read2ByteTxRx, 4: self.pkt.read4ByteTxRx}[size]
        value, comm, err = fn(self.port, dxl_id, addr)
        self._check(comm, err, f"read {name} id {dxl_id}")
        return value

    def ping(self, dxl_id):
        model, comm, err = self.pkt.ping(self.port, dxl_id)
        return model if comm == COMM_SUCCESS and not err else None

    def scan(self, max_id=20):
        found = {}
        for i in range(max_id + 1):
            m = self.ping(i)
            if m is not None:
                found[i] = m
        return found

    def torque(self, on):
        for i in self.ids:
            self._write(i, "torque_enable", 1 if on else 0)

    def set_slow_profile(self):
        if self.protocol == 2.0:
            for i in self.ids:
                self._write(i, "profile_accel", PROFILE_ACCEL)
                self._write(i, "profile_velocity", PROFILE_VELOCITY)
        else:
            for i in self.ids:
                self._write(i, "moving_speed", 60)  # ~6.8 rpm in 1.0 units (0.114 rpm)

    def read_ticks(self):
        return [self._read(i, "present_position") for i in self.ids]

    def read_angles(self):
        return np.array([ticks_to_rad(t, k) for k, t in enumerate(self.read_ticks())])

    def read_current(self):
        _, size = self.tbl["present_current"]
        return [_signed(self._read(i, "present_current"), size) for i in self.ids]

    def set_angles(self, theta):
        """Send three Delta joint angles [rad] in one packet (sync write)."""
        addr, size = self.tbl["goal_position"]
        gsw = GroupSyncWrite(self.port, self.pkt, addr, size)
        for k, i in enumerate(self.ids):
            gsw.addParam(i, rad_to_ticks(theta[k], k).to_bytes(size, "little"))
        comm = gsw.txPacket()
        if comm != COMM_SUCCESS:
            raise IOError(f"sync write: {self.pkt.getTxRxResult(comm)}")

    def read_ticks_sync(self):
        """Protocol 2.0 only: read all present positions in one round trip (for fast loops)."""
        addr, size = self.tbl["present_position"]
        gsr = GroupSyncRead(self.port, self.pkt, addr, size)
        for i in self.ids:
            gsr.addParam(i)
        comm = gsr.txRxPacket()
        if comm != COMM_SUCCESS:
            raise IOError(f"sync read: {self.pkt.getTxRxResult(comm)}")
        return [gsr.getData(i, addr, size) for i in self.ids]


# ---------------------------------------------------------------- CLI
def main():
    ap = argparse.ArgumentParser(description="MX-64 / U2D2 test tool for the Delta robot")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--protocol", type=float, default=2.0, choices=[1.0, 2.0])
    ap.add_argument("--baud", type=int, default=BAUDRATE)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("scan", help="ping IDs 0-20 and list what answers")
    sub.add_parser("read", help="print positions and currents 10 times")
    mv = sub.add_parser("move", help="move to Delta joint angles in degrees")
    mv.add_argument("--deg", type=float, nargs=3, required=True)
    sub.add_parser("off", help="torque off")
    args = ap.parse_args()

    bus = DeltaServos(args.port, args.protocol, args.baud)
    try:
        if args.cmd == "scan":
            found = bus.scan()
            print(found or "no servos found: check power (12 V), baud rate and protocol")
        elif args.cmd == "read":
            for _ in range(10):
                ticks = bus.read_ticks()
                deg = np.degrees(bus.read_angles()).round(1)
                print(f"ticks {ticks}  theta {deg} deg  current {bus.read_current()}")
                time.sleep(0.2)
        elif args.cmd == "move":
            theta = np.radians(args.deg)
            print("goal ticks", [rad_to_ticks(t, k) for k, t in enumerate(theta)])
            bus.set_slow_profile()
            bus.torque(True)
            bus.set_angles(theta)
            time.sleep(2.0)
            print("now at", np.degrees(bus.read_angles()).round(1), "deg")
        elif args.cmd == "off":
            bus.torque(False)
    finally:
        bus.close()


if __name__ == "__main__":
    main()
