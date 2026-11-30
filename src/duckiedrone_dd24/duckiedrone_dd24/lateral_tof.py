#!/usr/bin/env python3
"""Driver for the DD24's lateral VL53L1X time-of-flight sensors.

The drone carries five VL53L1X sensors behind a PCA9548 I2C multiplexer. Each one
answers at address 0x29 on its own virtual bus (/dev/i2c-23 .. /dev/i2c-27), and
the stock Duckietown stack only drives the downward-facing one. The other four sit
powered but idle, which is why they never show up as topics.

This node brings those four up and publishes a sensor_msgs/Range for each.

Two constraints shaped the implementation:

* The drone has no internet access, so installing a vendor library inside the
  container is not an option. The sensors are therefore driven straight through
  /dev/i2c-N ioctl calls, and the node needs nothing beyond rclpy.
* Writing the VL53L1X configuration block from scratch is error-prone, so the
  default block below was dumped from the downward sensor while it was running
  under the stock driver. It is known to work on this exact hardware.

The mapping from bus to direction was established on the real drone by waving a
hand in front of one sensor at a time (see BUS_LAYOUT). Worth knowing before you
design anything on top of it: there is no rear-facing sensor. The fourth one
points at the ceiling, which in a normal room sits well beyond the VL53L1X's
~4 m reach, so it reads +inf and contributes nothing.

That leaves the lateral axis better observed than the forward one. Left and right
see the same two walls, so their difference gives the lateral position while their
sum stays constant -- and since a yaw error scales both readings by 1/cos(yaw),
that sum growing is a usable hint that the drone has rotated, which matters on a
drone with no magnetometer. Forward position rests on the single front sensor.
"""

import argparse
import ctypes
import fcntl
import os
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range

# Linux i2c-dev ioctls.
I2C_SLAVE = 0x0703
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001

VL53L1X_ADDR = 0x29

# Register map (subset of ST's ultra-lite driver).
REG_SOFT_RESET = 0x0000
REG_MODEL_ID = 0x010F
REG_FIRMWARE_SYSTEM_STATUS = 0x00E5
REG_GPIO_TIO_HV_STATUS = 0x0031
REG_SYSTEM_INTERRUPT_CLEAR = 0x0086
REG_SYSTEM_MODE_START = 0x0087
REG_RESULT_RANGE_STATUS = 0x0089
REG_RESULT_DISTANCE_MM = 0x0096

MODEL_ID_VL53L1X = 0xEA

# Configuration block covering registers 0x2D..0x86, dumped from the working
# downward-facing sensor. Register 0x87 is written separately to start ranging.
# Which multiplexer channel faces which way, verified on the drone. i2c-23 is the
# downward sensor and is left alone: the stock Duckietown driver owns it.
BUS_LAYOUT = {24: "left", 25: "right", 26: "up", 27: "front"}

CONFIG_START_REG = 0x2D
DEFAULT_CONFIG = bytes([
    0x00, 0x00, 0x00, 0x01, 0x03, 0x00, 0x02, 0x08,
    0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,
    0x00, 0xFF, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x20, 0x0B, 0x00, 0x00, 0x02, 0x0A, 0x21,
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8,
    0x00, 0x00, 0x38, 0xFF, 0x01, 0x00, 0x08, 0x00,
    0x00, 0x00, 0x60, 0x0F, 0x00, 0x6E, 0x0D, 0x01,
    0x68, 0x00, 0x80, 0x08, 0xB8, 0x00, 0x00, 0x00,
    0x00, 0x04, 0xFD, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x0F, 0x0D, 0x0E, 0x0E, 0x00,
    0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00,
    0x01, 0x00,
])
MODE_START_RANGING = 0x40

# RESULT__RANGE_STATUS holds a raw code that ST's driver remaps before exposing
# it. The raw value for a good measurement is 9, not 0 -- raw 0 actually means
# "no update". Common failures are 7 (target wrapped, i.e. too far), 6 (sigma too
# high) and 4 (signal too weak), all of which we report as out of range.
STATUS_VALID = 9


class _I2CMsg(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("len", ctypes.c_uint16),
        ("buf", ctypes.POINTER(ctypes.c_char)),
    ]


class _I2CRdwrData(ctypes.Structure):
    _fields_ = [
        ("msgs", ctypes.POINTER(_I2CMsg)),
        ("nmsgs", ctypes.c_uint32),
    ]


class I2CBus:
    """Minimal 16-bit-register I2C access over /dev/i2c-N."""

    def __init__(self, bus: int, addr: int = VL53L1X_ADDR):
        self.path = f"/dev/i2c-{bus}"
        self.bus = bus
        self.addr = addr
        self.fd = os.open(self.path, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, addr)

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def write(self, reg: int, data: bytes = b""):
        payload = bytes([(reg >> 8) & 0xFF, reg & 0xFF]) + data
        buf = ctypes.create_string_buffer(payload, len(payload))
        msg = _I2CMsg(addr=self.addr, flags=0, len=len(payload),
                      buf=ctypes.cast(buf, ctypes.POINTER(ctypes.c_char)))
        arr = (_I2CMsg * 1)(msg)
        fcntl.ioctl(self.fd, I2C_RDWR, _I2CRdwrData(msgs=arr, nmsgs=1))

    def read(self, reg: int, length: int) -> bytes:
        out = bytes([(reg >> 8) & 0xFF, reg & 0xFF])
        wbuf = ctypes.create_string_buffer(out, len(out))
        rbuf = ctypes.create_string_buffer(length)
        msgs = (_I2CMsg * 2)(
            _I2CMsg(addr=self.addr, flags=0, len=len(out),
                    buf=ctypes.cast(wbuf, ctypes.POINTER(ctypes.c_char))),
            _I2CMsg(addr=self.addr, flags=I2C_M_RD, len=length,
                    buf=ctypes.cast(rbuf, ctypes.POINTER(ctypes.c_char))),
        )
        fcntl.ioctl(self.fd, I2C_RDWR, _I2CRdwrData(msgs=msgs, nmsgs=2))
        return rbuf.raw[:length]

    def read_u8(self, reg: int) -> int:
        return self.read(reg, 1)[0]

    def read_u16(self, reg: int) -> int:
        hi, lo = self.read(reg, 2)
        return (hi << 8) | lo

    def write_u8(self, reg: int, value: int):
        self.write(reg, bytes([value & 0xFF]))


class VL53L1X:
    """One sensor on one multiplexer channel."""

    def __init__(self, bus: int):
        self.i2c = I2CBus(bus)
        self.bus = bus

    def model_id(self) -> int:
        return self.i2c.read_u8(REG_MODEL_ID)

    def booted(self) -> bool:
        return bool(self.i2c.read_u8(REG_FIRMWARE_SYSTEM_STATUS) & 0x01)

    def wait_boot(self, timeout: float = 1.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.booted():
                return True
            time.sleep(0.01)
        return False

    def start(self):
        """Load the configuration block and begin continuous ranging."""
        if self.model_id() != MODEL_ID_VL53L1X:
            raise OSError(f"i2c-{self.bus}: no VL53L1X at 0x{VL53L1X_ADDR:02x}")
        self.wait_boot()
        self.i2c.write(CONFIG_START_REG, DEFAULT_CONFIG)
        self.i2c.write_u8(REG_SYSTEM_MODE_START, MODE_START_RANGING)
        # Discard the first measurement: it is taken before the configuration
        # has settled and routinely comes back as a wild value.
        self.wait_data(timeout=0.5)
        self.clear_interrupt()

    def data_ready(self) -> bool:
        return bool(self.i2c.read_u8(REG_GPIO_TIO_HV_STATUS) & 0x01)

    def wait_data(self, timeout: float = 0.2) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.data_ready():
                return True
            time.sleep(0.002)
        return False

    def clear_interrupt(self):
        self.i2c.write_u8(REG_SYSTEM_INTERRUPT_CLEAR, 0x01)

    def read_mm(self):
        """Return (distance_mm, range_status), or (None, status) if unusable."""
        status = self.i2c.read_u8(REG_RESULT_RANGE_STATUS) & 0x1F
        mm = self.i2c.read_u16(REG_RESULT_DISTANCE_MM)
        self.clear_interrupt()
        return (mm if status == STATUS_VALID else None), status

    def stop(self):
        try:
            self.i2c.write_u8(REG_SYSTEM_MODE_START, 0x00)
        except OSError:
            pass
        self.i2c.close()


class LateralToFNode(Node):
    def __init__(self):
        super().__init__("lateral_tof")
        p = self.declare_parameter
        self.buses = list(p("buses", [24, 25, 26, 27]).value)
        # Fall back to a bus-derived name for any channel not in the known layout,
        # so re-wiring the multiplexer does not silently mislabel a topic.
        default_names = [BUS_LAYOUT.get(b, f"i2c{b}") for b in self.buses]
        self.names = list(p("names", default_names).value)
        self.rate = float(p("rate_hz", 20.0).value)
        self.min_range = float(p("min_range", 0.04).value)
        self.max_range = float(p("max_range", 4.0).value)
        self.fov = float(p("field_of_view", 0.47).value)  # ~27 deg cone
        self.frame_prefix = p("frame_prefix", "duckiedrone01/tof/").value

        if len(self.names) != len(self.buses):
            raise ValueError("names and buses must have the same length")

        self.sensors = []
        self.pubs = []
        for bus, name in zip(self.buses, self.names):
            try:
                s = VL53L1X(bus)
                s.start()
            except OSError as e:
                self.get_logger().error(f"{name}: {e}")
                continue
            self.sensors.append((s, name))
            self.pubs.append(self.create_publisher(Range, f"/dd24/tof/{name}", 10))
            self.get_logger().info(f"{name}: VL53L1X up on /dev/i2c-{bus}")

        if not self.sensors:
            raise RuntimeError("no lateral sensors could be started")

        self.timer = self.create_timer(1.0 / self.rate, self.tick)

    def tick(self):
        now = self.get_clock().now().to_msg()
        for (sensor, name), pub in zip(self.sensors, self.pubs):
            try:
                if not sensor.data_ready():
                    continue
                mm, status = sensor.read_mm()
            except OSError as e:
                self.get_logger().warn(f"{name}: i2c error: {e}", throttle_duration_sec=5.0)
                continue
            msg = Range()
            msg.header.stamp = now
            msg.header.frame_id = f"{self.frame_prefix}{name}"
            msg.radiation_type = Range.INFRARED
            msg.field_of_view = self.fov
            msg.min_range = self.min_range
            msg.max_range = self.max_range
            # Out-of-range readings are reported as +inf, which is what REP 117
            # asks for and what RViz and the controllers expect.
            msg.range = (mm / 1000.0) if mm is not None else float("inf")
            pub.publish(msg)

    def destroy_node(self):
        for sensor, _ in self.sensors:
            sensor.stop()
        super().destroy_node()


def identify(buses):
    """Print live readings from every bus so each sensor can be mapped to a side."""
    sensors = []
    for b in buses:
        try:
            s = VL53L1X(b)
            s.start()
            sensors.append(s)
            print(f"i2c-{b}: started")
        except OSError as e:
            print(f"i2c-{b}: {e}")
    if not sensors:
        return 1
    print("\nMove a hand in front of one sensor at a time. Ctrl-C to stop.\n")
    print("  " + "".join(f"{BUS_LAYOUT.get(s.bus, f'i2c-{s.bus}'):<14}" for s in sensors))
    try:
        while True:
            cells = []
            for s in sensors:
                try:
                    mm, status = (s.read_mm() if s.data_ready() else (None, -1))
                    cells.append(f"{mm/10:7.1f}cm" if mm is not None else f"{'--':>9}")
                except OSError:
                    cells.append(f"{'err':>9}")
            # Overwrite one line on a terminal, but scroll when piped to a log.
            end = "\r" if sys.stdout.isatty() else "\n"
            print("  " + "".join(f"{c:<14}" for c in cells), end=end, flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    finally:
        for s in sensors:
            s.stop()
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--identify", action="store_true",
                    help="print live readings from every bus instead of running the node")
    ap.add_argument("--buses", type=int, nargs="+", default=[24, 25, 26, 27])
    args, ros_args = ap.parse_known_args()

    if args.identify:
        raise SystemExit(identify(args.buses))

    rclpy.init(args=ros_args)
    node = LateralToFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
