#!/usr/bin/env python3
"""Props-off bench test of the horizontal controller, with the real tag pose.

This is the ground test the VAnT/Tello safety review requires before any flight,
adapted to the Duckiedrone: verify the control signs and the frame handling with
the motors OFF, by feeding the live AprilTag pose into the exact
HorizontalController that flies, and watching what tilt it WOULD command as the
aircraft is moved by hand.

It never arms, never talks to the motors, and never publishes a setpoint. Run it
on the laptop with the terminal connected to the drone and tag_localizer running:

    source tools/drone_ros2_env.sh
    python3 tools/flight/hpos_bench.py

Hold the aircraft over the marker field so the camera sees tags. After a couple of
seconds it latches a reference at the current position ("hold here"). Then move the
aircraft by hand and read the HUD. The check that matters:

    move the aircraft +x (forward)  -> ax should go NEGATIVE (push back, -x)
    move the aircraft +y (left)     -> ay should go NEGATIVE (push back, -y)

i.e. the commanded acceleration must point back toward the reference. If a sign is
reversed, the controller would push the aircraft AWAY in flight, so that is a
stop-everything finding, not a tuning detail. The HUD prints OK/REVERSED per axis.
"""

import argparse
import csv
import math
import os
import sys
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Imu

sys.path.insert(0, "src/duckiedrone_dd24")
from duckiedrone_dd24.horizontal_control import HorizontalController

RATE_HZ = 20.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Bench(Node):
    def __init__(self, args):
        super().__init__("hpos_bench")
        self.a = args
        self.hc = HorizontalController(mode=args.mode, kp=args.kp, kd=args.kd, ki=args.ki,
                                       max_tilt_deg=args.max_tilt)
        self.imu = None
        self.t_start = time.monotonic()
        self.ref_set = False
        self.t_prev = time.monotonic()
        os.makedirs(os.path.dirname(args.log) or ".", exist_ok=True)
        self.logf = open(args.log, "w", newline="", buffering=1)  # line-buffered
        self.logw = csv.writer(self.logf)
        self.logw.writerow(["t", "ex", "ey", "ax", "ay", "roll_deg", "pitch_deg"])
        print(f"logging to {args.log}")
        self.create_subscription(Imu, "/mavros/imu/data", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, args.tag_topic, self.on_tag, 10)
        self.create_timer(1.0 / RATE_HZ, self.tick)
        print("hpos_bench: MOTORS NEVER TOUCHED. Hold the drone over the tags.\n")

    def on_imu(self, m):
        self.imu = m

    def on_tag(self, m):
        if self.imu is None:
            return
        self.hc.on_tag(time.monotonic(), m.pose.position.x, m.pose.position.y,
                       yaw_of(m.pose.orientation), yaw_of(self.imu.orientation))

    def tick(self):
        now = time.monotonic()
        dt = now - self.t_prev
        self.t_prev = now
        # No applied acceleration on the bench: the Kalman tracks position from the
        # tag updates and derives velocity from them.
        self.hc.predict([0.0, 0.0], dt)

        if not self.hc.tags_ok(now):
            print("\r  waiting for tags in view ...                                    ",
                  end="", flush=True)
            return
        if not self.ref_set and now - self.t_start > self.a.settle:
            (px, py), _ = self.hc.state()
            self.hc.set_reference(px, py)
            self.ref_set = True
            print(f"\nreference latched at x={px:+.3f} y={py:+.3f} m. Now move the drone.\n")
        if not self.ref_set:
            return

        roll, pitch, d = self.hc.control(now, dt, integrate=True)
        if not d.get("ok"):
            return
        ex = self.hc.ref[0] - d["px"]
        ey = self.hc.ref[1] - d["py"]
        # The commanded acceleration must point back toward the reference: ax same
        # sign as ex, ay same sign as ey (with a dead-band so tiny errors do not flag).
        sx = "OK " if abs(ex) < 0.03 or (d["ax"] * ex > 0) else "REVERSED"
        sy = "OK " if abs(ey) < 0.03 or (d["ay"] * ey > 0) else "REVERSED"
        print(f"\r  err x{ex*100:+5.1f} y{ey*100:+5.1f} cm | "
              f"a x{d['ax']:+5.2f} y{d['ay']:+5.2f} m/s2 | "
              f"cmd roll{math.degrees(roll):+5.1f} pitch{math.degrees(pitch):+5.1f} deg | "
              f"x:{sx} y:{sy}   ", end="", flush=True)
        self.logw.writerow([f"{now - self.t_start:.3f}", f"{ex:.4f}", f"{ey:.4f}",
                            f"{d['ax']:.4f}", f"{d['ay']:.4f}",
                            f"{math.degrees(roll):.2f}", f"{math.degrees(pitch):.2f}"])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag-topic", default="/dd24/tag_pose")
    ap.add_argument("--mode", default="l1", choices=["pd", "l1"])
    ap.add_argument("--kp", type=float, default=1.5)
    ap.add_argument("--kd", type=float, default=2.0)
    ap.add_argument("--ki", type=float, default=0.5)
    ap.add_argument("--max-tilt", type=float, default=10.0)
    ap.add_argument("--settle", type=float, default=2.5,
                    help="seconds of tags in view before latching the reference")
    ap.add_argument("--log", default="logs/hpos_bench/" +
                    datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = Bench(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
