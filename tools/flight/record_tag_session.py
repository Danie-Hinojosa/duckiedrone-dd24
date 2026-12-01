#!/usr/bin/env python3
"""Record one marker-localisation run, in a form the technical report can use.

Run it on the laptop with the terminal connected to the drone:

    source tools/drone_ros2_env.sh
    python3 tools/flight/record_tag_session.py --label static_1m --truth 0 0 1.0

It listens to what tag_localizer publishes and writes a dated folder holding the
pose samples, a handful of annotated camera frames, and a summary. Nothing here
commands the aircraft; it is safe to run while someone holds the drone by hand.

The --truth argument is what makes a run usable as evidence rather than as a
demonstration. Give it the position the drone is actually being held at, in the
map frame used by the tag layout, and the summary reports the error against it.
Without a motion capture system a tape measure and a marked floor position are
enough for a static characterisation, and that is the measurement the report's
first acceptance criterion asks for.

Useful runs to collect, each a separate invocation with its own --label:
  * the same position at several heights, to see how error grows with range
  * the same height at several positions, including over a gap between markers
  * one run where the drone is rotated in yaw, to catch the orientation flip
  * one run with the drone moved steadily by hand, to see dropouts in motion
"""

import argparse
import csv
import os
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

POSE_TOPIC = "/dd24/tag_pose"
DEBUG_TOPIC = "/dd24/tag_debug"


class Recorder(Node):
    def __init__(self, args):
        super().__init__("record_tag_session")
        self.args = args
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = os.path.join(args.out, f"{stamp}_{args.label}")
        self.frames_dir = os.path.join(self.dir, "frames")
        os.makedirs(self.frames_dir, exist_ok=True)

        self.rows = []
        self.frames_saved = 0
        self.last_frame_t = 0.0
        self.t0 = time.time()
        self.last_print = 0.0

        self.create_subscription(PoseStamped, POSE_TOPIC, self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, DEBUG_TOPIC, self.on_image,
                                 qos_profile_sensor_data)
        self.create_timer(0.25, self.tick)
        self.get_logger().info(f"recording into {self.dir}")
        if args.truth is None:
            self.get_logger().warn(
                "no --truth given: this run records what the estimator said, "
                "but nothing to compare it against")

    def on_pose(self, msg):
        p, o = msg.pose.position, msg.pose.orientation
        self.rows.append({
            "t": time.time() - self.t0,
            "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "x": p.x, "y": p.y, "z": p.z,
            "qx": o.x, "qy": o.y, "qz": o.z, "qw": o.w,
        })

    def on_image(self, msg):
        # Keep a sample rather than every frame: the point is a record of what
        # the detector saw, not a video.
        now = time.time()
        if now - self.last_frame_t < self.args.frame_every:
            return
        if msg.encoding != "bgr8":
            self.get_logger().warn(f"unexpected encoding {msg.encoding}",
                                   throttle_duration_sec=10.0)
            return
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, 3)
        path = os.path.join(self.frames_dir, f"{self.frames_saved:03d}.png")
        cv2.imwrite(path, img)
        self.frames_saved += 1
        self.last_frame_t = now

    def tick(self):
        elapsed = time.time() - self.t0
        if time.time() - self.last_print > 1.0:
            rate = len(self.rows) / elapsed if elapsed > 0 else 0.0
            print(f"\r  {elapsed:5.1f}s   poses {len(self.rows):5d} "
                  f"({rate:4.1f} Hz)   frames {self.frames_saved:3d}",
                  end="", flush=True)
            self.last_print = time.time()
        if self.args.duration and elapsed >= self.args.duration:
            raise KeyboardInterrupt

    def finish(self):
        print()
        elapsed = time.time() - self.t0
        csv_path = os.path.join(self.dir, "poses.csv")
        fields = ["t", "stamp", "x", "y", "z", "qx", "qy", "qz", "qw"]
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(self.rows)

        lines = [f"label      : {self.args.label}",
                 f"recorded   : {datetime.now().isoformat(timespec='seconds')}",
                 f"duration   : {elapsed:.1f} s",
                 f"pose count : {len(self.rows)}",
                 f"frames     : {self.frames_saved}"]
        if self.rows:
            xyz = np.array([[r["x"], r["y"], r["z"]] for r in self.rows])
            rate = len(self.rows) / elapsed
            lines += [f"rate       : {rate:.2f} Hz",
                      "mean [m]   : " + ", ".join(f"{v:+.4f}" for v in xyz.mean(0)),
                      "sd [m]     : " + ", ".join(f"{v:.4f}" for v in xyz.std(0))]
            if self.args.truth is not None:
                truth = np.array(self.args.truth)
                err = xyz - truth
                planar = np.linalg.norm(err[:, :2], axis=1)
                lines += ["truth [m]  : " + ", ".join(f"{v:+.4f}" for v in truth),
                          "bias [m]   : " + ", ".join(f"{v:+.4f}" for v in err.mean(0)),
                          f"planar err : mean {planar.mean():.4f} m, "
                          f"rms {np.sqrt((planar ** 2).mean()):.4f} m, "
                          f"max {planar.max():.4f} m"]
        else:
            lines.append("NO POSES RECEIVED: is tag_localizer running, and is a "
                         "tag in view? From the floor the camera sees none.")

        text = "\n".join(lines)
        with open(os.path.join(self.dir, "summary.txt"), "w") as f:
            f.write(text + "\n")
        print(text)
        print(f"\nwritten to {self.dir}")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--label", required=True,
                    help="short name for this run, e.g. static_1m or yaw_sweep")
    ap.add_argument("--truth", type=float, nargs=3, metavar=("X", "Y", "Z"),
                    help="where the drone actually is, in metres, map frame")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="stop after this many seconds (0: until Ctrl-C)")
    ap.add_argument("--frame-every", type=float, default=2.0,
                    help="seconds between saved annotated frames (default: 2)")
    ap.add_argument("--out", default="logs/tag_sessions")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = Recorder(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
