#!/usr/bin/env python3
"""Bridge between the drone (MAVROS / Duckietown drivers) and RViz.

- TF map -> base_link from /mavros/local_position/pose (PX4 EKF).
  Without visual odometry the EKF x/y are not reliable; z (with the ToF) and orientation are.
- /joint_states for the 4 URDF propellers, spinning according to each motor output (/mavros/rc/out).
- Republishes the bottom ToF on /dd24/tof_bottom with frame_id = tof_bottom_link.
- Static TF map -> tags, so the AprilTag poses (frame "tags") show up next to the PX4 pose. It is
  aligned once, by averaging the first tag poses against the PX4 pose at the same moment. From
  then on, any gap between the drone model and the tag poses is drift between the two estimates.
- /dd24/px4_path (nav_msgs/Path, frame map): the PX4 trajectory, to compare with /dd24/hpos/path.

With demo:=true the drone is not needed: it only publishes /joint_states at zero (to view the model).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import time

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import JointState, Range
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

ROTOR_JOINTS = ["rotor_1_joint", "rotor_2_joint", "rotor_3_joint", "rotor_4_joint"]
ROTOR_SIGN = [1.0, 1.0, -1.0, -1.0]   # 1 and 2 counterclockwise (CCW), 3 and 4 clockwise (CW), seen from above
DSHOT_IDLE, DSHOT_MAX = 109.0, 1999.0  # /mavros/rc/out values at idle and full throttle
VIS_MAX_RAD_S = 25.0                   # max displayed speed (the real one is too fast to see)
ALIGN_SAMPLES = 15                     # tag poses averaged to place the "tags" frame
PATH_MAX = 3000                        # points kept in /dd24/px4_path (10 Hz -> 5 min)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class DroneStateBridge(Node):
    def __init__(self):
        super().__init__("drone_state_bridge")
        self.demo = self.declare_parameter("demo", False).value
        vehicle = self.declare_parameter("vehicle", "duckiedrone01").value
        self.frame_map = self.declare_parameter("map_frame", "map").value
        self.frame_base = self.declare_parameter("base_frame", "base_link").value

        self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self.angles = [0.0] * 4
        self.speeds = [0.0] * 4
        self.last_t = self.get_clock().now()

        if not self.demo:
            from mavros_msgs.msg import RCOut  # only needed with the drone (ros-jazzy-mavros-msgs)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(PoseStamped, "/mavros/local_position/pose", self.on_pose,
                                     qos_profile_sensor_data)
            self.create_subscription(RCOut, "/mavros/rc/out", self.on_rcout, qos_profile_sensor_data)
            self.tof_pub = self.create_publisher(Range, "/dd24/tof_bottom", qos_profile_sensor_data)
            self.create_subscription(Range, f"/{vehicle}/bottom_tof_driver_node/range", self.on_tof,
                                     qos_profile_sensor_data)
            self.static_tf = StaticTransformBroadcaster(self)
            self.px4_pose, self.px4_t = None, 0.0
            self.align = []                  # (theta, tx, ty, tz) per sample
            self.create_subscription(PoseStamped, "/dd24/tag_pose", self.on_tag, 10)
            self.path_pub = self.create_publisher(Path, "/dd24/px4_path", 1)
            self.path = Path()
            self.path.header.frame_id = self.frame_map
            self.path_t = 0.0
        self.create_timer(1.0 / 30.0, self.publish_joints)
        self.get_logger().info("demo mode (no drone)" if self.demo else f"connected to {vehicle}")

    def on_pose(self, m: PoseStamped):
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = self.frame_map
        t.child_frame_id = self.frame_base
        t.transform.translation.x = m.pose.position.x
        t.transform.translation.y = m.pose.position.y
        t.transform.translation.z = m.pose.position.z
        t.transform.rotation = m.pose.orientation
        self.tf.sendTransform(t)
        self.px4_pose, self.px4_t = m.pose, time.monotonic()
        if self.px4_t - self.path_t >= 0.1:
            self.path_t = self.px4_t
            self.path.header.stamp = m.header.stamp
            self.path.poses.append(m)
            del self.path.poses[:-PATH_MAX]
            self.path_pub.publish(self.path)

    def on_tag(self, m: PoseStamped):
        """Places the "tags" frame in "map" from the first ALIGN_SAMPLES tag poses (yaw and position only)."""
        if len(self.align) >= ALIGN_SAMPLES or self.px4_pose is None or time.monotonic() - self.px4_t > 0.1:
            return
        pm, pt = self.px4_pose, m.pose
        th = yaw_of(pm.orientation) - yaw_of(pt.orientation)
        c, s = math.cos(th), math.sin(th)
        self.align.append((th, pm.position.x - (c * pt.position.x - s * pt.position.y),
                           pm.position.y - (s * pt.position.x + c * pt.position.y),
                           pm.position.z - pt.position.z))
        if len(self.align) < ALIGN_SAMPLES:
            return
        th = math.atan2(sum(math.sin(a[0]) for a in self.align), sum(math.cos(a[0]) for a in self.align))
        tx, ty, tz = (sum(a[i] for a in self.align) / len(self.align) for i in (1, 2, 3))
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.frame_map
        t.child_frame_id = "tags"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = tx, ty, tz
        t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        self.static_tf.sendTransform(t)
        self.get_logger().info(f"tags frame placed in {self.frame_map}: x={tx:+.2f} y={ty:+.2f} z={tz:+.2f} m, "
                               f"yaw={math.degrees(th):+.1f} deg")

    def on_rcout(self, m):
        for i, raw in enumerate(list(m.channels[:4])):
            frac = 0.0 if raw < DSHOT_IDLE else (raw - DSHOT_IDLE) / (DSHOT_MAX - DSHOT_IDLE)
            self.speeds[i] = ROTOR_SIGN[i] * VIS_MAX_RAD_S * min(1.0, max(0.0, frac) + (0.15 if raw >= DSHOT_IDLE else 0.0))

    def on_tof(self, m: Range):
        m.header.frame_id = "tof_bottom_link"
        self.tof_pub.publish(m)

    def publish_joints(self):
        now = self.get_clock().now()
        dt = (now - self.last_t).nanoseconds * 1e-9
        self.last_t = now
        for i in range(4):
            self.angles[i] = math.remainder(self.angles[i] + self.speeds[i] * dt, 2 * math.pi)
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = ROTOR_JOINTS
        js.position = list(self.angles)
        self.joint_pub.publish(js)


def main():
    rclpy.init()
    node = DroneStateBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
