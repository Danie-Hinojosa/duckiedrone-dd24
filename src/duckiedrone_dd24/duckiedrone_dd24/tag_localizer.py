#!/usr/bin/env python3
"""Drone position from AprilTags (tag36h11) taped to the floor.

Detects the tags with OpenCV in the (fisheye) camera image, undistorts them with an
equidistant model, solves each tag's pose relative to the camera and, using the tag map and
the camera's mounting position on the drone, computes the base_link pose in the "tags" frame
(origin at the takeoff point, x toward the front of the layout, z up).

Publishes:
  /dd24/tag_pose (geometry_msgs/PoseStamped, frame_id = tags)
  /dd24/tag_markers (visualization_msgs/MarkerArray, frame_id = tags): the tag map, for RViz
  /dd24/tag_debug (sensor_msgs/Image, optional): image with the detected tags drawn
"""
import math
import os

# Cap the threading backends OpenCV and NumPy spin up, before they are imported:
# left to themselves they spread one frame's work across every core and measured
# near two cores on the Pi (210 % of one), oversubscribing it. Setting these to 1
# before the import keeps the node inside about half a core, which is what lets it
# share the aircraft with the flight stack. setdefault so a launch can override.
for _var in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "OPENCV_FOR_THREADS_NUM",
             "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_var, "1")

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from visualization_msgs.msg import Marker, MarkerArray

# Default map: the grid from the PDF (x forward, y left, 0.4 m spacing)
DEFAULT_MAP = {0: (0.8, 0.4), 1: (0.8, 0.0), 2: (0.8, -0.4), 3: (0.4, 0.4), 4: (0.4, 0.0), 5: (0.4, -0.4),
               6: (0.0, 0.4), 7: (0.0, -0.4), 8: (-0.4, 0.4), 9: (-0.4, 0.0), 10: (-0.4, -0.4)}


def rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def transform(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def quat_from_R(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


class TagLocalizer(Node):
    def __init__(self):
        super().__init__("tag_localizer")
        p = self.declare_parameter
        self.tag_size = p("tag_size", 0.16).value                  # side of the black square [m]
        self.image_topic = p("image_topic", "/dd24/camera/image").value
        self.compressed = p("compressed", False).value               # True on the drone (JPEG)
        # Camera model: equidistant fisheye (r = f * theta)
        self.f = p("focal_px", 229.2).value
        self.cx = p("cx", -1.0).value                                # -1: image center
        self.cy = p("cy", -1.0).value
        self.D = np.array(p("fisheye_d", [0.0, 0.0, 0.0, 0.0]).value, dtype=float).reshape(4, 1)
        # Camera in base_link (camera_link from the URDF; x along the optical axis)
        cam_xyz = p("camera_xyz", [0.1277, 0.0, 0.0082]).value
        cam_rpy = p("camera_rpy", [0.0, 0.7853981634, 0.0]).value
        # Rotation of the tag texture/sheet relative to the "tags" frame (calibrated in simulation)
        self.tag_yaw = p("tag_yaw_offset", -math.pi / 2).value
        ids = p("tag_ids", list(DEFAULT_MAP.keys())).value
        xs = p("tag_x", [DEFAULT_MAP[i][0] for i in DEFAULT_MAP]).value
        ys = p("tag_y", [DEFAULT_MAP[i][1] for i in DEFAULT_MAP]).value
        self.publish_debug = p("publish_debug", False).value
        self.max_dist = p("max_tag_distance", 3.0).value
        # Detect on a rectified image instead of the raw one. On the real 160 deg
        # lens the AprilTag decoder finds the quads but fails to read the bits,
        # because the fisheye warps the interior grid; rectifying first recovers
        # them. In simulation the distortion was zero so detection on the raw
        # image worked, which is why this defaults on but can be turned off.
        self.undistort_first = p("undistort_before_detect", True).value
        # Rectify (and detect) at this fraction of the camera resolution. The
        # rectification remap and the detector both scale with the number of
        # output pixels, so 0.5 is about a 4x saving on each, which is what makes
        # the node affordable onboard. The markers are large enough at hover
        # height that half resolution still decodes them; verified before use.
        self.detect_scale = float(p("detect_scale", 1.0).value)
        # Cap OpenCV's internal parallelism. Left to itself the detector spreads
        # across every core, which measured near 2 cores on the Pi and
        # oversubscribed it. One thread keeps the node inside a single core so it
        # coexists with the flight stack, at a small cost in per-frame latency;
        # 0 leaves OpenCV's default (use on a machine with cores to spare).
        self.cv_threads = int(p("cv_threads", 1).value)
        if self.cv_threads > 0:
            cv2.setNumThreads(self.cv_threads)
        self._maps = None   # (map1, map2) built lazily once the image size is known
        self._newK = None   # pinhole matrix of the rectified image

        self.tag_map = {int(i): transform(rot_rpy(0, 0, self.tag_yaw), [x, y, 0.0]) for i, x, y in zip(ids, xs, ys)}
        # camera_link -> OpenCV optical frame (x right, y down, z forward)
        T_base_link = transform(rot_rpy(*cam_rpy), cam_xyz)
        T_link_opt = transform(rot_rpy(-math.pi / 2, 0, -math.pi / 2), [0, 0, 0])
        self.T_opt_base = np.linalg.inv(T_base_link @ T_link_opt)

        # Corner refinement dominates the cost. On the real fisheye, measured on
        # a hover frame, the AprilTag refinement took 15.6 ms and found 6 tags,
        # while subpixel refinement took 3.2 ms and found 7, with the recovered
        # position agreeing to a millimetre. The expensive method buys nothing
        # here, so subpixel is the default; it is what makes the node affordable
        # onboard. "apriltag" and "none" remain selectable.
        refine = {"none": cv2.aruco.CORNER_REFINE_NONE,
                  "subpix": cv2.aruco.CORNER_REFINE_SUBPIX,
                  "apriltag": cv2.aruco.CORNER_REFINE_APRILTAG}
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = refine[p("corner_refine", "subpix").value]
        self.detector = cv2.aruco.ArucoDetector(dictionary, params)
        s = self.tag_size / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)

        self.pub = self.create_publisher(PoseStamped, "/dd24/tag_pose", 10)
        self.dbg = self.create_publisher(Image, "/dd24/tag_debug", 1) if self.publish_debug else None
        self.markers = self.make_markers()
        self.marker_pub = self.create_publisher(MarkerArray, "/dd24/tag_markers", 1)
        self.create_timer(1.0, lambda: self.marker_pub.publish(self.markers))
        msg_type = CompressedImage if self.compressed else Image
        self.create_subscription(msg_type, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.n_frames = 0
        self.get_logger().info(f"{len(self.tag_map)} tags in map, size {self.tag_size} m, image {self.image_topic}")

    def make_markers(self):
        """A thin black square and the ID of each tag in the map (frame "tags")."""
        arr = MarkerArray()
        for i, (tid, T) in enumerate(sorted(self.tag_map.items())):
            q = quat_from_R(T[:3, :3])
            for kind in (Marker.CUBE, Marker.TEXT_VIEW_FACING):
                m = Marker()
                m.header.frame_id = "tags"
                m.ns = "tags" if kind == Marker.CUBE else "tag_ids"
                m.id = i
                m.type = kind
                m.pose.position.x, m.pose.position.y = float(T[0, 3]), float(T[1, 3])
                m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
                if kind == Marker.CUBE:
                    m.pose.position.z = 0.001
                    m.scale.x = m.scale.y = self.tag_size
                    m.scale.z = 0.002
                    m.color.r = m.color.g = m.color.b = 0.05
                else:
                    m.pose.position.z = 0.05
                    m.scale.z = 0.06
                    m.text = str(tid)
                    m.color.r = m.color.g = m.color.b = 1.0
                m.color.a = 1.0
                arr.markers.append(m)
        return arr

    def to_gray(self, msg):
        if self.compressed:
            return cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_GRAYSCALE)
        a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, -1)
        return cv2.cvtColor(a, cv2.COLOR_RGB2GRAY) if a.shape[2] == 3 else a[:, :, 0]

    def camera_matrix(self, w, h):
        cx = w / 2 if self.cx < 0 else self.cx
        cy = h / 2 if self.cy < 0 else self.cy
        return np.array([[self.f, 0, cx], [0, self.f, cy], [0, 0, 1]], dtype=np.float64)

    def ensure_maps(self, w, h):
        """Build the rectification maps and pinhole matrix once (balance=0 crops
        the useless, most-distorted edge rather than keeping black borders). The
        output size folds the downscale into the same remap, so the rectified
        image comes out already reduced and nothing ever runs at full resolution
        past this point."""
        if self._maps is not None:
            return
        K = self.camera_matrix(w, h)
        sw = max(1, round(w * self.detect_scale))
        sh = max(1, round(h * self.detect_scale))
        self._newK = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
            K, self.D, (w, h), np.eye(3), balance=0.0, new_size=(sw, sh))
        self._maps = cv2.fisheye.initUndistortRectifyMap(
            K, self.D, np.eye(3), self._newK, (sw, sh), cv2.CV_16SC2)
        if (sw, sh) != (w, h):
            self.get_logger().info(f"detecting at {sw}x{sh} (scale {self.detect_scale})")

    def on_image(self, msg):
        gray = self.to_gray(msg)
        if gray is None:
            return
        h, w = gray.shape

        if self.undistort_first:
            # Rectify to a pinhole image, detect there, and run PnP with the
            # pinhole matrix: corners are already distortion-free pixels.
            self.ensure_maps(w, h)
            det_img = cv2.remap(gray, self._maps[0], self._maps[1], cv2.INTER_LINEAR)
            cam_K, cam_D = self._newK, None
        else:
            det_img = gray
            cam_K, cam_D = self.camera_matrix(w, h), self.D

        corners, ids, _ = self.detector.detectMarkers(det_img)
        poses = []
        if ids is not None:
            for c, tid in zip(corners, ids.flatten()):
                if int(tid) not in self.tag_map:
                    continue
                if self.undistort_first:
                    ok, rvec, tvec = cv2.solvePnP(self.obj, c.reshape(-1, 2), cam_K, cam_D,
                                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
                else:
                    und = cv2.fisheye.undistortPoints(
                        c.reshape(-1, 1, 2).astype(np.float64), cam_K, cam_D)
                    ok, rvec, tvec = cv2.solvePnP(self.obj, und.reshape(-1, 2), np.eye(3), None,
                                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok or np.linalg.norm(tvec) > self.max_dist:
                    continue
                T_opt_tag = transform(cv2.Rodrigues(rvec)[0], tvec.flatten())
                T_tags_base = self.tag_map[int(tid)] @ np.linalg.inv(T_opt_tag) @ self.T_opt_base
                poses.append((T_tags_base, float(np.linalg.norm(tvec)), int(tid)))
        if self.dbg is not None:
            self.publish_debug_image(det_img, corners, ids, msg.header)
        if not poses:
            return
        # average weighted by distance (closer tags are measured more accurately)
        wts = np.array([1.0 / max(d, 0.2) ** 2 for _, d, _ in poses])
        pos = sum(wt * T[:3, 3] for wt, (T, _, _) in zip(wts, poses)) / wts.sum()
        yaws = [math.atan2(T[1, 0], T[0, 0]) for T, _, _ in poses]
        yaw = math.atan2(sum(wt * math.sin(a) for wt, a in zip(wts, yaws)), sum(wt * math.cos(a) for wt, a in zip(wts, yaws)))
        best = poses[int(np.argmax(wts))][0]
        # roll/pitch from the closest tag (the IMU measures them better; published for reference)
        R = rot_rpy(math.atan2(best[2, 1], best[2, 2]), math.asin(max(-1, min(1, -best[2, 0]))), yaw)
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "tags"
        out.pose.position.x, out.pose.position.y, out.pose.position.z = map(float, pos)
        q = quat_from_R(R)
        out.pose.orientation.x, out.pose.orientation.y, out.pose.orientation.z, out.pose.orientation.w = q
        self.pub.publish(out)
        self.n_frames += 1
        if self.n_frames % 30 == 1:
            self.get_logger().info(f"tags {[t for _, _, t in poses]}: x={pos[0]:+.3f} y={pos[1]:+.3f} "
                                   f"z={pos[2]:+.3f} yaw={math.degrees(yaw):+.1f}°")

    def publish_debug_image(self, gray, corners, ids, header):
        img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
        m = Image()
        m.header = header
        m.height, m.width = img.shape[:2]
        m.encoding = "bgr8"
        m.step = m.width * 3
        m.data = img.tobytes()
        self.dbg.publish(m)


def main():
    rclpy.init()
    node = TagLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
