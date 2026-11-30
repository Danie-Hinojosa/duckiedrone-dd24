#!/usr/bin/env python3
"""Capture ChArUco views from the drone camera for fisheye calibration.

Run it on the laptop, after connecting the terminal to the drone:

    source tools/drone_ros2_env.sh
    python3 tools/calibration/capture_calib.py

What makes or breaks a fisheye calibration is where in the FRAME the board
appears, not how many shots you take. The distortion coefficients are determined
almost entirely by the periphery, so fifty views of a board in the middle of the
image will produce confident-looking numbers that are wrong at the edges -- which
is exactly where a tag will sit when the drone is off to one side.

So this tool does not just count frames. It splits the image into a grid and
tracks how many accepted views cover each cell, drawing the grid over the live
feed: red cells still need views, green ones are done. Move the board until the
whole grid is green, including the corners, where you will have to let the board
run off the edge of the frame. Partial views are fine and are the reason the
pattern is ChArUco.

Frames are saved automatically whenever they bring new coverage; SPACE forces a
save, Q quits.
"""

import argparse
import glob
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

DICTS = {
    "4X4_50": cv2.aruco.DICT_4X4_50,
    "5X5_100": cv2.aruco.DICT_5X5_100,
    "6X6_250": cv2.aruco.DICT_6X6_250,
}
# CharucoDetector landed in OpenCV 4.7, and an older build may sit alongside the
# current one on the same machine.
if tuple(int(x) for x in cv2.__version__.split(".")[:2]) < (4, 7):
    raise SystemExit(f"OpenCV {cv2.__version__} is too old; 4.7+ is needed for ChArUco")

MIN_CORNERS = 8          # fewer than this and the view barely constrains anything
MIN_SAVE_INTERVAL = 0.4  # seconds, so one slow sweep does not dump near-duplicates

# Filling the rectangular grid turns out not to be enough on its own. A board held
# square-on dumps most of its corners into the middle cells, so the grid can read
# as complete while the share of corners far from the centre stays near zero --
# and that share is what actually pins down the distortion. So the fraction below
# is tracked and demanded directly, alongside the grid.
#
# Reaching it is less intuitive than it sounds: on a fisheye the edge of the frame
# looks out at roughly 60-70 degrees off the optical axis, so the board has to sit
# almost beside the lens, not in front of it, and will be well out of frame.
PERIPHERAL_FRACTION = 0.60   # of the max radius, matching calibrate_fisheye.py
PERIPHERAL_TARGET = 0.15     # share of saved corners that must land out there


class Capture(Node):
    def __init__(self, args):
        super().__init__("capture_calib")
        self.args = args
        dictionary = cv2.aruco.getPredefinedDictionary(DICTS[args.dict])
        # Square and marker length only matter as a ratio here; the metric size is
        # applied later, at calibration time, from the measured printout.
        self.board = cv2.aruco.CharucoBoard(
            (args.squares_x, args.squares_y), 1.0, args.marker_ratio, dictionary)
        self.detector = cv2.aruco.CharucoDetector(self.board)

        self.cells = np.zeros((args.grid_y, args.grid_x), dtype=int)
        self.saved = 0
        self.last_save = 0.0
        self.shape = None
        self.n_corners = 0
        self.n_peripheral = 0
        os.makedirs(args.out, exist_ok=True)

        self.resume()
        self.create_subscription(CompressedImage, args.topic, self.on_image, 10)
        self.get_logger().info(f"listening on {args.topic}, writing to {args.out}/")

    def resume(self):
        """Fold any views already in the output directory into the tally.

        A session usually ends because the edge coverage is still short, and the
        fix is to add a handful of views rather than redo the lot. Without this,
        a second run would restart the numbering and overwrite the first.
        """
        existing = sorted(glob.glob(os.path.join(self.args.out, "view_*.png")))
        if not existing:
            return
        for path in existing:
            gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            if gray is None:
                continue
            self.shape = gray.shape
            corners, ch_ids, _, _ = self.detector.detectBoard(gray)
            if ch_ids is None or len(ch_ids) < MIN_CORNERS:
                continue
            for c in self.cells_covered(corners):
                self.cells[c] += 1
            self.n_corners += len(corners.reshape(-1, 2))
            self.n_peripheral += self.peripheral_count(corners)
        self.saved = len(existing)
        self.get_logger().info(
            f"resuming from {self.saved} existing views, "
            f"edge coverage {self.peripheral_fraction() * 100:.1f}%")

    def peripheral_count(self, corners):
        h, w = self.shape
        r = np.linalg.norm(corners.reshape(-1, 2) - np.array([w / 2.0, h / 2.0]), axis=1)
        return int((r >= PERIPHERAL_FRACTION * np.hypot(w / 2.0, h / 2.0)).sum())

    def peripheral_fraction(self):
        return (self.n_peripheral / self.n_corners) if self.n_corners else 0.0

    def cells_covered(self, corners):
        h, w = self.shape
        cx = np.clip((corners[:, 0, 0] / w * self.args.grid_x).astype(int),
                     0, self.args.grid_x - 1)
        cy = np.clip((corners[:, 0, 1] / h * self.args.grid_y).astype(int),
                     0, self.args.grid_y - 1)
        return set(zip(cy.tolist(), cx.tolist()))

    def on_image(self, msg):
        buf = np.frombuffer(bytes(msg.data), np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is None:
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        self.shape = gray.shape

        ch_corners, ch_ids, m_corners, m_ids = self.detector.detectBoard(gray)
        n = 0 if ch_ids is None else len(ch_ids)

        view = frame.copy()
        if m_ids is not None and len(m_ids):
            cv2.aruco.drawDetectedMarkers(view, m_corners, m_ids)
        if n:
            cv2.aruco.drawDetectedCornersCharuco(view, ch_corners, ch_ids, (0, 255, 0))

        saved_now = False
        peri = self.peripheral_count(ch_corners) if n else 0
        if n >= MIN_CORNERS and time.time() - self.last_save > MIN_SAVE_INTERVAL:
            covered = self.cells_covered(ch_corners)
            needs_cell = any(self.cells[c] < self.args.per_cell for c in covered)
            # Keep taking edge views even once the grid is full: the grid can be
            # satisfied long before there are enough corners far from the centre.
            needs_edge = peri >= 3 and self.peripheral_fraction() < PERIPHERAL_TARGET
            if needs_cell or needs_edge:
                self.store(gray, covered, ch_corners)
                saved_now = True

        self.draw_overlay(view, n, peri, saved_now)
        cv2.imshow("fisheye calibration capture", view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            raise KeyboardInterrupt
        if key == ord(" ") and n >= MIN_CORNERS:
            self.store(gray, self.cells_covered(ch_corners), ch_corners)

    def store(self, gray, covered, corners):
        path = os.path.join(self.args.out, f"view_{self.saved:03d}.png")
        cv2.imwrite(path, gray)
        for c in covered:
            self.cells[c] += 1
        self.n_corners += len(corners.reshape(-1, 2))
        self.n_peripheral += self.peripheral_count(corners)
        self.saved += 1
        self.last_save = time.time()

    def draw_overlay(self, view, n_corners, peri_now, saved_now):
        h, w = view.shape[:2]
        # Ring marking where the "periphery" begins: corners must land outside it.
        cv2.circle(view, (w // 2, h // 2),
                   int(PERIPHERAL_FRACTION * np.hypot(w / 2.0, h / 2.0)),
                   (0, 165, 255), 1, cv2.LINE_AA)
        gx, gy = self.args.grid_x, self.args.grid_y
        overlay = view.copy()
        for j in range(gy):
            for i in range(gx):
                x0, x1 = int(i * w / gx), int((i + 1) * w / gx)
                y0, y1 = int(j * h / gy), int((j + 1) * h / gy)
                done = self.cells[j, i]
                frac = min(1.0, done / self.args.per_cell)
                color = (0, int(60 + 120 * frac), int(140 * (1 - frac)))
                cv2.rectangle(overlay, (x0, y0), (x1, y1), color, -1)
                cv2.putText(view, str(done), (x0 + 4, y1 - 6),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.addWeighted(overlay, 0.18, view, 0.82, 0, view)
        for i in range(1, gx):
            cv2.line(view, (int(i * w / gx), 0), (int(i * w / gx), h), (90, 90, 90), 1)
        for j in range(1, gy):
            cv2.line(view, (0, int(j * h / gy)), (w, int(j * h / gy)), (90, 90, 90), 1)

        remaining = int((self.cells < self.args.per_cell).sum())
        pf = self.peripheral_fraction()
        edge_ok = pf >= PERIPHERAL_TARGET
        done = remaining == 0 and edge_ok

        cv2.rectangle(view, (0, 0), (w, 44), (0, 0, 0), -1)
        cv2.putText(view, f"saved {self.saved}   corners {n_corners}   cells left {remaining}",
                    (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 255, 0) if remaining == 0 else (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(view,
                    f"edge {pf * 100:4.1f}% / {PERIPHERAL_TARGET * 100:.0f}%"
                    f"   this view {peri_now}",
                    (6, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 255, 0) if edge_ok else (0, 165, 255), 1, cv2.LINE_AA)
        if saved_now:
            cv2.rectangle(view, (0, 0), (w - 1, h - 1), (0, 255, 0), 6)
        if not edge_ok:
            cv2.putText(view, "hold the board BESIDE the lens, half out of frame",
                        (6, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.44,
                        (0, 165, 255), 1, cv2.LINE_AA)
        if done:
            cv2.putText(view, "COVERAGE COMPLETE - press Q", (6, h - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topic", default="/duckiedrone01/camera_node/image/compressed")
    ap.add_argument("--out", default="tools/calibration/views")
    ap.add_argument("--squares-x", type=int, default=6)
    ap.add_argument("--squares-y", type=int, default=8)
    ap.add_argument("--marker-ratio", type=float, default=0.75)
    ap.add_argument("--dict", choices=sorted(DICTS), default="5X5_100")
    ap.add_argument("--grid-x", type=int, default=4)
    ap.add_argument("--grid-y", type=int, default=5)
    ap.add_argument("--per-cell", type=int, default=3,
                    help="accepted views required per grid cell (default: 3)")
    args, ros_args = ap.parse_known_args()

    rclpy.init(args=ros_args)
    node = Capture(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        print(f"\n{node.saved} views written to {args.out}/")
        print(f"next: python3 tools/calibration/calibrate_fisheye.py --square-mm <measured>")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
