#!/usr/bin/env python3
"""Generate the printable AprilTag sheets and a floor plan for tag_localizer.

    python3 tools/calibration/make_apriltags.py --tag-mm 160

The tag identities and their positions come straight from tag_localizer, so the
printed set and the map the node believes in cannot drift apart.

Two things decide whether the localisation is right, and neither is the printing:

The MEASURED tag size. Unlike the calibration board, this one genuinely sets the
scale: solvePnP recovers distance from how large a square of known side appears,
so a tag 3% smaller than you told the node puts every pose 3% off, consistently
and invisibly. Measure the black square -- its outer edge, not the white margin --
once printed, and pass that to tag_localizer's `tag_size`.

Laying them out correctly. Eleven tags at 0.4 m spacing with the right id in the
right cell is easy to get subtly wrong, and a swapped pair corrupts the estimate
without ever looking broken. That is what the floor plan is for: print it, keep it
beside you, and check each tag against it.
"""

import argparse
import os
import sys

import cv2
import numpy as np

if tuple(int(x) for x in cv2.__version__.split(".")[:2]) < (4, 7):
    raise SystemExit(f"OpenCV {cv2.__version__} is too old; 4.7+ is needed")

PAPER_MM = {"a4": (210.0, 297.0), "a3": (297.0, 420.0), "letter": (215.9, 279.4)}


def load_map():
    """Take the layout from tag_localizer so there is a single source of truth."""
    here = os.path.dirname(os.path.abspath(__file__))
    pkg = os.path.join(here, "..", "..", "src", "duckiedrone_dd24")
    sys.path.insert(0, os.path.abspath(pkg))
    from duckiedrone_dd24.tag_localizer import DEFAULT_MAP
    return DEFAULT_MAP


def mm_to_px(mm, dpi):
    return int(round(mm * dpi / 25.4))


def tag_page(tag_id, tag_mm, paper, dpi):
    page_w, page_h = PAPER_MM[paper]
    page = np.full((mm_to_px(page_h, dpi), mm_to_px(page_w, dpi)), 255, np.uint8)
    side = mm_to_px(tag_mm, dpi)
    if side > min(page.shape) - mm_to_px(20, dpi):
        raise SystemExit(f"a {tag_mm:g} mm tag does not fit on {paper.upper()}")

    img = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), tag_id, side)
    x0 = (page.shape[1] - side) // 2
    y0 = (page.shape[0] - side) // 2
    page[y0:y0 + side, x0:x0 + side] = img

    # Corner ticks marking the black square, so the measurement is unambiguous.
    t = mm_to_px(6, dpi)
    for (px, py) in [(x0, y0), (x0 + side, y0), (x0, y0 + side), (x0 + side, y0 + side)]:
        cv2.line(page, (px - t, py), (px + t, py), 0, 1)
        cv2.line(page, (px, py - t), (px, py + t), 0, 1)

    s = dpi / 300.0
    cv2.putText(page, f"id {tag_id}", (x0, y0 - mm_to_px(6, dpi)),
                cv2.FONT_HERSHEY_SIMPLEX, 1.4 * s, 0, max(2, int(3 * s)), cv2.LINE_AA)
    cv2.putText(page, f"36h11   nominal {tag_mm:g} mm black square   MEASURE IT",
                (x0, y0 + side + mm_to_px(10, dpi)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5 * s, 0, max(1, int(s)), cv2.LINE_AA)
    return page


def floor_plan(tag_map, tag_mm, paper, dpi):
    """Top-down placement guide. x points forward, y points left, as the node reads it."""
    page_w, page_h = PAPER_MM[paper]
    page = np.full((mm_to_px(page_h, dpi), mm_to_px(page_w, dpi)), 255, np.uint8)
    xs = [p[0] for p in tag_map.values()]
    ys = [p[1] for p in tag_map.values()]
    tag_m = tag_mm / 1000.0
    # Leave room for the squares themselves, or the outer ones run off the sheet.
    span_x = (max(xs) - min(xs)) + tag_m * 2.2
    span_y = (max(ys) - min(ys)) + tag_m * 2.2

    left = mm_to_px(16, dpi)
    top = mm_to_px(36, dpi)
    bottom = mm_to_px(14, dpi)
    usable_w = page.shape[1] - 2 * left
    usable_h = page.shape[0] - top - bottom
    # y (left) runs across the page, x (forward) runs up it.
    scale = min(usable_w / span_y, usable_h / span_x)

    mid_x = (max(xs) + min(xs)) / 2.0
    mid_y = (max(ys) + min(ys)) / 2.0
    ctr_u = left + usable_w / 2.0
    ctr_v = top + usable_h / 2.0

    def to_px(x, y):
        return (int(ctr_u - (y - mid_y) * scale), int(ctr_v - (x - mid_x) * scale))

    s = dpi / 300.0
    th = max(1, int(s))
    cv2.putText(page, "DD24 tag floor plan", (left, mm_to_px(15, dpi)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.95 * s, 0, max(2, int(2 * s)), cv2.LINE_AA)
    cv2.putText(page, "x forward (drone's nose), y left.  0.4 m between tag centres.  "
                      f"squares drawn to scale at {tag_mm:g} mm.",
                (left, mm_to_px(23, dpi)), cv2.FONT_HERSHEY_SIMPLEX, 0.40 * s, 0,
                th, cv2.LINE_AA)
    cv2.putText(page, "lay each tag flat, upright as printed, all facing the same way",
                (left, mm_to_px(29, dpi)), cv2.FONT_HERSHEY_SIMPLEX, 0.40 * s, 0,
                th, cv2.LINE_AA)

    half = max(int(tag_m * scale / 2), mm_to_px(3, dpi))
    for tag_id, (x, y) in sorted(tag_map.items()):
        u, v = to_px(x, y)
        cv2.rectangle(page, (u - half, v - half), (u + half, v + half), 0, max(2, int(2 * s)))
        label = str(tag_id)
        (tw, tht), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 1.1 * s, max(2, int(2 * s)))
        cv2.putText(page, label, (u - tw // 2, v + tht // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.1 * s, 0, max(2, int(2 * s)), cv2.LINE_AA)
        coord = f"({x:+.1f}, {y:+.1f})"
        (cw, _), _ = cv2.getTextSize(coord, cv2.FONT_HERSHEY_SIMPLEX, 0.38 * s, th)
        cv2.putText(page, coord, (u - cw // 2, v + half + mm_to_px(5, dpi)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38 * s, 0, th, cv2.LINE_AA)

    ou, ov = to_px(0.0, 0.0)
    cv2.drawMarker(page, (ou, ov), 0, cv2.MARKER_TILTED_CROSS, mm_to_px(9, dpi), max(2, int(2 * s)))
    cv2.putText(page, "origin: drone takes off here, no tag", (ou - mm_to_px(22, dpi),
                ov + mm_to_px(9, dpi)), cv2.FONT_HERSHEY_SIMPLEX, 0.38 * s, 0, th, cv2.LINE_AA)

    au, av = to_px(max(xs) + tag_m * 1.05, mid_y)
    cv2.arrowedLine(page, (au, av + mm_to_px(8, dpi)), (au, av), 0, max(2, int(2 * s)),
                    tipLength=0.35)
    cv2.putText(page, "+x forward", (au + mm_to_px(4, dpi), av + mm_to_px(6, dpi)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42 * s, 0, th, cv2.LINE_AA)
    lu, lv = to_px(mid_x, max(ys) + tag_m * 0.9)
    cv2.arrowedLine(page, (lu + mm_to_px(11, dpi), lv), (lu, lv), 0, max(2, int(2 * s)),
                    tipLength=0.35)
    cv2.putText(page, "+y left", (lu, lv - mm_to_px(4, dpi)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42 * s, 0, th, cv2.LINE_AA)
    return page


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tag-mm", type=float, default=160.0,
                    help="side of the black square in mm (tag_localizer default: 160)")
    ap.add_argument("--paper", choices=sorted(PAPER_MM), default="a4")
    ap.add_argument("--dpi", type=int, default=300)
    ap.add_argument("--out", default="tools/calibration/apriltags")
    args = ap.parse_args()

    tag_map = load_map()
    print(f"{len(tag_map)} tags from tag_localizer.DEFAULT_MAP: "
          f"{sorted(tag_map)}")

    pages = [floor_plan(tag_map, args.tag_mm, args.paper, args.dpi)]
    pages += [tag_page(i, args.tag_mm, args.paper, args.dpi) for i in sorted(tag_map)]

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    try:
        from PIL import Image
        imgs = [Image.fromarray(p) for p in pages]
        pdf = f"{args.out}.pdf"
        imgs[0].save(pdf, "PDF", resolution=float(args.dpi),
                     save_all=True, append_images=imgs[1:])
        print(f"wrote {pdf}  ({len(pages)} pages: floor plan first, then one tag each)")
    except ImportError:
        for n, p in enumerate(pages):
            cv2.imwrite(f"{args.out}_{n:02d}.png", p)
        print(f"PIL missing; wrote {len(pages)} PNGs as {args.out}_NN.png")

    print("\nprint at 100% scale, then MEASURE a printed black square and set")
    print("tag_localizer's tag_size to the measured value in metres")


if __name__ == "__main__":
    main()
