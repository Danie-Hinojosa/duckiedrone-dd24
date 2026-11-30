#!/usr/bin/env python3
"""Generate a printable ChArUco board for calibrating the DD24's fisheye camera.

A ChArUco board is used rather than a plain chessboard because the lens covers
about 160 degrees: the board has to be pushed right into the corners of the frame
to pin down the distortion, and there it is usually half out of view. A plain
chessboard needs every inner corner visible or the whole view is discarded, while
ChArUco identifies each corner by its neighbouring markers and copes with partial
views.

The marker dictionary deliberately differs from the 36h11 family that
tag_localizer uses for localisation, so a board left in the scene can never be
mistaken for a localisation tag.

Glue the printed sheet flat onto something rigid. Flatness is what matters: any
warp in the paper is read as lens distortion and corrupts the fit.

The printed scale, by contrast, does not matter. Scaling the board scales the
estimated board poses and leaves the camera parameters untouched, so a printer
that shrinks the page costs nothing. Print at 100% anyway if you can, but do not
go hunting for a caliper -- save that for the AprilTags, whose measured size does
set the scale of every pose tag_localizer reports.

    python3 tools/calibration/make_charuco.py --paper a4 --square-mm 30
"""

import argparse
import os

import cv2
import numpy as np

PAPER_MM = {"a4": (210.0, 297.0), "a3": (297.0, 420.0), "letter": (215.9, 279.4)}
DICTS = {
    "4X4_50": cv2.aruco.DICT_4X4_50,
    "5X5_100": cv2.aruco.DICT_5X5_100,
    "6X6_250": cv2.aruco.DICT_6X6_250,
}
MARGIN_MM = 12.0
CAPTION_MM = 14.0


def mm_to_px(mm, dpi):
    return int(round(mm * dpi / 25.4))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--paper", choices=sorted(PAPER_MM), default="a4")
    ap.add_argument("--square-mm", type=float, default=30.0,
                    help="side of one chessboard square in mm (default: 30)")
    ap.add_argument("--marker-ratio", type=float, default=0.75,
                    help="marker side as a fraction of the square (default: 0.75)")
    ap.add_argument("--dict", choices=sorted(DICTS), default="5X5_100")
    ap.add_argument("--dpi", type=int, default=300)
    ap.add_argument("--out", default="tools/calibration/charuco_board")
    args = ap.parse_args()

    page_w_mm, page_h_mm = PAPER_MM[args.paper]
    usable_w = page_w_mm - 2 * MARGIN_MM
    usable_h = page_h_mm - 2 * MARGIN_MM - CAPTION_MM
    sx = int(usable_w // args.square_mm)
    sy = int(usable_h // args.square_mm)
    if sx < 3 or sy < 3:
        raise SystemExit(f"{args.square_mm} mm squares do not fit on {args.paper}")

    marker_mm = args.square_mm * args.marker_ratio
    dictionary = cv2.aruco.getPredefinedDictionary(DICTS[args.dict])
    board = cv2.aruco.CharucoBoard((sx, sy), args.square_mm, marker_mm, dictionary)

    board_px = (mm_to_px(sx * args.square_mm, args.dpi),
                mm_to_px(sy * args.square_mm, args.dpi))
    board_img = board.generateImage(board_px, marginSize=0, borderBits=1)

    page = np.full((mm_to_px(page_h_mm, args.dpi), mm_to_px(page_w_mm, args.dpi)),
                   255, dtype=np.uint8)
    x0 = (page.shape[1] - board_img.shape[1]) // 2
    y0 = mm_to_px(MARGIN_MM, args.dpi)
    page[y0:y0 + board_img.shape[0], x0:x0 + board_img.shape[1]] = board_img

    caption = (f"ChArUco {sx}x{sy}  square={args.square_mm:g}mm  "
               f"marker={marker_mm:g}mm  dict={args.dict}  "
               f"GLUE FLAT ON A RIGID BOARD - FLATNESS MATTERS, EXACT SCALE DOES NOT")
    scale = args.dpi / 300.0
    cv2.putText(page, caption, (x0, y0 + board_img.shape[0] + mm_to_px(8, args.dpi)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5 * scale, 0, max(1, int(scale)), cv2.LINE_AA)

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    png = f"{args.out}.png"
    cv2.imwrite(png, page)
    print(f"wrote {png}  ({sx}x{sy} squares, {args.square_mm:g} mm, {args.dict})")

    # A PDF carries the physical size, so the printer has no reason to rescale.
    try:
        from PIL import Image
        pdf = f"{args.out}.pdf"
        Image.fromarray(page).save(pdf, "PDF", resolution=float(args.dpi))
        print(f"wrote {pdf}  <- print this one, at 100% scale")
    except ImportError:
        print("PIL not available: print the PNG at 100% scale instead")

    print(f"\nboard covers {sx * args.square_mm:g} x {sy * args.square_mm:g} mm on "
          f"{args.paper.upper()}")
    print("glue it flat on something rigid; the exact printed scale does not "
          "affect the camera parameters")


if __name__ == "__main__":
    main()
