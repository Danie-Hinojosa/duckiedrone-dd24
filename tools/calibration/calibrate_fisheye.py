#!/usr/bin/env python3
"""Fit the equidistant fisheye model to the views captured by capture_calib.py.

    python3 tools/calibration/calibrate_fisheye.py

--square-mm does NOT need to be accurate, and it is optional for that reason.
Scaling the board scales the estimated board poses and leaves the camera
parameters untouched, which is easy to confirm: running this script over the same
views with 29, 30 and 50 mm returns identical fx, fy, cx and cy, and distortion
coefficients agreeing to five decimals. So a printer that shrank the sheet costs
nothing here.

What does have to be measured carefully is the printed AprilTag, later. That one
sets the metric scale of every pose tag_localizer reports, through its `tag_size`
parameter.

The output is written in the form tag_localizer reads (focal_px, cx, cy,
fisheye_d). That node assumes a single focal length for both axes, so if the fit
comes back with fx and fy far apart this script says so rather than quietly
averaging a bad fit.
"""

import argparse
import glob
import os

import cv2
import numpy as np

DICTS = {
    "4X4_50": cv2.aruco.DICT_4X4_50,
    "5X5_100": cv2.aruco.DICT_5X5_100,
    "6X6_250": cv2.aruco.DICT_6X6_250,
}
# CharucoDetector landed in OpenCV 4.7, and some machines still carry an older
# build alongside the current one (python3 -I picks it up here, for instance).
if tuple(int(x) for x in cv2.__version__.split(".")[:2]) < (4, 7):
    raise SystemExit(f"OpenCV {cv2.__version__} is too old; 4.7+ is needed for ChArUco")

MIN_CORNERS = 8
# Ten views can pass every other check and still produce a model that folds back
# on itself near the image border. Thirty-ish well spread views is the real target.
MIN_VIEWS = 20


def collect(paths, board, detector, verbose):
    obj_all = board.getChessboardCorners().astype(np.float64)
    objp, imgp, used, size = [], [], [], None
    for p in paths:
        gray = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        if size is None:
            size = (gray.shape[1], gray.shape[0])
        elif (gray.shape[1], gray.shape[0]) != size:
            print(f"  skip {os.path.basename(p)}: size differs from the rest")
            continue
        cc, ci, _, _ = detector.detectBoard(gray)
        if ci is None or len(ci) < MIN_CORNERS:
            if verbose:
                print(f"  skip {os.path.basename(p)}: {0 if ci is None else len(ci)} corners")
            continue
        ids = ci.flatten()
        objp.append(obj_all[ids].reshape(1, -1, 3))
        imgp.append(cc.reshape(1, -1, 2).astype(np.float64))
        used.append(p)
    return objp, imgp, used, size


def coverage_report(imgp, size):
    """Report how far from the image centre the detected corners actually reach.

    This matters more than the RMS, and is not visible in it. The fisheye
    coefficients are strongly correlated, so a fit with no data near the edges
    still matches the points it was given while extrapolating nonsense outside
    them. In a synthetic test against a known camera, a fit with almost no
    peripheral corners scored 0.20 px RMS -- indistinguishable from a good one --
    yet its mapping was off by 8.6 degrees out at the edges, about 68 mm of
    lateral error on a tag one metre away. Adding peripheral views brought that
    to 0.11 degrees and 2 mm with an identical RMS.
    """
    w, h = size
    centre = np.array([w / 2.0, h / 2.0])
    r_max = float(np.hypot(w / 2.0, h / 2.0))
    pts = np.vstack([p.reshape(-1, 2) for p in imgp])
    r = np.linalg.norm(pts - centre, axis=1) / r_max

    print("\ncorner coverage (distance from image centre):")
    bands = [(0.0, 0.3, "centre"), (0.3, 0.6, "middle"), (0.6, 1.01, "periphery")]
    for lo, hi, label in bands:
        frac = float(((r >= lo) & (r < hi)).mean())
        bar = "#" * int(round(frac * 40))
        print(f"  {label:10s} {frac * 100:5.1f}%  {bar}")

    peripheral = float((r >= 0.6).mean())
    if peripheral < 0.10:
        print(f"\n  WARNING: only {peripheral * 100:.1f}% of corners sit in the outer")
        print("  third of the frame. The fit will look fine and be wrong at the edges.")
        print("  Capture more views with the board pushed into the corners, partly")
        print("  out of frame, before trusting this result.")
    return peripheral


def roundtrip_error(K, D, size):
    """Mean pixel error of undistort-then-redistort in the outer third of the frame.

    Neither the RMS nor the corner coverage catches the worst failure mode: the
    distortion polynomial folding back on itself past some angle, so that pixels
    near the border map to the wrong ray entirely -- by up to 179 degrees in
    testing, while the RMS stayed under half a pixel. Undistorting a grid and
    distorting it straight back exposes it. A sound model returns each pixel to
    within about a pixel; a folded one misses by tens or hundreds.
    """
    w, h = size
    us, vs = np.meshgrid(np.linspace(1, w - 2, 30), np.linspace(1, h - 2, 40))
    pts = np.stack([us.ravel(), vs.ravel()], 1).reshape(-1, 1, 2).astype(np.float64)
    norm = cv2.fisheye.undistortPoints(pts, K, D)
    back = cv2.fisheye.distortPoints(norm.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    err = np.linalg.norm(back - pts.reshape(-1, 2), axis=1)
    r = np.linalg.norm(pts.reshape(-1, 2) - np.array([w / 2.0, h / 2.0]), axis=1)
    return float(err[r >= 0.6 * np.hypot(w / 2.0, h / 2.0)].mean())


def report_sanity(K, D, size, label, limits):
    reach, fold, need = limits
    outer = roundtrip_error(K, D, size)
    print(f"\nchosen model: {label}")
    print(f"  reaches {reach:.0f} px from the optical centre, folds over at "
          f"{fold:.1f} deg; the far corner sits at {need:.0f} px")
    print(f"  undistort/redistort in the outer third: {outer:.2f} px")
    if outer > 5.0 or reach < need:
        print("  FAILED: not invertible out to the image corners. Do not use it.")
        print("  Capture more views with the board right at the edge of the frame.")
    elif outer > 2.0 or reach < RADIUS_MARGIN * need:
        print("  WARNING: little margin. Poses far off-axis will be shaky.")
    else:
        print("  OK: the model is well behaved across the whole frame.")
    return outer


def per_view_error(objp, imgp, K, D, rvecs, tvecs):
    errs = []
    for o, i, r, t in zip(objp, imgp, rvecs, tvecs):
        proj, _ = cv2.fisheye.projectPoints(o, r, t, K, D)
        errs.append(float(np.sqrt(np.mean(np.sum(
            (proj.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, axis=1)))))
    return np.array(errs)


# Fewer distortion terms, in the order they get given up. All four coefficients
# let the polynomial double back before it reaches the image corners, which makes
# the model unusable exactly where the lens bends light most. On real data from
# this camera the extra terms bought nothing anyway: the RMS moved by 0.002 px
# across this whole ladder while the top rung failed the invertibility check and
# every other rung passed it perfectly.
MODEL_LADDER = [
    (0, "k1 k2 k3 k4"),
    (cv2.fisheye.CALIB_FIX_K4, "k1 k2 k3"),
    (cv2.fisheye.CALIB_FIX_K3 | cv2.fisheye.CALIB_FIX_K4, "k1 k2"),
    (cv2.fisheye.CALIB_FIX_K2 | cv2.fisheye.CALIB_FIX_K3
     | cv2.fisheye.CALIB_FIX_K4, "k1"),
]
RADIUS_MARGIN = 1.05  # the model must reach past the far corner, not just to it


def fit(objp, imgp, size, extra_flags=0):
    K = np.eye(3)
    D = np.zeros((4, 1))
    flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
             | extra_flags)
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-7)
    rms, K, D, rvecs, tvecs = cv2.fisheye.calibrate(
        objp, imgp, size, K, D, flags=flags, criteria=crit)
    return rms, K, D, rvecs, tvecs


def model_limits(K, D, size):
    """Largest image radius the fitted model can describe, and the one it must.

    r = f * theta_d, and theta_d stops increasing once the distortion polynomial
    turns over. Past that angle the mapping is no longer one-to-one and there is
    simply no ray corresponding to those pixels, so any pose derived from them is
    fiction.
    """
    w, h = size
    f = (K[0, 0] + K[1, 1]) / 2.0
    k = D.flatten()
    th = np.linspace(0, 2.0, 4000)
    th_d = th * (1 + k[0] * th**2 + k[1] * th**4 + k[2] * th**6 + k[3] * th**8)
    i = int(np.argmax(th_d))
    reach = float(f * th_d[i])
    cx, cy = K[0, 2], K[1, 2]
    need = max(float(np.hypot(x - cx, y - cy))
               for x, y in [(0, 0), (w, 0), (0, h), (w, h)])
    return reach, float(np.degrees(th[i])), need


def fit_adaptive(objp, imgp, size, verbose=True):
    """Take the richest distortion model that still inverts across the frame."""
    if verbose:
        print(f"\n{'model':12s} {'RMS px':>8s} {'reach px':>9s} {'folds at':>9s} "
              f"{'roundtrip':>10s}")
    fallback = None
    for extra, label in MODEL_LADDER:
        try:
            rms, K, D, rvecs, tvecs = fit(objp, imgp, size, extra)
        except cv2.error as e:
            if verbose:
                print(f"{label:12s} failed: {str(e).splitlines()[0][:40]}")
            continue
        reach, fold, need = model_limits(K, D, size)
        outer = roundtrip_error(K, D, size)
        ok = outer <= 2.0 and reach >= RADIUS_MARGIN * need
        if verbose:
            print(f"{label:12s} {rms:8.4f} {reach:9.0f} {fold:8.1f}d "
                  f"{outer:9.2f}  {'OK' if ok else 'rejected'}")
        if ok:
            return rms, K, D, rvecs, tvecs, label, (reach, fold, need)
        fallback = fallback or (rms, K, D, rvecs, tvecs, label, (reach, fold, need))
    return fallback


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--views", default="tools/calibration/views")
    ap.add_argument("--square-mm", type=float, default=30.0,
                    help="printed square size in mm; only scales the reported board "
                         "poses, not the camera parameters (default: 30)")
    ap.add_argument("--squares-x", type=int, default=6)
    ap.add_argument("--squares-y", type=int, default=8)
    ap.add_argument("--marker-ratio", type=float, default=0.75)
    ap.add_argument("--dict", choices=sorted(DICTS), default="5X5_100")
    ap.add_argument("--drop-worst", type=float, default=2.0,
                    help="re-fit without views whose error exceeds this many RMS")
    ap.add_argument("--out", default="tools/calibration/fisheye.yaml")
    ap.add_argument("--preview", default="tools/calibration/undistorted.png")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    sq = args.square_mm / 1000.0  # metres: tag_localizer works in metres
    dictionary = cv2.aruco.getPredefinedDictionary(DICTS[args.dict])
    board = cv2.aruco.CharucoBoard((args.squares_x, args.squares_y), sq,
                                   sq * args.marker_ratio, dictionary)
    detector = cv2.aruco.CharucoDetector(board)

    paths = sorted(glob.glob(os.path.join(args.views, "*.png")))
    if not paths:
        raise SystemExit(f"no images in {args.views}/ -- run capture_calib.py first")
    print(f"reading {len(paths)} images from {args.views}/")

    objp, imgp, used, size = collect(paths, board, detector, args.verbose)
    print(f"{len(objp)} usable views at {size[0]}x{size[1]}")
    if len(objp) < MIN_VIEWS:
        raise SystemExit(f"need at least {MIN_VIEWS} usable views, got {len(objp)}")

    coverage_report(imgp, size)

    result = fit_adaptive(objp, imgp, size)
    if result is None:
        raise SystemExit("every distortion model failed to fit these views")
    rms, K, D, rvecs, tvecs, label, limits = result
    errs = per_view_error(objp, imgp, K, D, rvecs, tvecs)
    print(f"\nfirst fit: RMS {rms:.4f} px   worst view {errs.max():.3f} px")

    keep = errs <= args.drop_worst * errs.mean()
    if keep.sum() >= MIN_VIEWS and keep.sum() < len(objp):
        dropped = [os.path.basename(used[i]) for i in np.where(~keep)[0]]
        print(f"dropping {len(dropped)} outlier view(s): {', '.join(dropped)}")
        objp = [o for o, k in zip(objp, keep) if k]
        imgp = [i for i, k in zip(imgp, keep) if k]
        used = [u for u, k in zip(used, keep) if k]
        result = fit_adaptive(objp, imgp, size, verbose=False)
        rms, K, D, rvecs, tvecs, label, limits = result
        errs = per_view_error(objp, imgp, K, D, rvecs, tvecs)
        print(f"refit:     RMS {rms:.4f} px   worst view {errs.max():.3f} px")

    outer = report_sanity(K, D, size, label, limits)

    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    focal = float((fx + fy) / 2.0)
    d = [float(x) for x in D.flatten()]

    print("\n--- result ---")
    print(f"  fx = {fx:.3f}   fy = {fy:.3f}   (spread {abs(fx - fy) / focal * 100:.2f}%)")
    print(f"  cx = {cx:.3f}   cy = {cy:.3f}   (image centre is "
          f"{size[0] / 2:.1f}, {size[1] / 2:.1f})")
    print(f"  D  = [{', '.join(f'{x:.6f}' for x in d)}]")

    if rms > 1.0:
        print("\n  WARNING: RMS above 1 px. Usually a warped printout, motion blur,")
        print("  or too few views near the edges of the frame.")
    if abs(fx - fy) / focal > 0.02:
        print("\n  WARNING: fx and fy differ by more than 2%. tag_localizer assumes a")
        print("  single focal length, so this fit does not fit its model. Capture more")
        print("  views with the board tilted in BOTH axes before trusting focal_px.")

    with open(args.out, "w") as f:
        f.write("# Generated by tools/calibration/calibrate_fisheye.py\n")
        f.write(f"# measured square: {args.square_mm} mm   views: {len(used)}   "
                f"RMS: {rms:.4f} px\n")
        f.write("/**/tag_localizer:\n  ros__parameters:\n")
        f.write(f"    focal_px: {focal:.4f}\n    cx: {cx:.4f}\n    cy: {cy:.4f}\n")
        f.write(f"    fisheye_d: [{', '.join(f'{x:.8f}' for x in d)}]\n")
    print(f"\nwrote {args.out}")

    if args.preview and used:
        gray = cv2.imread(used[0], cv2.IMREAD_GRAYSCALE)
        newK = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
            K, D, size, np.eye(3), balance=0.0)
        m1, m2 = cv2.fisheye.initUndistortRectifyMap(K, D, np.eye(3), newK, size, cv2.CV_16SC2)
        und = cv2.remap(gray, m1, m2, cv2.INTER_LINEAR)
        cv2.imwrite(args.preview, np.hstack([gray, und]))
        print(f"wrote {args.preview}  (left: raw, right: undistorted -- straight "
              f"edges should look straight)")


if __name__ == "__main__":
    main()
