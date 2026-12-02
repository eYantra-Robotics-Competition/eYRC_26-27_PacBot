#!/usr/bin/env python3
"""
Lens calibration for maze_localize.py with a printed checkerboard -- no ROS needed.

Hold the board in front of the camera and move it around. A view is captured
automatically whenever the board is held still somewhere new; the X / Y / Size
/ Skew bars (as in ROS's camera_calibration) fill as the views cover the image.
Press c to calibrate: the result is saved to camera_calibration.json, which
maze_localize.py loads by itself at startup.

Board: 15 x 9 squares of 17 mm -- the calib.io pattern "9x15 | Checker Size:
17 mm" -- or print the same board with --pattern. For the lens model only the
board's flatness matters, not its exact print scale.

Run:  python3 calibrate_camera.py                    live, from maze_localize's camera
      python3 calibrate_camera.py --images DIR       from photos already taken
      python3 calibrate_camera.py --pattern board.pdf
Keys: space capture now, u undo last view, c calibrate and save,
      d toggle undistorted view, q quit
"""

import argparse
import datetime
import glob
import json
import math
import os
import sys
import time

import cv2
import numpy as np

import maze_localize as ml

# --- Board (counted in squares, as printed) ---
BOARD_COLS = 15
BOARD_ROWS = 9
SQUARE_MM = 17.0

# --- Capturing ---
MIN_VIEWS = 15            # calibration refuses to run with fewer
TARGET_VIEWS = 30         # enough for a solid result
STILL_PX = 2.0            # board must move less than this between frames (no motion blur)
NEW_VIEW_DISTANCE = 0.2   # a view must differ this much in (x, y, size, skew) from every
                          # captured one -- the same rule ROS's camera_calibration uses
CAPTURE_COOLDOWN_S = 0.4
COVERAGE_TARGETS = (("X", 0.7), ("Y", 0.7), ("Size", 0.4), ("Skew", 0.5))   # range to span, as ROS
DETECT_SCALE = 0.5        # live detection runs at half size, then corners are refined at full size
FULL_SIZE_EVERY_N = 3     # when the half-size search misses, a full-size one every this many frames
MIN_SQUARE_PX = 15        # squares smaller than this in the picture: board too far to calibrate with
                          # (a 17 mm square on the floor 2.45 m below the reference camera is ~7 px)

# --- Quality ---
GOOD_RMS_PX = 0.5
OK_RMS_PX = 1.0
OUTLIER_FACTOR = 3.0      # views with more than this x the median error are dropped once

FIND_FLAGS = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE


def pattern_size(cols, rows):
    """OpenCV counts inner corners: (per row, per column)."""
    return cols - 1, rows - 1


def object_points(cols, rows, square_mm):
    nx, ny = pattern_size(cols, rows)
    obj = np.zeros((nx * ny, 3), np.float32)
    obj[:, :2] = np.mgrid[0:nx, 0:ny].T.reshape(-1, 2) * square_mm
    return obj


def find_board(gray, pattern, scale=DETECT_SCALE, fast=True):
    """(N, 2) float32 board corners at full resolution, or None."""
    small = gray if scale == 1 else cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    flags = FIND_FLAGS | (cv2.CALIB_CB_FAST_CHECK if fast else 0)
    found, corners = cv2.findChessboardCorners(small, pattern, flags=flags)
    if not found:
        return None
    corners = ((corners.reshape(-1, 2) + 0.5) / scale - 0.5).astype(np.float32)
    grid = corners.reshape(pattern[1], pattern[0], 2)
    spacing = np.linalg.norm(np.diff(grid, axis=1), axis=2).min()
    half = int(np.clip(spacing * 0.3, 2, 11))   # sub-pixel window well inside one square
    refined = cv2.cornerSubPix(gray, corners.reshape(-1, 1, 2).copy(), (half, half), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01))
    return refined.reshape(-1, 2)


def square_px(corners, pattern):
    """Average size of one board square in the picture, in pixels."""
    grid = corners.reshape(pattern[1], pattern[0], 2)
    return float(np.linalg.norm(np.diff(grid, axis=1), axis=2).mean())


def outline(corners, pattern):
    nx, ny = pattern
    c = corners.reshape(ny, nx, 2)
    return np.array([c[0, 0], c[0, -1], c[-1, -1], c[-1, 0]])


def view_params(corners, pattern, size):
    """(x, y, size, skew) of a view, each 0..1 -- the measures ROS's
    camera_calibration uses to judge how well the views cover the image."""
    w, h = size
    quad = outline(corners, pattern)
    xs, ys = quad[:, 0], quad[:, 1]
    area = 0.5 * abs(np.dot(xs, np.roll(ys, 1)) - np.dot(ys, np.roll(xs, 1)))
    border = math.sqrt(area)
    mx, my = corners.mean(axis=0)
    px = min(1.0, max(0.0, (mx - border / 2) / (w - border)))
    py = min(1.0, max(0.0, (my - border / 2) / (h - border)))
    a, b = quad[0] - quad[1], quad[2] - quad[1]
    angle = math.acos(np.clip(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)), -1.0, 1.0))
    skew = min(1.0, 2.0 * abs(math.pi / 2 - angle))
    return np.array([px, py, math.sqrt(area / (w * h)), skew])


def coverage(params):
    if not params:
        return [0.0] * len(COVERAGE_TARGETS)
    p = np.array(params)
    return [min(1.0, (p[:, i].max() - p[:, i].min()) / target) for i, (_, target) in enumerate(COVERAGE_TARGETS)]


def image_coverage(views, pattern, size, grid=(6, 4)):
    """Fraction of a coarse grid of image cells that some board corner landed
    in, and whether all four corner cells got one -- distortion is largest in
    the image corners, and only measured where the board has been."""
    w, h = size
    covered = np.zeros((grid[1], grid[0]), bool)
    for corners in views:
        i = np.clip((corners[:, 0] * grid[0] / w).astype(int), 0, grid[0] - 1)
        j = np.clip((corners[:, 1] * grid[1] / h).astype(int), 0, grid[1] - 1)
        covered[j, i] = True
    corners_ok = bool(covered[0, 0] and covered[0, -1] and covered[-1, 0] and covered[-1, -1])
    return float(covered.mean()), corners_ok


def calibrate(views, pattern, square_mm, size, fix_k3=True):
    """Calibrate from a list of (N, 2) corner arrays; drops outlier views once."""
    obj = object_points(pattern[0] + 1, pattern[1] + 1, square_mm)
    flags = cv2.CALIB_FIX_K3 if fix_k3 else 0
    used, dropped = list(range(len(views))), []
    while True:
        rms, K, D, rvecs, tvecs = cv2.calibrateCamera(
            [obj] * len(used), [views[i].reshape(-1, 1, 2) for i in used], size, None, None, flags=flags)
        errors = []
        for k, i in enumerate(used):
            proj, _ = cv2.projectPoints(obj, rvecs[k], tvecs[k], K, D)
            errors.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - views[i]) ** 2, axis=1)))))
        limit = max(OUTLIER_FACTOR * float(np.median(errors)), OK_RMS_PX)
        bad = [used[k] for k, e in enumerate(errors) if e > limit]
        if dropped or not bad or len(used) - len(bad) < MIN_VIEWS:
            break
        dropped = bad
        used = [i for i in used if i not in bad]
    area, corners_ok = image_coverage([views[i] for i in used], pattern, size)
    return {"rms": float(rms), "K": K, "D": D.ravel(), "used": used, "dropped": dropped,
            "view_errors": errors, "hfov_deg": math.degrees(2 * math.atan(size[0] / 2 / K[0, 0])),
            "image_coverage": area, "corners_covered": corners_ok, "size": size}


def verdict(rms):
    if rms <= GOOD_RMS_PX:
        return "good"
    if rms <= OK_RMS_PX:
        return "acceptable"
    return "poor"


def report(result):
    """Human-readable summary, with warnings for anything that looks off."""
    K, D, (w, h) = result["K"], result["D"], result["size"]
    lines = [
        f"Calibrated from {len(result['used'])} views"
        + (f" ({len(result['dropped'])} dropped as outliers)" if result["dropped"] else "")
        + f": reprojection error {result['rms']:.3f} px -- {verdict(result['rms'])}.",
        f"  fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  cy {K[1, 2]:.1f}"
        f"  (horizontal field of view {result['hfov_deg']:.0f} deg)",
        "  distortion k1 {:.5f}  k2 {:.5f}  p1 {:.5f}  p2 {:.5f}  k3 {:.5f}".format(*D[:5]),
    ]
    warnings = []
    if result["rms"] > OK_RMS_PX:
        warnings.append("error above 1 px: is the board flat, in focus and held still? Calibrate again.")
    if not result["corners_covered"]:
        warnings.append("the board never reached every corner of the image -- distortion there is guessed. "
                        "Add views with the board in each corner.")
    if result["image_coverage"] < 0.6:
        warnings.append(f"the views cover only {result['image_coverage']:.0%} of the image -- add views near the edges.")
    if abs(K[0, 2] - w / 2) > 0.1 * w or abs(K[1, 2] - h / 2) > 0.1 * h:
        warnings.append("the image centre came out far from the middle -- usually too few tilted views.")
    if abs(K[0, 0] / K[1, 1] - 1) > 0.05:
        warnings.append("fx and fy differ by more than 5% -- usually a sign of a poor calibration.")
    return lines + [f"  WARNING: {w_}" for w_ in warnings]


def save_result(result, path, camera, cols, rows, square_mm):
    K, D, (w, h) = result["K"], result["D"], result["size"]
    data = {
        "image_width": w, "image_height": h,
        "camera_matrix": np.round(K, 6).tolist(), "dist_coeffs": np.round(D, 8).tolist(),
        "rms_px": round(result["rms"], 4), "views": len(result["used"]),
        "board": {"cols": cols, "rows": rows, "square_mm": square_mm},
        "created": datetime.datetime.now().isoformat(timespec="seconds"), "camera": str(camera),
    }
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f, indent=2)
    os.replace(tmp, path)


def as_code(result):
    K, D = result["K"], result["D"]
    rows = ",\n".join(f"    [{r[0]:.5f}, {r[1]:.5f}, {r[2]:.5f}]" for r in K)
    return (f"CAMERA_MATRIX = np.array([\n{rows},\n], dtype=np.float64)\n"
            f"DIST_COEFFS = np.array([{', '.join(f'{d:.6f}' for d in D)}], dtype=np.float64)")


def write_pattern_pdf(path, cols, rows, square_mm):
    """The board on one A4 landscape page, true to scale, plus a 100 mm bar to
    check the print scale with a ruler. Plain PDF, no extra libraries."""
    pt = 72 / 25.4
    page_w, page_h = 841.89, 595.28
    s = square_mm * pt
    if cols * s > page_w - 60 or rows * s > page_h - 110:
        sys.exit(f"A {cols} x {rows} board of {square_mm} mm squares doesn't fit on A4 landscape.")
    x0, y0 = (page_w - cols * s) / 2, (page_h - rows * s) / 2 + 20
    ops = ["0 g"]
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:   # top-left square black, like the calib.io board
                ops.append(f"{x0 + c * s:.3f} {y0 + (rows - 1 - r) * s:.3f} {s:.3f} {s:.3f} re f")
    bar_y, bar = y0 - 30, 100 * pt
    ops += ["0.8 w", f"{x0:.3f} {bar_y:.3f} m {x0 + bar:.3f} {bar_y:.3f} l S"]
    for k in (0, 50, 100):
        ops.append(f"{x0 + k * pt:.3f} {bar_y - 5:.3f} m {x0 + k * pt:.3f} {bar_y + 5:.3f} l S")
    ops.append(f"BT /F1 9 Tf {x0 + bar + 10:.3f} {bar_y - 3:.3f} Td (100 mm - check with a ruler) Tj ET")
    ops.append(f"BT /F1 9 Tf {x0:.3f} {bar_y - 22:.3f} Td (Camera calibration board: {cols} x {rows} squares "
               f"of {square_mm:g} mm. Print at 100 percent, actual size, and glue it flat on stiff card.) Tj ET")
    content = "\n".join(ops).encode()
    objects = [
        b"<< /Type /Catalog /Pages 2 0 R >>",
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {page_w} {page_h}] /Contents 4 0 R "
        f"/Resources << /Font << /F1 5 0 R >> >> >>".encode(),
        b"<< /Length %d >>\nstream\n" % len(content) + content + b"\nendstream",
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
    ]
    out, offsets = b"%PDF-1.4\n", []
    for i, obj in enumerate(objects, 1):
        offsets.append(len(out))
        out += b"%d 0 obj\n" % i + obj + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objects) + 1)
    out += b"".join(b"%010d 00000 n \n" % off for off in offsets)
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objects) + 1, xref)
    with open(path, "wb") as f:
        f.write(out)


def finish(result, output, camera, cols, rows, square_mm):
    for line in report(result):
        print(line)
    save_result(result, output, camera, cols, rows, square_mm)
    print(f"Saved to {output} -- maze_localize.py loads it automatically at startup.")
    print("The same values as code, for reference:\n" + as_code(result))


# ------------------------------------------------------------------ photos

def run_images(args, pattern):
    paths = sorted(p for ext in ("jpg", "jpeg", "png", "bmp")
                   for p in glob.glob(os.path.join(args.images, f"*.{ext}")))
    if not paths:
        sys.exit(f"No images in {args.images}")
    views, size = [], None
    for p in paths:
        gray = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            print(f"  {os.path.basename(p)}: unreadable, skipped")
            continue
        if size is None:
            size = gray.shape[::-1]
        elif gray.shape[::-1] != size:
            print(f"  {os.path.basename(p)}: {gray.shape[1]}x{gray.shape[0]}, not {size[0]}x{size[1]} -- skipped")
            continue
        corners = find_board(gray, pattern, scale=1.0, fast=False)
        if corners is None:
            corners = find_board(gray, pattern, scale=0.5, fast=False)
        print(f"  {os.path.basename(p)}: {'board found' if corners is not None else 'no board found'}")
        if corners is not None:
            views.append(corners)
    if len(views) < MIN_VIEWS:
        sys.exit(f"Board found in only {len(views)} images; at least {MIN_VIEWS} are needed.")
    if size != (ml.CAPTURE_WIDTH, ml.CAPTURE_HEIGHT):
        print(f"  WARNING: images are {size[0]}x{size[1]} but maze_localize.py captures at "
              f"{ml.CAPTURE_WIDTH}x{ml.CAPTURE_HEIGHT}; it will not use this calibration.")
    finish(calibrate(views, pattern, args.square_mm, size, fix_k3=not args.k3),
           args.output, args.images, args.cols, args.rows, args.square_mm)


# ------------------------------------------------------------------ live

def open_camera(source):
    linux = sys.platform.startswith("linux")
    cap = cv2.VideoCapture(source, cv2.CAP_V4L2 if linux else cv2.CAP_ANY)
    if not cap.isOpened():
        sys.exit(f"Could not open camera {source!r}: check VIDEO_SOURCE in maze_localize.py (or pass "
                 f"--camera), that it is plugged in, and that maze_localize.py isn't running.")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, ml.CAPTURE_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, ml.CAPTURE_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, ml.CAPTURE_FPS)
    restore = {}
    if linux:
        # The camera's own auto-exposure while the board moves around, at a
        # neutral brightness: the camera remembers its brightness, and the
        # reference rig's -64 halves the board's contrast. Restored on exit.
        restore[cv2.CAP_PROP_BRIGHTNESS] = cap.get(cv2.CAP_PROP_BRIGHTNESS)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, ml.V4L2_EXPOSURE_APERTURE_PRIORITY)
        cap.set(cv2.CAP_PROP_BRIGHTNESS, 0)
    size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    if size != (ml.CAPTURE_WIDTH, ml.CAPTURE_HEIGHT):
        print(f"WARNING: the camera gives {size[0]}x{size[1]}, but maze_localize.py captures at "
              f"{ml.CAPTURE_WIDTH}x{ml.CAPTURE_HEIGHT}; it will not use a calibration made at this size.")
    return cap, size, restore


def draw_bars(img, progress, x, y):
    for i, ((name, _), p) in enumerate(zip(COVERAGE_TARGETS, progress)):
        yy = y + i * 28
        cv2.rectangle(img, (x - 6, yy - 4), (x + 270, yy + 22), (0, 0, 0), -1)
        cv2.putText(img, name, (x, yy + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.rectangle(img, (x + 60, yy), (x + 260, yy + 18), (70, 70, 70), -1)
        cv2.rectangle(img, (x + 60, yy), (x + 60 + int(200 * p), yy + 18),
                      (0, 200, 0) if p >= 1 else (0, 165, 255), -1)


def run_live(args, pattern):
    source = args.camera if args.camera is not None else ml.VIDEO_SOURCE
    cap, size, restore = open_camera(source)
    frame_no, far_square, far_until, full_size = 0, 0.0, 0.0, False
    scale = min(1.0, ml.DISPLAY_MAX_WIDTH / size[0])
    window = "Camera calibration"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window, int(size[0] * scale), int(size[1] * scale))
    image_dir = None if args.no_save_images else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "calibration_images",
        datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))

    views, params, previous = [], [], None
    result, undistort_maps, show_undistorted, calibrated_views = None, None, False, 0
    message, message_until, last_capture, seen_visible = "", 0.0, 0.0, False
    print("Move the board around in front of the camera; views are captured when it is held still. "
          "Keys: space capture, u undo, c calibrate, d undistorted view, q quit")

    def capture(frame, corners):
        nonlocal message, message_until, last_capture, image_dir
        views.append(corners)
        params.append(view_params(corners, pattern, size))
        last_capture = time.monotonic()
        message, message_until = f"Captured view {len(views)}", last_capture + 1.0
        if image_dir is not None:
            os.makedirs(image_dir, exist_ok=True)
            cv2.imwrite(os.path.join(image_dir, f"view_{len(views):02d}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])

    while True:
        ok, frame = cap.read()
        if not ok:
            print("The camera stopped delivering frames -- check the USB cable and run again.")
            break
        now = time.monotonic()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners = find_board(gray, pattern)
        frame_no += 1
        if corners is None and (full_size or frame_no % FULL_SIZE_EVERY_N == 0):
            # A small or distant board can be missed at half size. A full-size
            # search is ~200 ms, so it runs every few frames while nothing is
            # found -- but every frame once it finds the board, so the board
            # can still be seen holding still and be captured.
            corners = find_board(gray, pattern, scale=1.0, fast=False)
            full_size = corners is not None
        square = square_px(corners, pattern) if corners is not None else None
        too_small = square is not None and square < MIN_SQUARE_PX
        if too_small:   # keep saying so between the (occasional) full-size searches
            far_square, far_until = square, now + 0.5
        still = False
        if corners is not None and previous is not None:
            # the board is symmetric, so the corner order may flip between frames
            motion = min(np.abs(corners - previous).max(), np.abs(corners[::-1] - previous).max())
            still = motion < STILL_PX
        previous = corners
        if (corners is not None and still and not too_small and not args.manual
                and now - last_capture > CAPTURE_COOLDOWN_S):
            p = view_params(corners, pattern, size)
            if not params or np.abs(np.array(params) - p).sum(axis=1).min() > NEW_VIEW_DISTANCE:
                capture(frame, corners)

        # ---- draw
        if show_undistorted and undistort_maps is not None:
            shown = cv2.remap(frame, *undistort_maps, cv2.INTER_LINEAR)
        else:
            shown = frame.copy()
        shown = cv2.resize(shown, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        if not show_undistorted:
            for c in views:
                cv2.polylines(shown, [np.round(outline(c, pattern) * scale).astype(np.int32)], True, (0, 200, 0), 1)
            if corners is not None:
                cv2.drawChessboardCorners(shown, pattern, (corners * scale).reshape(-1, 1, 2).astype(np.float32), True)
        progress = coverage(params)
        ready = len(views) >= MIN_VIEWS
        if too_small or (corners is None and now < far_until):
            status = (f"Board too far: squares are {far_square:.0f} px (need {MIN_SQUARE_PX}+) -- "
                      f"bring it to 40-100 cm from the camera", (0, 0, 255))
        elif corners is None:
            status = ("Board not found -- show the whole board, 40-100 cm from the camera", (0, 165, 255))
        elif not still:
            status = ("Board found -- hold it still", (0, 255, 255))
        else:
            status = ("Board found -- move it somewhere new (or tilt it)", (0, 255, 0))
        lines = [status,
                 (f"Views {len(views)} (need {MIN_VIEWS}, {TARGET_VIEWS}+ is better)"
                  + ("  -- press c to calibrate" if ready else ""), (0, 255, 0) if ready else (255, 255, 255))]
        if now < message_until:
            lines.append((message, (255, 255, 0)))
        if result is not None:
            lines.append((f"Calibrated: {result['rms']:.2f} px ({verdict(result['rms'])}), saved -- "
                          f"d toggles the undistorted view", (0, 255, 0) if result["rms"] <= OK_RMS_PX else (0, 0, 255)))
        if show_undistorted:
            lines.append(("UNDISTORTED: straight edges in the room should look straight", (255, 255, 0)))
        ml._put_lines(shown, lines)
        draw_bars(shown, progress, shown.shape[1] - 290, 14)
        ml._put_lines(shown, [("space capture   u undo   c calibrate   d undistorted   q quit", (200, 200, 200))],
                      y=shown.shape[0] - 30, scale=0.5)
        cv2.imshow(window, shown)

        key = cv2.waitKey(1) & 0xFF
        visible = cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) >= 1
        seen_visible = seen_visible or visible
        if key in (ord("q"), 27) or (seen_visible and not visible):
            break
        if key == ord(" ") and corners is not None:
            capture(frame, corners)
        elif key == ord("u") and views:
            views.pop()
            params.pop()
            message, message_until = f"Removed view {len(views) + 1}", now + 1.0
        elif key == ord("d") and result is not None:
            show_undistorted = not show_undistorted
        elif key == ord("c"):
            if len(views) < MIN_VIEWS:
                message, message_until = f"Need at least {MIN_VIEWS} views (have {len(views)})", now + 2.0
                continue
            result = calibrate(views, pattern, args.square_mm, size, fix_k3=not args.k3)
            finish(result, args.output, source, args.cols, args.rows, args.square_mm)
            calibrated_views = len(views)
            new_k, _ = cv2.getOptimalNewCameraMatrix(result["K"], result["D"], size, 0)
            undistort_maps = cv2.initUndistortRectifyMap(result["K"], result["D"], None, new_k, size, cv2.CV_16SC2)
            if image_dir is not None and os.path.isdir(image_dir):
                print(f"Captured views saved in {image_dir} (re-run with --images to recalibrate from them).")

    # Closed without calibrating the latest views: do it now rather than lose them.
    if len(views) >= MIN_VIEWS and len(views) != calibrated_views:
        print(f"Closing with {len(views)} views that weren't calibrated yet -- calibrating now.")
        finish(calibrate(views, pattern, args.square_mm, size, fix_k3=not args.k3),
               args.output, source, args.cols, args.rows, args.square_mm)
    elif len(views) != calibrated_views:
        print(f"No calibration saved: only {len(views)} views (at least {MIN_VIEWS} are needed).")
    if image_dir is not None and os.path.isdir(image_dir):
        print(f"Captured views are in {image_dir}")
    for prop, value in restore.items():
        cap.set(prop, value)
    cap.release()
    cv2.destroyAllWindows()


def parse_args():
    ap = argparse.ArgumentParser(description="Lens calibration for maze_localize.py (no ROS needed).")
    ap.add_argument("--images", help="calibrate from the photos in this folder instead of the live camera")
    ap.add_argument("--pattern", metavar="PDF", help="write the printable board to this PDF and exit")
    ap.add_argument("--camera", help="camera path or index (default: VIDEO_SOURCE in maze_localize.py)")
    ap.add_argument("--cols", type=int, default=BOARD_COLS, help=f"squares across the board (default {BOARD_COLS})")
    ap.add_argument("--rows", type=int, default=BOARD_ROWS, help=f"squares down the board (default {BOARD_ROWS})")
    ap.add_argument("--square-mm", type=float, default=SQUARE_MM, help=f"square size in mm (default {SQUARE_MM:g})")
    ap.add_argument("--output", default=ml.CAMERA_CALIBRATION_FILE, help="where to save the result")
    ap.add_argument("--manual", action="store_true", help="capture only with the space bar")
    ap.add_argument("--k3", action="store_true", help="also fit k3 (wide-angle or fisheye-like lenses)")
    ap.add_argument("--no-save-images", action="store_true", help="don't keep the captured views on disk")
    args = ap.parse_args()
    if args.camera is not None and args.camera.isdigit():
        args.camera = int(args.camera)
    return args


def main():
    args = parse_args()
    if args.pattern:
        write_pattern_pdf(args.pattern, args.cols, args.rows, args.square_mm)
        print(f"Wrote {args.pattern}: {args.cols} x {args.rows} squares of {args.square_mm:g} mm on A4 landscape. "
              f"Print at 100% (actual size) and glue it flat on stiff card.")
        return
    pattern = pattern_size(args.cols, args.rows)
    if args.images:
        run_images(args, pattern)
    else:
        run_live(args, pattern)


if __name__ == "__main__":
    main()
