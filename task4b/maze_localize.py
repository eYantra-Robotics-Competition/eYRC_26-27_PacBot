#!/usr/bin/env python3
"""
Maze localization: overhead camera -> bot cell, position and heading on MQTT.

The arena mat carries 4 corner ArUco markers (5x5, IDs 0-3 at TL/TR/BR/BL);
the bot carries one 4x4 marker (ID 5) on top. Per frame:
  1. Markers are detected on the raw frame and only their corner POINTS are
     undistorted (cv2.undistortPoints) -- cheaper than remapping the image
     and keeps the point math exact.
  2. Arena snapshot: the corner markers sit at known spots on the mat
     (corner_marker_world_pts), so their 16 corners give the camera's pose
     relative to the mat (cv2.solvePnP), matched by marker ID -- the world
     frame stays pinned to the mat however the camera is rotated.
  3. The bot marker sits BOT_MARKER_HEIGHT_CM above the floor; a floor-plane
     homography would misplace it by parallax, so each of its corners' rays
     is intersected with the plane at that height instead. The footprint's
     centre is the bot's (x, y); its bottom-to-top edge direction the heading.
  4. (x, y) -> (row, col) cell with hysteresis, published on MQTT.

Staying correct while the environment changes -- one class each:
  - Lighting -> ExposureController: manual exposure metered on the MAT (the
    camera's own auto-exposure meters the dark room around it), stepping
    exposure/gain to keep the mat in the brightness band where markers decode.
  - Bot motion -> BotTracker: 2x-upscaled search window around the predicted
    position (the bot marker is only ~20 px wide), full-frame and tiled 2x
    fallbacks when lost; every detection checked against the marker's real
    size and the arena bounds; physically impossible jumps accepted only once
    they persist (a stray false detection can't teleport the bot, but picking
    it up and putting it down elsewhere re-acquires in a few frames);
    One-Euro smoothing (steady at rest, no lag in motion).
  - Arena or camera moved -> ArenaCalibrator: the corner markers keep being
    re-checked in small windows; a consistent shift invalidates the pose
    (nothing is published) and a new snapshot is taken once the arena is
    still again.
  - Camera dropouts -> Camera: frames come from a background thread that
    reconnects by itself; the main loop never blocks on the camera.
  - Consumers -> Publisher: localization/status is a retained heartbeat with
    an MQTT last-will, so a subscriber can always tell whether the pose is
    live, stale, or the localizer is gone.

Run:  python3 maze_localize.py [--mode live|saved] [--headless]
Keys: q quit, c force a new arena snapshot
"""

import argparse
import collections
import dataclasses
import json
import logging
import math
import os
import signal
import threading
import time

import cv2
import numpy as np
import paho.mqtt.client as mqtt

log = logging.getLogger("maze_localize")

# ============================== CONFIG ======================================

# --- Camera intrinsics ---
CAMERA_MATRIX = np.array([
    [1026.52123, 0.0, 937.81917],
    [0.0, 1031.1213, 656.63565],
    [0.0, 0.0, 1.0],
], dtype=np.float64)

# Fitted from the arena mat itself (2026-11-13): 189 red grid-line crossings
# + 16 corner-marker corners, sub-pixel, in an averaged 1080p frame; focal
# length and principal point held at CAMERA_MATRIX, tangential terms zero.
# RMS reprojection over those 205 points: previous coefficients
# [-0.054733, -0.015362, 0.020759, -0.005140, 0] 14.6 px (they bent the
# right side of the overlay off the printed grid), no distortion 2.28 px,
# these 2.18 px. The ~2 px left is a smooth pattern from the flex mat not
# lying perfectly flat (<= ~1 cm on the floor), not lens error.
DIST_COEFFS = np.array([-0.012482, -0.000439, 0.0, 0.0, 0.0], dtype=np.float64)

K_INV = np.linalg.inv(CAMERA_MATRIX)

# --- Maze geometry (internally in cm to match marker size / bot height) ---
# All values measured off the arena's vector source,
# PacBot_Flex_1h_White_RedGrid_Numbered_CMYK_8.25x9.2ft.pdf (1 pt = 1/72 in):
#   outer red border  6910.87 pt = 243.8 cm (8 ft edge to edge)
#   cell pitch         530.73 pt = 18.72 cm (white square + one red line)
#   corner markers     425.20 pt = 15.0 cm, printed upright, each inset
#                        8.50 pt =  0.3 cm from the grid-line centre at its corner
# World frame: origin at the centre of the outer grid line's top-left corner,
# so cell c spans exactly [c*CELL_SIZE_CM, (c+1)*CELL_SIZE_CM) with the red
# lines on the boundaries. +x = East (col increasing), +y = South (row
# increasing), so for a right-handed frame +z points DOWN into the mat --
# heights above it are negative z (see ray_plane_intersect_xy). North is "up"
# on the mat (see its compass).
PT_TO_CM = 2.54 / 72.0
CELL_SIZE_CM = 530.733 * PT_TO_CM          # 18.723 cm
MAZE_ROWS = 13                             # number of cells top-to-bottom
MAZE_COLS = 13                             # number of cells left-to-right
CORNER_MARKER_SIZE_CM = 425.197 * PT_TO_CM  # 15.0 cm
CORNER_MARKER_INSET_CM = 8.504 * PT_TO_CM   # 0.3 cm

# --- ArUco config ---
ARUCO_DICT_ID = cv2.aruco.DICT_5X5_50   # corner markers printed on the mat
CORNER_IDS = [0, 1, 2, 3]    # TL, TR, BR, BL -- fixed by the mat, see corner_marker_world_pts()
BOT_ID = 5                    # marker mounted on top of the bot
BOT_MARKER_HEIGHT_CM = 4.0    # height of the bot (and its marker) above the floor
BOT_MARKER_SIZE_CM = 4.8      # black square of the bot marker, measured through the camera
BOT_ARUCO_DICT_ID = cv2.aruco.DICT_4X4_50   # bot marker's dictionary (mat's are 5x5)

# The mat's ~60 px corner markers are detected on the frame upscaled 2x
# (linear) with default parameters; markers that still don't decode get a
# second try on a min-max normalized 2x image (cubic) with this lower
# adaptive threshold constant. Measured on real frames, 20 each: 2x default
# decoded all 4 markers in 20/20 at normal and bright exposure (1x: 0-16/20);
# in a dark frame (mean grey 46) it never decoded marker 3, which only the
# normalized variant got (5/20).
CORNER_ADAPTIVE_THRESH_CONSTANT = 3

# --- Video source ---
# Lenovo FHD Webcam by its stable udev path -- plain indexes shuffle when the
# laptop's built-in HP camera (video0/video1) enumerates first or a cable is
# replugged, and index 1 is the HP camera's metadata node, which can't open.
VIDEO_SOURCE = "/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0"
# Must match the resolution the intrinsics above were calibrated at --
# cx/cy/fx/fy are only valid at that pixel scale. 1080p30 needs MJPG on this
# camera (uncompressed YUYV caps 1080p at 5 fps).
CAPTURE_WIDTH = 1920
CAPTURE_HEIGHT = 1080
CAPTURE_FPS = 30
CAMERA_RETRY_S = 1.0     # reconnect attempt interval after the camera drops out
CAMERA_STALL_S = 1.0     # no frame for this long -> state "camera_lost"

# A lens calibration made with calibrate_camera.py (camera_calibration.json,
# next to this file) replaces CAMERA_MATRIX / DIST_COEFFS above, so a new
# camera needs no code edits. It is only used if it was made at
# CAPTURE_WIDTH x CAPTURE_HEIGHT: the numbers are only valid at that resolution.
CAMERA_CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_calibration.json")


def load_camera_calibration(path):
    """(camera_matrix, dist_coeffs, description) from a calibrate_camera.py
    result, or (None, None, why not) if it's missing or unusable."""
    if not os.path.exists(path):
        return None, None, "built-in CAMERA_MATRIX / DIST_COEFFS (no camera_calibration.json)"
    try:
        with open(path) as f:
            data = json.load(f)
        K = np.array(data["camera_matrix"], dtype=np.float64).reshape(3, 3)
        D = np.array(data["dist_coeffs"], dtype=np.float64).ravel()
        size = (int(data["image_width"]), int(data["image_height"]))
    except (OSError, ValueError, KeyError, TypeError) as e:
        return None, None, f"built-in values -- {path} is unreadable ({e})"
    if size != (CAPTURE_WIDTH, CAPTURE_HEIGHT):
        return None, None, (f"built-in values -- {path} was made at {size[0]}x{size[1]}, "
                            f"not {CAPTURE_WIDTH}x{CAPTURE_HEIGHT}")
    return K, D, (f"{os.path.basename(path)} ({data.get('views', '?')} views, "
                  f"{data.get('rms_px', '?')} px error, made {data.get('created', '?')})")


_K, _D, CAMERA_CALIBRATION_SOURCE = load_camera_calibration(CAMERA_CALIBRATION_FILE)
if _K is not None:
    CAMERA_MATRIX, DIST_COEFFS = _K, _D
    K_INV = np.linalg.inv(CAMERA_MATRIX)

# --- Lighting: software auto-exposure (ExposureController) ---
# The camera's own auto-exposure meters the whole frame -- mostly the dark
# floor around the arena -- so how bright the white mat comes out depends on
# the room (that's why a fixed brightness of -64 used to be needed, and why
# it stops being right when the lighting changes). Instead the camera runs in
# manual exposure and the mat itself is metered: the median grey level of the
# mat interior is kept inside AE_LEVEL_BAND. Measured on this rig: the bot
# marker decoded in 45/45 frames for mat levels ~90-215 (static), and dropped
# off when too dark (~50: 35/45) or saturated (gain 60: 32/45). The band sits
# in the lower half of that: in simulation a MOVING marker decoded less often
# near the top (whites flattening against the tone curve's shoulder).
AUTO_EXPOSURE_CONTROL = True     # False: camera's own AE + CAMERA_BRIGHTNESS
AE_TARGET_LEVEL = 140
AE_LEVEL_BAND = (110, 175)
AE_SATURATED_LEVEL = 245         # median this high = clipped; step down blind
AE_SATURATED_STEP = 6
AE_MAX_STEP = 6                  # rungs per adjustment
AE_RUNG_RATIO = 1.2              # approx. brightness ratio between ladder rungs
AE_SETTLE_FRAMES = 5             # measured: a new exposure shows up 4 frames later
AE_METER_EVERY_N_FRAMES = 3
CAMERA_BRIGHTNESS = -64          # only used with AUTO_EXPOSURE_CONTROL = False


def _ae_ladder():
    """(exposure_time_absolute in 100 us units, gain), increasing sensitivity.
    Exposure first, in ~1.2x steps up to 10 ms; then gain; then longer
    exposure at full gain. Measured on this camera: gain is cheap (noise only
    ~1.1 -> 2.0 grey levels from gain 0 to 100) while the ~20 px bot marker
    blurs out under long exposures, and 10 ms is the shortest flicker-free
    exposure under 50 Hz mains (~2% frame-to-frame flicker at 2-5 ms)."""
    exposures = sorted({max(1, round(100 / AE_RUNG_RATIO ** k)) for k in range(26)})
    return ([(e, 0) for e in exposures]
            + [(100, g) for g in range(10, 101, 10)]
            + [(e, 100) for e in (120, 145, 175, 210, 250, 300)])


AE_LADDER = _ae_ladder()
AE_START_RUNG = AE_LADDER.index((100, 0))   # 10 ms, gain 0: right for this room

# --- Arena snapshot and monitoring (ArenaCalibrator) ---
# A snapshot is taken once every visible corner marker has been decoded
# CALIB_SIGHTINGS times within CALIB_WINDOW_S and the marker's centre agreed
# within CALIB_STABLE_PX across them -- i.e. the arena has stopped moving.
# Centres, not corners: corner refinement shifts individual corners by a few
# px between detection variants and lighting, but symmetrically, so a
# marker's centre is consistent to <0.7 px (measured) and jitters ~1 px.
# All 4 markers are required at first; after CALIB_ALLOW_3_AFTER_S, 3 are
# enough (12 points still pin the pose; covers a marker that's blocked).
CALIB_SIGHTINGS = 8
CALIB_WINDOW_S = 2.0
CALIB_STABLE_PX = 2.5
CALIB_ALLOW_3_AFTER_S = 4.0
CALIB_ALLOW_3_UNSEEN_S = 1.0  # ...or after this, if the 4th hasn't been decoded at all (out of view)
# Snapshot sanity check, on marker CENTRES: the camera sees every marker
# ~8% smaller than printed (white bleeding into the black edges), which
# leaves ~4.5 px of corner residual that doesn't move the solved pose at all
# (measured: identical camera pose whether markers are modelled at 15.0 or
# 13.2 cm), while centres fit to ~2-3 px (the flex mat isn't perfectly
# flat). A wrong decode or a marker in the wrong place is off by tens of px.
CALIB_MAX_CENTRE_ERR_PX = 8.0
# After the snapshot every corner marker is re-checked each frame in a small
# 2x-upscaled window around where it was (~0.5 ms each). The arena counts as
# moved when MOVE_MIN_MARKERS markers' centres sit more than MOVE_PX from
# their snapshot position in MOVE_CONFIRM consecutive checks (or a single one
# does for MOVE_SINGLE_S -- mat tugged at one corner). MOVE_PX = 4 px is
# ~1 cm on the floor, well above the centres' ~1 px jitter.
CORNER_ROI_MARGIN_PX = 30
MOVE_PX = 4.0
MOVE_CONFIRM = 3
MOVE_MIN_MARKERS = 2
MOVE_SINGLE_S = 2.0
FULL_SEARCH_PERIOD_S = 0.5   # how often to search the whole frame when 3+ markers vanish

# --- Bot tracking (BotTracker) ---
BOT_SIZE_TOLERANCE = 0.3     # accept detections 0.7x .. 1.3x BOT_MARKER_SIZE_CM
ARENA_MARGIN_CM = 10.0       # accept bot centres this far outside the grid
MAX_BOT_SPEED_CM_S = 100.0   # generous: only used to reject impossible jumps
GATE_BASE_CM = 8.0
JUMP_CONFIRM_FRAMES = 3      # an "impossible" jump is accepted once it persists this long
JUMP_AGREE_CM = 5.0
JUMP_WINDOW_S = 0.5
TRACK_LOST_S = 0.5           # no accepted detection for this long -> bot lost
ROI_MIN_HALF_PX = 48
ROI_SIDE_MULT = 3.0          # search window half-size in marker widths
ROI_MAX_LEAD_PX = 80         # cap on how far the window is moved ahead of the bot
# One-Euro filter: cutoff = min_cutoff + beta * speed. At rest (~1 Hz) the
# marker's ~0.3 cm / ~1-2 deg jitter is averaged out; at 20 cm/s the cutoff is
# ~11 Hz, i.e. ~0.3 cm of lag.
POS_FILTER_MIN_CUTOFF_HZ = 1.0
POS_FILTER_BETA = 0.5        # per cm/s
HEADING_FILTER_MIN_CUTOFF_HZ = 1.0
HEADING_FILTER_BETA = 0.1    # per deg/s

# Detection/pose math always runs on the full capture frame. This only caps
# the displayed window's width (height follows, same aspect ratio).
DISPLAY_MAX_WIDTH = 1280

# --- Calibration persistence ---
# 'live'  -- take a fresh arena snapshot at startup.
# 'saved' -- start from the snapshot in CALIBRATION_FILE (written by every
#            snapshot) so tracking starts instantly; it's still verified
#            against the corner markers and replaced if the arena has moved.
# Override per run with --mode live|saved; this constant is just the default.
CALIBRATION_MODE = 'live'
CALIBRATION_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'calibration.npz')
CALIBRATION_VERSION = 2

# --- MQTT publishing ---
# Schema matches Hardware-Implementation-of-Pacman (pacman_mqtt.py / pac_pose.py /
# pacman_viz.py): JSON {"row":.., "col":.., "yaw":..} on "pacman/pose", so this
# bot's pose is interchangeable with that project's digital twin and ghost AI.
# MQTT_BROKER is the LAN IP of the machine running this script (its Mosquitto
# broker) for the OTHER scripts that import it -- they may run on another
# machine. This script itself talks to the broker over loopback, which a
# DHCP address change can't break; PACBOT_BROKER overrides both.
MQTT_BROKER = os.environ.get("PACBOT_BROKER", "10.51.28.132")
LOCALIZER_BROKER = os.environ.get("PACBOT_BROKER", "127.0.0.1")
MQTT_PORT = 1883
MQTT_KEEPALIVE_S = 5         # the broker fires our last-will ~1.5x this after a crash
POSE_TOPIC = "pacman/pose"

# --- Firmware position correction ---
# robot/start_pose carries the bot's camera-measured cell to the firmware.
# Throttled rather than sent every frame -- see astar_core_nav.ino for how
# it's consumed.
START_POSE_TOPIC = "robot/start_pose"
POSE_CORRECTION_PERIOD_S = 0.8

# Plain float string (not JSON): the bot's compass bearing, sent every frame
# the bot marker is tracked, so the firmware always has a fresh absolute
# heading -- riding it on the throttled robot/start_pose instead would leave it
# up to POSE_CORRECTION_PERIOD_S stale.
ROBOT_YAW_TOPIC = "robot/yaw"

# Retained JSON heartbeat, every STATUS_PERIOD_S and on every state change:
#   {"state": ..., "bot_age_ms", "corners", "fps", "level", "exp_ms", "gain",
#    "moves", "reconnects"}
# state: "starting" | "camera_lost" | "calibrating" (no valid arena snapshot:
# nothing is published) | "bot_lost" | "tracking" | "offline" (the MQTT
# last-will: the localizer exited or crashed). Kept well under 256 bytes --
# PubSubClient's default packet limit on the bot side.
STATUS_TOPIC = "localization/status"
STATUS_PERIOD_S = 0.2
OFFLINE_STATUS = '{"state":"offline"}'   # published on exit, and the broker's last-will

# Corrects for how the bot's ArUco marker is mounted on the chassis. The
# world frame is pinned to the mat by corner ID and heading_to_bearing()
# already converts to a compass bearing, so this is ONLY the marker's
# rotation: 0 if the marker's top edge (its TL->TR side) faces the bot's
# front, +/-90 or 180 otherwise. Calibrate with the bot facing North (up the
# mat): set this so the published robot/yaw reads ~0. Note astar_core_nav.ino
# has its own CAM_YAW_OFFSET_DEG applied on top -- keep one of the two at 0.
HEADING_OFFSET_DEG = 0.0

# Dead zone around each diagonal (NE=45, SE=135, SW=225, NW=315deg) so a
# heading reading near one never flips the reported direction back and forth
# between two adjacent cardinals -- see yaw_to_direction(). 45 +/- this is
# held as "still facing whichever cardinal it last committed to" rather than
# switching; the bot has to turn clearly past the diagonal, not just up to
# it, before a new direction is reported.
HEADING_DEADZONE_DEG = 19.0

# =============================================================================


def build_detector(dict_id, adaptive_thresh_constant=None):
    dictionary = cv2.aruco.getPredefinedDictionary(dict_id)
    params = cv2.aruco.DetectorParameters()
    # Slightly more permissive than defaults, to help with a small bot
    # marker -- this cannot fix a marker that's too small/blurry to decode,
    # only widens the net for borderline candidates.
    params.minMarkerPerimeterRate = 0.01
    # Contour refinement (line fits along the marker edges), measured over 20
    # real frames each at 3 exposures: bot position jitter 0.1-0.2 mm and
    # heading jitter 0.4-0.6 deg, vs 0.6-0.8 mm / 1.1-1.7 deg with SUBPIX
    # (which jittered corner-marker corners more than no refinement at all).
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_CONTOUR
    if adaptive_thresh_constant is not None:
        params.adaptiveThreshConstant = adaptive_thresh_constant
    return cv2.aruco.ArucoDetector(dictionary, params)


def decode_markers(detector, img, wanted_ids, scale=1.0, offset=(0, 0)):
    """{id: (4,2) corners in full-frame raw pixels} for markers in
    `wanted_ids` found in `img` -- a crop starting at `offset`, resized by
    `scale` (cv2.resize's pixel-centre convention undone)."""
    corners, ids, _ = detector.detectMarkers(img)
    found = collections.defaultdict(list)
    if ids is not None:
        for c, i in zip(corners, ids.ravel()):
            if int(i) in wanted_ids:
                pts = (c.reshape(4, 2).astype(np.float64) + 0.5) / scale - 0.5
                found[int(i)].append(pts + np.asarray(offset, dtype=np.float64))
    return found


def normalized(img):
    return cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX)


def undistort_pixels(pts_raw):
    """Map raw (distorted) pixel corners to corrected pixel coordinates in
    the CAMERA_MATRIX frame. All downstream math consumes these -- never
    the raw detector output -- so there is exactly one distortion-removal
    step per point."""
    pts_raw = np.asarray(pts_raw, dtype=np.float64).reshape(-1, 1, 2)
    und = cv2.undistortPoints(pts_raw, CAMERA_MATRIX, DIST_COEFFS, P=CAMERA_MATRIX)
    return und.reshape(-1, 2)


def project_world(world_xyz, R, tvec):
    """World points (N,3) -> raw (distorted) pixel coordinates (N,2)."""
    rvec, _ = cv2.Rodrigues(R)
    pts, _ = cv2.projectPoints(np.asarray(world_xyz, dtype=np.float64), rvec, tvec,
                               CAMERA_MATRIX, DIST_COEFFS)
    return pts.reshape(-1, 2)


def corner_marker_world_pts(marker_id):
    """World (x, y) cm of one mat corner marker's 4 corners, in ArUco's
    detected order (TL, TR, BR, BL of the marker itself). The markers are
    printed upright on the mat, so the marker's own TL is the world TL."""
    w = MAZE_COLS * CELL_SIZE_CM
    h = MAZE_ROWS * CELL_SIZE_CM
    s = CORNER_MARKER_SIZE_CM
    i = CORNER_MARKER_INSET_CM
    x0, y0 = {
        CORNER_IDS[0]: (i, i),                  # TL
        CORNER_IDS[1]: (w - i - s, i),          # TR
        CORNER_IDS[2]: (w - i - s, h - i - s),  # BR
        CORNER_IDS[3]: (i, h - i - s),          # BL
    }[marker_id]
    return np.array([[x0, y0], [x0 + s, y0], [x0 + s, y0 + s], [x0, y0 + s]], dtype=np.float64)


def corner_correspondences(corner_pts_by_id):
    """corner_pts_by_id: dict {marker_id: (4,2) undistorted corners} for
    any subset of CORNER_IDS. Returns (image_pts, world_pts_cm), matched by
    marker ID -- so the world frame stays pinned to the mat no matter how
    the camera is rotated."""
    ids = [cid for cid in CORNER_IDS if cid in corner_pts_by_id]
    image_pts = np.vstack([corner_pts_by_id[cid] for cid in ids])
    world_pts_cm = np.vstack([corner_marker_world_pts(cid) for cid in ids])
    return image_pts, world_pts_cm


def compute_homography(image_pts, world_pts_cm):
    """Floor-plane (z=0) homography, used only for drawing the grid.
    Returns (None, None) if the points are degenerate instead of raising."""
    H, _ = cv2.findHomography(image_pts, world_pts_cm)
    if H is None:
        return None, None
    try:
        H_inv = np.linalg.inv(H)
    except np.linalg.LinAlgError:
        return None, None
    return H, H_inv


def solve_camera_pose(image_pts, world_pts_cm):
    """Full camera pose relative to the maze frame, from the same corner
    correspondences. Lets us intersect rays with elevated planes, which a
    2D homography cannot do. All points lie on z=0, so IPPE (the planar
    solver) seeds it; IPPE alone left the camera ~11 cm off in a synthetic
    test (a near-overhead view trades tilt for translation almost freely),
    and the LM refinement brings that under 1 cm."""
    obj_pts = np.hstack([world_pts_cm, np.zeros((len(world_pts_cm), 1))]).astype(np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj_pts, image_pts, CAMERA_MATRIX, None, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None, None
    rvec, tvec = cv2.solvePnPRefineLM(obj_pts, image_pts, CAMERA_MATRIX, None, rvec, tvec)
    R, _ = cv2.Rodrigues(rvec)
    return R, tvec


def solve_arena(raw_by_id):
    """Snapshot from {marker_id: (4,2) raw corners} (3+ markers): dict with
    H_inv, R, tvec, fit_px (worst marker-centre error, px) and ref_raw (the raw
    corners, for spotting later movement), or None if the markers don't fit
    the mat's geometry (a bad decode) -- see CALIB_MAX_CENTRE_ERR_PX."""
    if len(raw_by_id) < 3:
        return None
    und = {cid: undistort_pixels(c) for cid, c in raw_by_id.items()}
    image_pts, world_pts = corner_correspondences(und)
    _, H_inv = compute_homography(image_pts, world_pts)
    R, tvec = solve_camera_pose(image_pts, world_pts)
    if H_inv is None or R is None:
        return None
    rvec, _ = cv2.Rodrigues(R)
    obj = np.hstack([world_pts, np.zeros((len(world_pts), 1))])
    proj = cv2.projectPoints(obj, rvec, tvec, CAMERA_MATRIX, None)[0].reshape(-1, 4, 2)
    centre_err = np.linalg.norm(proj.mean(axis=1) - image_pts.reshape(-1, 4, 2).mean(axis=1), axis=1)
    fit_px = float(centre_err.max())
    if fit_px > CALIB_MAX_CENTRE_ERR_PX:
        return None
    return {"H_inv": H_inv, "R": R, "tvec": tvec, "fit_px": fit_px,
            "ref_raw": {cid: np.array(c, dtype=np.float64) for cid, c in raw_by_id.items()}}


def save_calibration(path, calib):
    """Atomic (temp file + rename), so a crash mid-write can't leave a
    corrupt snapshot behind. Records the intrinsics it was made with, so a
    snapshot from a different lens calibration is never silently reused."""
    ids = sorted(calib["ref_raw"])
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        np.savez(f, version=CALIBRATION_VERSION, H_inv=calib["H_inv"], R=calib["R"],
                 tvec=calib["tvec"], fit_px=calib["fit_px"], ref_ids=np.array(ids),
                 ref_raw=np.array([calib["ref_raw"][cid] for cid in ids]),
                 camera_matrix=CAMERA_MATRIX, dist_coeffs=DIST_COEFFS)
    os.replace(tmp, path)


def load_calibration(path):
    """Saved snapshot dict, or None if missing, unreadable, an older format,
    or made with different camera intrinsics."""
    try:
        with np.load(path) as data:
            if "version" not in data or int(data["version"]) != CALIBRATION_VERSION:
                log.warning("Saved snapshot %s is an older format -- ignoring it", path)
                return None
            if not (np.allclose(data["camera_matrix"], CAMERA_MATRIX)
                    and np.allclose(data["dist_coeffs"], DIST_COEFFS)):
                log.warning("Saved snapshot %s was made with different camera intrinsics -- ignoring it", path)
                return None
            return {"H_inv": data["H_inv"], "R": data["R"], "tvec": data["tvec"],
                    "fit_px": float(data["fit_px"]),
                    "ref_raw": {int(cid): data["ref_raw"][k] for k, cid in enumerate(data["ref_ids"])}}
    except (OSError, ValueError, KeyError) as e:
        log.warning("No usable saved snapshot at %s (%s)", path, e)
        return None


def ray_plane_intersect_xy(pixel, R, tvec, height_cm):
    """World (x, y) where the camera ray through `pixel` (already
    undistorted) crosses the horizontal plane `height_cm` ABOVE the mat.

    The world frame (x=East, y=South) is only right-handed with z pointing
    DOWN into the floor, and that's the frame solvePnP returns -- so "above
    the mat" is z = -height_cm. Using +height_cm intersects a plane below
    the floor and doubles the parallax error instead of removing it."""
    height_cm = -height_cm
    dir_cam = K_INV @ np.array([pixel[0], pixel[1], 1.0])
    R_t = R.T
    origin_world = (-R_t @ tvec).flatten()
    dir_world = R_t @ dir_cam

    if abs(dir_world[2]) < 1e-9:
        return None  # ray parallel to the floor -- degenerate view angle

    s = (height_cm - origin_world[2]) / dir_world[2]
    return origin_world[:2] + s * dir_world[:2]


def transform_point(H, pt):
    p = np.array([[pt]], dtype=np.float64)  # shape (1,1,2)
    out = cv2.perspectiveTransform(p, H)
    return out[0, 0]


# Border hysteresis: the bot's cell only changes once it's clearly PAST a cell
# boundary by CELL_HYST_CM, not the instant it grazes it. Without this, a bot
# sitting near a boundary (or a cell that's slightly off due to the maze not
# being perfectly uniform) makes world_to_cell flip between two adjacent cells
# on position noise -- which flipped `current` on the firmware and re-routed it.
# Bigger margin = more stable but laggier cell reporting; ~20-25% of a cell is a
# good balance. Also absorbs the minor maze non-uniformity.
CELL_HYST_CM = 4.5
_last_row = None
_last_col = None


def _hyst_index(pos_cm, last, ncells):
    """Cell index along one axis with hysteresis around `last`. Stays in `last`
    until pos_cm is more than CELL_HYST_CM past its boundary into a neighbour."""
    raw = min(max(int(pos_cm // CELL_SIZE_CM), 0), ncells - 1)
    if last is None:
        return raw
    low = last * CELL_SIZE_CM               # boundary shared with the lower cell
    high = (last + 1) * CELL_SIZE_CM         # boundary shared with the higher cell
    if pos_cm < low - CELL_HYST_CM:          # clearly into a lower cell
        return raw
    if pos_cm >= high + CELL_HYST_CM:        # clearly into a higher cell
        return raw
    return last                              # within `last` (or just grazing a boundary) -> hold


def world_to_cell(x_cm, y_cm):
    global _last_row, _last_col
    col = _hyst_index(x_cm, _last_col, MAZE_COLS)
    row = _hyst_index(y_cm, _last_row, MAZE_ROWS)
    _last_col, _last_row = col, row
    return row, col


_CARDINAL_CENTERS = (0.0, 90.0, 180.0, 270.0)   # North, East, South, West
_last_direction = 0   # holds through a dead zone until a new cardinal clearly wins


def heading_to_bearing(heading_deg):
    """World-frame heading (atan2 in x=East, y=South, so 0=East, 90=South)
    -> compass bearing, 0=North, 90=East, 180=South, 270=West, clockwise --
    what astar_core_nav.ino expects on robot/yaw. Includes the marker
    mounting correction HEADING_OFFSET_DEG."""
    return (heading_deg + 90.0 + HEADING_OFFSET_DEG) % 360.0


def yaw_to_direction(bearing_deg):
    """Compass bearing (see heading_to_bearing) bucketed into
    astar_core_nav.ino's own 0=N,1=E,2=S,3=W direction enum. (The mat's
    printed compass numbers them E=0,N=1,W=2,S=3 -- the firmware's enum is
    what gets published, not the mat's.)

    Hysteresis: within HEADING_DEADZONE_DEG of a diagonal (halfway between 2
    cardinals), this keeps returning whichever cardinal it last committed to
    instead of picking a (possibly noise-flipped) side -- see its comment."""
    global _last_direction
    angle = bearing_deg % 360.0
    confident_half_width = 45.0 - HEADING_DEADZONE_DEG
    for direction, center in enumerate(_CARDINAL_CENTERS):
        diff = abs((angle - center + 180) % 360 - 180)   # shortest signed distance, wrapped
        if diff <= confident_half_width:
            _last_direction = direction
            return direction
    return _last_direction   # in a dead zone -- hold last committed direction


def draw_grid(frame, H_inv, colour=(0, 255, 255)):
    maze_w_cm = MAZE_COLS * CELL_SIZE_CM
    maze_h_cm = MAZE_ROWS * CELL_SIZE_CM
    for c in range(MAZE_COLS + 1):
        x = c * CELL_SIZE_CM
        p1 = transform_point(H_inv, (x, 0.0))
        p2 = transform_point(H_inv, (x, maze_h_cm))
        cv2.line(frame, tuple(p1.astype(int)), tuple(p2.astype(int)), colour, 1)
    for r in range(MAZE_ROWS + 1):
        y = r * CELL_SIZE_CM
        p1 = transform_point(H_inv, (0.0, y))
        p2 = transform_point(H_inv, (maze_w_cm, y))
        cv2.line(frame, tuple(p1.astype(int)), tuple(p2.astype(int)), colour, 1)


# ============================== CAMERA =======================================

V4L2_EXPOSURE_MANUAL = 1
V4L2_EXPOSURE_APERTURE_PRIORITY = 3


def camera_controls():
    """Every control this script relies on, applied on each (re)connect.
    This webcam REMEMBERS its controls across replugs, so anything another
    program changed would otherwise leak in. Auto-exposure mode goes first:
    exposure values are ignored while the camera's own AE is on."""
    if AUTO_EXPOSURE_CONTROL:
        exposure, gain = AE_LADDER[AE_START_RUNG]
        controls = {cv2.CAP_PROP_AUTO_EXPOSURE: V4L2_EXPOSURE_MANUAL,
                    cv2.CAP_PROP_EXPOSURE: exposure, cv2.CAP_PROP_GAIN: gain,
                    cv2.CAP_PROP_BRIGHTNESS: 0}
    else:
        controls = {cv2.CAP_PROP_AUTO_EXPOSURE: V4L2_EXPOSURE_APERTURE_PRIORITY,
                    cv2.CAP_PROP_GAIN: 0, cv2.CAP_PROP_BRIGHTNESS: CAMERA_BRIGHTNESS}
    controls.update({cv2.CAP_PROP_CONTRAST: 32, cv2.CAP_PROP_GAMMA: 106,   # camera defaults
                     cv2.CAP_PROP_SHARPNESS: 3, cv2.CAP_PROP_BACKLIGHT: 3,
                     cv2.CAP_PROP_AUTO_WB: 1})
    return controls


# What the camera is left with on exit (its own AE, as other programs expect).
CAMERA_EXIT_CONTROLS = {cv2.CAP_PROP_AUTO_EXPOSURE: V4L2_EXPOSURE_APERTURE_PRIORITY,
                        cv2.CAP_PROP_GAIN: 0, cv2.CAP_PROP_BRIGHTNESS: CAMERA_BRIGHTNESS}


class Camera:
    """Grabs frames on a background thread, so the main loop never blocks on
    the camera (a stalled V4L2 read blocks for 10 s) and always gets the
    newest frame, never a queued stale one. Reconnects by itself when the
    camera drops off USB -- which this rig's has done mid-run (bad cable)."""

    def __init__(self, source):
        self.source = source
        self.connected = False
        self.reconnects = 0
        self._controls = camera_controls()
        self._pending = {}
        self._exit_controls = {}
        self._cond = threading.Condition()
        self._frame, self._seq, self._t = None, 0, None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="camera", daemon=True)
        self._thread.start()

    def set_controls(self, controls):
        """Applied by the capture thread before its next read (and again
        after any reconnect)."""
        with self._cond:
            self._controls.update(controls)
            self._pending.update(controls)

    def wait_frame(self, after_seq, timeout):
        """(seq, t, frame) for the newest frame newer than `after_seq`, or
        None if none arrives within `timeout` s. `t` is time.monotonic()."""
        with self._cond:
            if self._seq <= after_seq:
                self._cond.wait(timeout)
            if self._seq <= after_seq:
                return None
            return self._seq, self._t, self._frame

    def seconds_since_frame(self, now):
        with self._cond:
            return math.inf if self._t is None else now - self._t

    def stop(self, exit_controls=None):
        self._exit_controls = exit_controls or {}
        self._stop.set()
        self._thread.join(timeout=3.0)

    def _open(self):
        if isinstance(self.source, str) and not os.path.exists(self.source):
            return None
        cap = cv2.VideoCapture(self.source, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # before the size
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAPTURE_WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAPTURE_HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, CAPTURE_FPS)
        with self._cond:
            controls = dict(self._controls)
            self._pending.clear()
        for prop, value in controls.items():
            cap.set(prop, value)
        size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        if size != (CAPTURE_WIDTH, CAPTURE_HEIGHT):
            log.warning("Camera gave %dx%d, not %dx%d -- CAMERA_MATRIX is only valid at the "
                        "latter, so positions will be wrong", *size, CAPTURE_WIDTH, CAPTURE_HEIGHT)
        return cap

    def _run(self):
        cap, warned = None, False
        while not self._stop.is_set():
            if cap is None:
                cap = self._open()
                if cap is None:
                    if not warned:
                        log.warning("Camera %s not available (unplugged, or open in another "
                                    "program?) -- retrying every %.0f s", self.source, CAMERA_RETRY_S)
                        warned = True
                    self._stop.wait(CAMERA_RETRY_S)
                    continue
                warned = False
                self.connected = True
                log.info("Camera connected")
            with self._cond:
                pending, self._pending = self._pending, {}
            for prop, value in pending.items():
                cap.set(prop, value)
            ok, frame = cap.read()
            if not ok or frame is None:
                log.warning("Camera stopped delivering frames -- reconnecting. If this repeats, "
                            "check the USB cable (`journalctl -k`: 'USB disconnect' / '-71').")
                cap.release()
                cap = None
                self.connected = False
                self.reconnects += 1
                self._stop.wait(CAMERA_RETRY_S)
                continue
            with self._cond:
                self._frame, self._seq, self._t = frame, self._seq + 1, time.monotonic()
                self._cond.notify_all()
        if cap is not None:
            for prop, value in self._exit_controls.items():
                cap.set(prop, value)
            cap.release()


# ============================== LIGHTING =====================================

class ExposureController:
    """Software auto-exposure metered on the mat (see AE_LEVEL_BAND). Steps
    along AE_LADDER, several rungs at once when the mat is far off target,
    then waits for the change to reach the frames before measuring again."""

    def __init__(self, camera):
        self.camera = camera
        self.enabled = AUTO_EXPOSURE_CONTROL
        self.rung = AE_START_RUNG
        self.level = None          # last measured mat level (median grey)
        self._wait = AE_SETTLE_FRAMES
        self._n = 0

    @property
    def setting(self):
        """(exposure in ms, gain), or (None, None) under the camera's own AE."""
        if not self.enabled:
            return None, None
        exposure, gain = AE_LADDER[self.rung]
        return exposure / 10.0, gain

    def update(self, gray, meter_mask):
        self._n += 1
        if self._wait > 0:
            self._wait -= 1
            return
        if self._n % AE_METER_EVERY_N_FRAMES:
            return
        values = gray[::4, ::4][meter_mask]
        if values.size < 500:
            return
        self.level = float(np.median(values))
        lo, hi = AE_LEVEL_BAND
        if not self.enabled or lo <= self.level <= hi:
            return
        if self.level >= AE_SATURATED_LEVEL:
            step = -AE_SATURATED_STEP
        else:
            step = round(math.log(AE_TARGET_LEVEL / max(self.level, 1.0)) / math.log(AE_RUNG_RATIO))
            step = max(-AE_MAX_STEP, min(AE_MAX_STEP, step)) or (1 if self.level < lo else -1)
        rung = max(0, min(len(AE_LADDER) - 1, self.rung + step))
        if rung == self.rung:
            return   # at the end of the ladder: as good as it gets
        self.rung = rung
        exposure, gain = AE_LADDER[rung]
        log.info("Lighting changed (mat level %.0f) -> exposure %.1f ms, gain %d",
                 self.level, exposure / 10.0, gain)
        self.camera.set_controls({cv2.CAP_PROP_EXPOSURE: exposure, cv2.CAP_PROP_GAIN: gain})
        self._wait = AE_SETTLE_FRAMES


# ============================== ARENA ========================================

class ArenaCalibrator:
    """Owns the arena snapshot and keeps it honest. While `acquiring`, it
    pools corner-marker sightings until the arena is still and solves; after
    that it re-checks every corner marker each frame and, if the arena or
    camera has moved, invalidates the snapshot and acquires a new one."""

    def __init__(self, detector, fallback_detector):
        self.detector = detector                    # default params, on 2x linear
        self.fallback_detector = fallback_detector  # CORNER_ADAPTIVE_THRESH_CONSTANT, on normalized 2x cubic
        self.calib = None       # newest snapshot -- kept for display even while invalid
        self.valid = False      # the snapshot describes the arena as it is NOW
        self.acquiring = True
        self.moves = 0          # times the arena/camera was detected moving
        self.status = {}        # corner marker id -> short text, for the overlay
        self.expected = {}      # corner marker id -> (4,2) raw px where it should be
        self._meter = None
        self.restart(None)

    def restart(self, reason):
        if reason:
            log.warning("Arena snapshot invalidated (%s) -- no positions are published until "
                        "a new snapshot is taken, which needs the arena to be still", reason)
        self.valid = False
        self.acquiring = True
        self._sightings = {cid: collections.deque(maxlen=CALIB_SIGHTINGS) for cid in CORNER_IDS}
        self._t0 = None
        self.status = {cid: "searching" for cid in CORNER_IDS}

    def adopt(self, calib):
        """Start using `calib` (fresh or loaded) and monitoring against it."""
        self.expected = {}
        for cid in CORNER_IDS:
            ref = calib["ref_raw"].get(cid)
            if ref is None:   # marker missing from the snapshot: predict it
                world = np.hstack([corner_marker_world_pts(cid), np.zeros((4, 1))])
                ref = project_world(world, calib["R"], calib["tvec"])
            self.expected[cid] = ref
        m = ARENA_MARGIN_CM
        w, h = MAZE_COLS * CELL_SIZE_CM, MAZE_ROWS * CELL_SIZE_CM
        box = project_world([[-m, -m, 0], [w + m, -m, 0], [w + m, h + m, 0], [-m, h + m, 0]],
                            calib["R"], calib["tvec"])
        calib["bbox"] = (*np.floor(box.min(axis=0)).astype(int), *np.ceil(box.max(axis=0)).astype(int))
        self.calib = calib
        self.valid = True
        self.acquiring = False
        self._checks = {cid: collections.deque(maxlen=MOVE_CONFIRM) for cid in CORNER_IDS}
        self._shifted_since = {cid: None for cid in CORNER_IDS}
        self._last_full_search = -math.inf
        self._meter = None
        self.status = {cid: "ok" for cid in CORNER_IDS}

    def update(self, gray, t):
        if self.acquiring:
            self._acquire(gray, t)
        else:
            self._monitor(gray, t)

    def corners_ok(self):
        return sum(s == "ok" for s in self.status.values()) if self.valid else 0

    def meter_mask(self, shape):
        """Where ExposureController meters, at 1/4 resolution: the mat
        interior (border cells and corner markers excluded), or the middle of
        the frame before the first snapshot."""
        sub = ((shape[0] + 3) // 4, (shape[1] + 3) // 4)
        if self._meter is not None and self._meter.shape == sub:
            return self._meter
        mask = np.zeros(sub, np.uint8)
        if self.calib is None:
            mask[sub[0] // 4: 3 * sub[0] // 4, sub[1] // 4: 3 * sub[1] // 4] = 1
            return mask.astype(bool)
        p, w, h = CELL_SIZE_CM, MAZE_COLS * CELL_SIZE_CM, MAZE_ROWS * CELL_SIZE_CM
        inner = project_world([[p, p, 0], [w - p, p, 0], [w - p, h - p, 0], [p, h - p, 0]],
                              self.calib["R"], self.calib["tvec"])
        cv2.fillPoly(mask, [np.round(inner / 4.0).astype(np.int32)], 1)
        self._meter = mask.astype(bool)
        return self._meter

    def _find(self, gray, ids, offset=(0, 0), wanted_near=None):
        """{id: (4,2) raw corners} for corner markers `ids` in `gray` (the
        whole frame, or a crop at `offset`): 2x default first, then the
        normalized fallback for whatever is still missing (see
        CORNER_ADAPTIVE_THRESH_CONSTANT). With several decodes of one ID,
        keeps the one whose centre is nearest `wanted_near[id]`."""
        found = {}
        for detector, prep, interp in ((self.detector, None, cv2.INTER_LINEAR),
                                       (self.fallback_detector, normalized, cv2.INTER_CUBIC)):
            missing = [cid for cid in ids if cid not in found]
            if not missing:
                break
            img = gray if prep is None else prep(gray)
            img = cv2.resize(img, None, fx=2, fy=2, interpolation=interp)
            for cid, hits in decode_markers(detector, img, missing, 2.0, offset).items():
                if wanted_near is not None and cid in wanted_near:
                    ref = wanted_near[cid].mean(axis=0)
                    found[cid] = min(hits, key=lambda c: np.linalg.norm(c.mean(axis=0) - ref))
                else:
                    found[cid] = hits[0]
        return found

    def _acquire(self, gray, t):
        if self._t0 is None:
            self._t0 = t
        for cid, c in self._find(gray, CORNER_IDS).items():
            self._sightings[cid].append((t, c))

        steady = {}
        for cid in CORNER_IDS:
            recent = [c for ts, c in self._sightings[cid] if t - ts <= CALIB_WINDOW_S]
            if len(recent) < CALIB_SIGHTINGS:
                self.status[cid] = f"{len(recent)}/{CALIB_SIGHTINGS}"
                continue
            stack = np.array(recent)
            centres = stack.mean(axis=1)
            if np.linalg.norm(centres - np.median(centres, axis=0), axis=1).max() > CALIB_STABLE_PX:
                self.status[cid] = "moving"
                continue
            self.status[cid] = "steady"
            steady[cid] = np.median(stack, axis=0)

        waited = t - self._t0
        unseen = [cid for cid in CORNER_IDS
                  if not any(t - ts <= CALIB_ALLOW_3_UNSEEN_S for ts, _ in self._sightings[cid])]
        allow_3 = waited >= CALIB_ALLOW_3_AFTER_S or (unseen and waited >= CALIB_ALLOW_3_UNSEEN_S)
        if len(steady) < (len(CORNER_IDS) - 1 if allow_3 else len(CORNER_IDS)):
            return
        calib = solve_arena(steady)
        if calib is None:
            log.warning("Arena snapshot rejected: markers %s don't fit the mat's geometry "
                        "(bad decode?) -- collecting again", sorted(steady))
            self.restart(None)
            return
        self.adopt(calib)
        log.info("Arena snapshot taken from corner markers %s (marker centres fit to %.1f px)",
                 sorted(steady), calib["fit_px"])
        try:
            save_calibration(CALIBRATION_FILE, calib)
        except OSError as e:
            log.warning("Could not save the snapshot to %s: %s", CALIBRATION_FILE, e)

    def _all_checks(self, cid, predicate):
        checks = self._checks[cid]
        return len(checks) == MOVE_CONFIRM and all(predicate(d) for d in checks)

    def _shift(self, cid, corners):
        """How far (px) a marker's centre is from its snapshot position."""
        return float(np.linalg.norm(corners.mean(axis=0) - self.expected[cid].mean(axis=0)))

    def _monitor(self, gray, t):
        h, w = gray.shape
        for cid in CORNER_IDS:
            exp = self.expected[cid]
            margin = CORNER_ROI_MARGIN_PX + 0.5 * np.ptp(exp, axis=0).max()
            x0, y0 = (np.maximum(exp.min(axis=0) - margin, 0)).astype(int)
            x1, y1 = (np.minimum(exp.max(axis=0) + margin, (w, h))).astype(int)
            found = None
            if x1 - x0 >= 16 and y1 - y0 >= 16:
                found = self._find(gray[y0:y1, x0:x1], (cid,), (x0, y0), self.expected).get(cid)
            if found is None:
                self._checks[cid].append(None)
                self.status[cid] = "not seen"
                continue
            d = self._shift(cid, found)
            self._checks[cid].append(d)
            self.status[cid] = "ok" if d <= MOVE_PX else f"off {d:.0f}px"

        shifted = [cid for cid in CORNER_IDS if self._all_checks(cid, lambda d: d is not None and d > MOVE_PX)]
        for cid in CORNER_IDS:
            if cid not in shifted:
                self._shifted_since[cid] = None
            elif self._shifted_since[cid] is None:
                self._shifted_since[cid] = t
        if len(shifted) >= MOVE_MIN_MARKERS:
            return self._moved(f"corner markers {shifted} shifted")
        lone = [cid for cid in shifted if t - self._shifted_since[cid] >= MOVE_SINGLE_S]
        if lone:
            return self._moved(f"corner marker {lone[0]} shifted")

        # 3+ markers gone from their windows: occluded, or moved further than
        # the windows reach. A full-frame look tells which.
        unseen = [cid for cid in CORNER_IDS if self._all_checks(cid, lambda d: d is None)]
        if len(unseen) >= len(CORNER_IDS) - 1 and t - self._last_full_search >= FULL_SEARCH_PERIOD_S:
            self._last_full_search = t
            found = self._find(gray, CORNER_IDS, wanted_near=self.expected)
            far = [cid for cid, c in found.items() if self._shift(cid, c) > MOVE_PX]
            if found and len(far) == len(found):
                return self._moved(f"corner markers {far} found away from their snapshot positions")

    def _moved(self, reason):
        self.moves += 1
        self.restart(reason)


# ============================== BOT ==========================================

class OneEuroFilter:
    """One-Euro filter (Casiez et al., CHI 2012): a low-pass whose cutoff
    rises with the signal's speed -- strong smoothing while the bot sits
    still (kills marker jitter), almost none while it moves (no lag)."""

    def __init__(self, min_cutoff_hz, beta, d_cutoff_hz=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff_hz, beta, d_cutoff_hz
        self._x = self._t = None
        self._dx = 0.0

    @staticmethod
    def _alpha(dt, cutoff_hz):
        return 1.0 / (1.0 + 1.0 / (2.0 * math.pi * cutoff_hz * dt))

    def __call__(self, x, t):
        if self._x is None:
            self._x, self._t = x, t
            return x
        dt = t - self._t
        if dt <= 0:
            return self._x
        self._dx += self._alpha(dt, self.d_cutoff) * ((x - self._x) / dt - self._dx)
        self._x += self._alpha(dt, self.min_cutoff + self.beta * abs(self._dx)) * (x - self._x)
        self._t = t
        return self._x


@dataclasses.dataclass
class BotPose:
    t: float               # capture time of the frame (time.monotonic())
    x_cm: float            # world frame: +x East, +y South, origin = grid's top-left corner
    y_cm: float
    heading_deg: float     # atan2 in that frame: 0 = East, 90 = South (pacman/pose "yaw")
    bearing_deg: float     # compass bearing: 0 = North, 90 = East, clockwise (robot/yaw)
    row: int
    col: int
    direction: int         # 0=N, 1=E, 2=S, 3=W (robot/start_pose)
    corners_raw: np.ndarray


class BotTracker:
    """Finds the bot marker each frame (see the module docstring for the
    strategy) and turns it into a smoothed BotPose."""

    def __init__(self, detector):
        self.detector = detector
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))
        self.stats = collections.Counter()   # which search path found it / why candidates were rejected
        self.roi = None                      # last search window (raw px), for the overlay
        self._tile = 0
        self.reset()

    def reset(self):
        self.last = None       # last accepted detection: t, px (raw centre), xy (world), side_px
        self._v_px = np.zeros(2)
        self._v_xy = np.zeros(2)
        self._jumps = []
        self._fx = OneEuroFilter(POS_FILTER_MIN_CUTOFF_HZ, POS_FILTER_BETA)
        self._fy = OneEuroFilter(POS_FILTER_MIN_CUTOFF_HZ, POS_FILTER_BETA)
        self._fh = OneEuroFilter(HEADING_FILTER_MIN_CUTOFF_HZ, HEADING_FILTER_BETA)
        self._heading_unwrapped = None

    def update(self, gray, t, calib):
        """BotPose for this frame, or None. `calib` None (no valid arena
        snapshot) drops the track: positions would be meaningless."""
        if calib is None:
            if self.last is not None:
                self.reset()
            self.roi = None
            return None
        if self.last is not None and t - self.last["t"] > TRACK_LOST_S:
            log.info("Bot marker lost")
            self.reset()
        # Searches run cheapest first and stop at the first ACCEPTED candidate
        # -- a search that only turns up rejects (e.g. another ID-5 printout)
        # must not stop the ones after it from finding the real bot.
        jump = None
        for name, candidates in self._searches(gray, t, calib):
            verdict, chosen = self._choose(candidates, t, calib)
            if verdict == "accept":
                self.stats[name] += 1
                self._jumps.clear()
                return self._accept(chosen, t)
            if verdict == "jump" and jump is None:
                jump = chosen
        if jump is not None and self._confirm_jump(jump, t):
            self.stats["reacquired"] += 1
            return self._accept(jump, t)
        return None

    def _find(self, img, scale=1.0, offset=(0, 0)):
        return decode_markers(self.detector, img, (BOT_ID,), scale, offset).get(BOT_ID, [])

    def _searches(self, gray, t, calib):
        """Lazily yields (name, raw-pixel BOT_ID candidates), cheapest first:
        the window around the predicted position (2x, three contrast
        variants), the whole frame, then one quarter of the arena at 2x --
        the ~20 px marker sometimes only decodes upscaled."""
        h, w = gray.shape
        self.roi = None
        if self.last is not None:
            dt = t - self.last["t"]
            centre = self.last["px"] + self._v_px * dt
            half = (max(ROI_MIN_HALF_PX, ROI_SIDE_MULT * self.last["side_px"])
                    + min(np.linalg.norm(self._v_px) * dt, ROI_MAX_LEAD_PX))
            x0, y0 = np.maximum(centre - half, 0).astype(int)
            x1, y1 = np.minimum(centre + half, (w, h)).astype(int)
            if x1 - x0 >= 16 and y1 - y0 >= 16:
                self.roi = (x0, y0, x1, y1)
                patch = gray[y0:y1, x0:x1]
                for name, prep in (("roi", None), ("roi_clahe", self.clahe.apply), ("roi_norm", normalized)):
                    img = patch if prep is None else prep(patch)
                    yield name, self._find(cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC),
                                           2.0, (x0, y0))
        yield "full", self._find(gray)
        bx0, by0, bx1, by1 = calib["bbox"]
        bx0, by0, bx1, by1 = max(bx0, 0), max(by0, 0), min(bx1, w), min(by1, h)
        if bx1 - bx0 < 32 or by1 - by0 < 32:
            return
        overlap = 40
        mx, my = (bx0 + bx1) // 2, (by0 + by1) // 2
        tx0, tx1 = (bx0, mx + overlap) if self._tile % 2 == 0 else (mx - overlap, bx1)
        ty0, ty1 = (by0, my + overlap) if self._tile // 2 == 0 else (my - overlap, by1)
        self._tile = (self._tile + 1) % 4
        yield "tile", self._find(cv2.resize(gray[ty0:ty1, tx0:tx1], None, fx=2, fy=2,
                                            interpolation=cv2.INTER_CUBIC), 2.0, (tx0, ty0))

    def _confirm_jump(self, candidate, t):
        """True once an 'impossible' jump has persisted JUMP_CONFIRM_FRAMES
        frames at the same spot: the bot was moved by hand, not a false
        detection. Called at most once per frame."""
        centre = candidate[0]
        self._jumps = [j for j in self._jumps if t - j[0] <= JUMP_WINDOW_S] + [(t, centre)]
        recent = self._jumps[-JUMP_CONFIRM_FRAMES:]
        if len(recent) < JUMP_CONFIRM_FRAMES or any(np.linalg.norm(p - centre) > JUMP_AGREE_CM for _, p in recent):
            self.stats["reject_jump"] += 1
            return False
        log.info("Bot marker re-acquired %.0f cm from where it was (moved by hand?)",
                 np.linalg.norm(centre - self.last["xy"]))
        self.reset()
        return True

    def _choose(self, candidates, t, calib):
        """(verdict, candidate): ("accept", c) for the candidate that is the
        bot; ("jump", c) if the best valid one is further than the bot could
        have moved since the last frame; (None, None) otherwise. Checks
        real-world size and shape (rejects other ID-5 printouts and
        misdecodes) and arena bounds. No side effects."""
        valid = []
        size_lo = (1 - BOT_SIZE_TOLERANCE) * BOT_MARKER_SIZE_CM
        size_hi = (1 + BOT_SIZE_TOLERANCE) * BOT_MARKER_SIZE_CM
        for raw in candidates:
            world = [ray_plane_intersect_xy(p, calib["R"], calib["tvec"], BOT_MARKER_HEIGHT_CM)
                     for p in undistort_pixels(raw)]
            if any(p is None for p in world):
                continue
            world = np.array(world)
            sides = np.linalg.norm(world - np.roll(world, -1, axis=0), axis=1)
            diagonals = np.linalg.norm(world[:2] - world[2:], axis=1)
            if sides.min() < size_lo or sides.max() > size_hi:
                self.stats["reject_size"] += 1
                continue
            if diagonals.max() > 1.2 * diagonals.min():
                self.stats["reject_shape"] += 1
                continue
            centre = world.mean(axis=0)
            if not (-ARENA_MARGIN_CM <= centre[0] <= MAZE_COLS * CELL_SIZE_CM + ARENA_MARGIN_CM
                    and -ARENA_MARGIN_CM <= centre[1] <= MAZE_ROWS * CELL_SIZE_CM + ARENA_MARGIN_CM):
                self.stats["reject_outside"] += 1
                continue
            valid.append((centre, world, raw))
        if not valid:
            return None, None
        if self.last is None:
            return "accept", min(valid, key=lambda v: abs(np.linalg.norm(
                v[1] - np.roll(v[1], -1, axis=0), axis=1).mean() - BOT_MARKER_SIZE_CM))

        dt = max(t - self.last["t"], 1e-3)
        predicted = self.last["xy"] + self._v_xy * dt
        gate = GATE_BASE_CM + MAX_BOT_SPEED_CM_S * dt
        dists = [np.linalg.norm(v[0] - predicted) for v in valid]
        best = int(np.argmin(dists))
        # Beyond the gate = faster than the bot can move: a false detection,
        # or the bot was picked up and put down elsewhere (see _confirm_jump).
        return ("accept" if dists[best] <= gate else "jump"), valid[best]

    def _accept(self, chosen, t):
        centre, world, raw = chosen
        forward = (world[0] + world[1]) / 2 - (world[3] + world[2]) / 2   # bottom edge -> top edge
        heading = math.degrees(math.atan2(forward[1], forward[0]))
        px = raw.mean(axis=0)
        if self.last is not None:
            dt = t - self.last["t"]
            if dt > 1e-6:
                self._v_px = 0.5 * self._v_px + 0.5 * (px - self.last["px"]) / dt
                self._v_xy = 0.5 * self._v_xy + 0.5 * (centre - self.last["xy"]) / dt
        self.last = {"t": t, "px": px, "xy": centre,
                     "side_px": float(np.linalg.norm(raw - np.roll(raw, -1, axis=0), axis=1).mean())}

        # Unwrapped so the filter never averages across the +-180 seam.
        if self._heading_unwrapped is None:
            self._heading_unwrapped = heading
        else:
            self._heading_unwrapped += (heading - self._heading_unwrapped + 180.0) % 360.0 - 180.0
        x = self._fx(centre[0], t)
        y = self._fy(centre[1], t)
        heading = (self._fh(self._heading_unwrapped, t) + 180.0) % 360.0 - 180.0
        bearing = heading_to_bearing(heading)
        row, col = world_to_cell(x, y)
        return BotPose(t=t, x_cm=x, y_cm=y, heading_deg=heading, bearing_deg=bearing,
                       row=row, col=col, direction=yaw_to_direction(bearing), corners_raw=raw)


# ============================== OUTPUT =======================================

class Publisher:
    """MQTT output: the established pose topics (unchanged formats) plus the
    localization/status heartbeat with a last-will (see STATUS_TOPIC)."""

    def __init__(self, broker, port):
        self.broker, self.port = broker, port
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self.client.will_set(STATUS_TOPIC, OFFLINE_STATUS, qos=1, retain=True)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.reconnect_delay_set(min_delay=1, max_delay=5)
        # Async + loop_start: an unreachable broker never blocks or kills the
        # camera loop -- paho keeps retrying in the background, and publishes
        # made while disconnected are simply dropped.
        self.client.connect_async(broker, port, keepalive=MQTT_KEEPALIVE_S)
        self.client.loop_start()
        self._last_start_pose_t = None
        self._last_state = None
        self._last_status_t = -math.inf
        self._closing = False
        log.info("MQTT: publishing to %s:%d (connecting...)", broker, port)

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            log.warning("MQTT connect to %s:%d refused: %s", self.broker, self.port, reason_code)
            return
        log.info("MQTT connected to %s:%d", self.broker, self.port)
        self._last_state = None    # re-assert the retained status right away

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        if not self._closing:
            log.warning("MQTT disconnected (%s) -- retrying in the background", reason_code)

    def pose(self, p):
        self.client.publish(POSE_TOPIC, json.dumps({"row": p.row, "col": p.col, "yaw": round(p.heading_deg, 2)}))
        self.client.publish(ROBOT_YAW_TOPIC, f"{p.bearing_deg:.2f}")
        # Deliberately NOT swapped like every other consumer of pacman/pose's
        # row/col: digital_twin_viz.py undoes the swap on the way in
        # (internal_row=data.col, internal_col=data.row) and _to_bot_pair()
        # re-applies the same swap on the way out (bot_x=internal_col,
        # bot_y=internal_row) -- the two cancel, so the raw row/col here
        # already equal the firmware's x/y directly.
        if self._last_start_pose_t is None or p.t - self._last_start_pose_t >= POSE_CORRECTION_PERIOD_S:
            self._last_start_pose_t = p.t
            self.client.publish(START_POSE_TOPIC, json.dumps({"x": p.row, "y": p.col, "direction": p.direction}))

    def status(self, payload, now):
        if payload["state"] == self._last_state and now - self._last_status_t < STATUS_PERIOD_S:
            return
        self._last_state, self._last_status_t = payload["state"], now
        self.client.publish(STATUS_TOPIC, json.dumps(payload, separators=(",", ":")), retain=True)

    def close(self):
        self._closing = True
        info = self.client.publish(STATUS_TOPIC, OFFLINE_STATUS, qos=1, retain=True)
        try:
            info.wait_for_publish(timeout=1.0)
        except (RuntimeError, ValueError):
            pass   # not connected -- the broker's last-will covers it
        self.client.disconnect()
        self.client.loop_stop()


class Localizer:
    """One frame in -> arena check, exposure step, bot pose, publish."""

    def __init__(self, camera, publisher, mode):
        self.camera = camera
        self.publisher = publisher
        self.arena = ArenaCalibrator(build_detector(ARUCO_DICT_ID),
                                     build_detector(ARUCO_DICT_ID, CORNER_ADAPTIVE_THRESH_CONSTANT))
        if mode == "saved":
            calib = load_calibration(CALIBRATION_FILE)
            if calib is not None:
                self.arena.adopt(calib)
                log.info("Started from the saved arena snapshot -- still verified against the corner markers")
            else:
                log.warning("No usable saved snapshot -- taking a fresh one")
        self.tracker = BotTracker(build_detector(BOT_ARUCO_DICT_ID))
        self.exposure = ExposureController(camera)
        self.pose = None
        self.state = "starting"
        self.fps = 0.0
        self.proc_ms = 0.0
        self._last_t = None
        self._started = time.monotonic()

    def process(self, frame, t):
        t0 = time.monotonic()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        self.arena.update(gray, t)
        self.exposure.update(gray, self.arena.meter_mask(gray.shape))
        pose = self.tracker.update(gray, t, self.arena.calib if self.arena.valid else None)
        if pose is not None:
            self.pose = pose
            self.publisher.pose(pose)
        if not self.arena.valid:
            self.state = "calibrating"
        elif self.tracker.last is None:
            self.state = "bot_lost"
        else:
            self.state = "tracking"
        if self._last_t is not None and t > self._last_t:
            self.fps = 0.9 * self.fps + 0.1 / (t - self._last_t) if self.fps else 1.0 / (t - self._last_t)
        self._last_t = t
        self.proc_ms = 0.9 * self.proc_ms + 0.1 * (time.monotonic() - t0) * 1000.0

    def no_frame(self, now):
        if self.camera.seconds_since_frame(now) > CAMERA_STALL_S and now - self._started > CAMERA_STALL_S:
            self.state = "camera_lost"

    def status_payload(self, now):
        exposure_ms, gain = self.exposure.setting
        return {
            "state": self.state,
            "bot_age_ms": None if self.pose is None else int(1000 * (now - self.pose.t)),
            "corners": self.arena.corners_ok(),
            "fps": round(self.fps, 1),
            "level": None if self.exposure.level is None else round(self.exposure.level),
            "exp_ms": exposure_ms,
            "gain": gain,
            "moves": self.arena.moves,
            "reconnects": self.camera.reconnects,
        }


# ============================== DISPLAY ======================================

_STATE_TEXT = {
    "starting": ("Starting...", (200, 200, 200)),
    "camera_lost": ("CAMERA LOST - reconnecting", (0, 0, 255)),
    "calibrating": ("CALIBRATING - taking arena snapshot (keep the arena still)", (0, 165, 255)),
    "bot_lost": ("BOT NOT VISIBLE", (0, 165, 255)),
    "tracking": ("TRACKING", (0, 255, 0)),
}


def _put_lines(img, lines, x=10, y=10, scale=0.6):
    """Text on a dark backing box -- readable on the white mat in any light."""
    for text, colour in lines:
        (tw, th), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)
        cv2.rectangle(img, (x - 4, y - 3), (x + tw + 4, y + th + base + 1), (0, 0, 0), -1)
        cv2.putText(img, text, (x, y + th), cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 2, cv2.LINE_AA)
        y += th + base + 8


class Display:
    WINDOW = "Maze Localization"

    def __init__(self):
        cv2.namedWindow(self.WINDOW, cv2.WINDOW_NORMAL)
        self._size = None
        self._seen_visible = False
        self.closed = False

    def _setup(self, w, h):
        # Rendered through display_k (alpha=1: keep every source pixel) rather
        # than CAMERA_MATRIX, which crops the edges. All math stays in
        # CAMERA_MATRIX pixels; _to_display (scale + shift) maps overlays.
        display_k, _ = cv2.getOptimalNewCameraMatrix(CAMERA_MATRIX, DIST_COEFFS, (w, h), 1.0)
        self._to_display = display_k @ K_INV
        self._maps = cv2.initUndistortRectifyMap(CAMERA_MATRIX, DIST_COEFFS, None, display_k,
                                                 (w, h), cv2.CV_16SC2)
        scale = min(1.0, DISPLAY_MAX_WIDTH / w)
        self._out_size = (int(w * scale), int(h * scale))
        cv2.resizeWindow(self.WINDOW, *self._out_size)
        self._size = (w, h)

    def _pts(self, raw):
        """Raw camera pixels -> display pixels."""
        und = undistort_pixels(raw).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(und, self._to_display).reshape(-1, 2)

    def show(self, frame, loc):
        """Draw and handle the window; returns the key pressed (or -1)."""
        if frame is None:
            img = np.zeros((360, 640, 3), np.uint8)
            _put_lines(img, [("Waiting for camera...", (200, 200, 200))])
        else:
            h, w = frame.shape[:2]
            if self._size != (w, h):
                self._setup(w, h)
            img = cv2.remap(frame, *self._maps, cv2.INTER_LINEAR)
            if loc.state == "camera_lost":
                img //= 3
            self._draw_scene(img, loc)
            if self._out_size[0] < w:
                img = cv2.resize(img, self._out_size, interpolation=cv2.INTER_AREA)
            self._draw_text(img, loc)
        cv2.imshow(self.WINDOW, img)
        key = cv2.waitKey(1)
        # Closed with the window's X button. Only trusted once the window has
        # been seen visible: some backends report a new window as hidden at first.
        visible = cv2.getWindowProperty(self.WINDOW, cv2.WND_PROP_VISIBLE) >= 1
        self._seen_visible = self._seen_visible or visible
        self.closed = self._seen_visible and not visible
        return key & 0xFF if key >= 0 else -1

    def _draw_scene(self, img, loc):
        arena = loc.arena
        if arena.calib is not None:
            draw_grid(img, self._to_display @ arena.calib["H_inv"],
                      (0, 255, 255) if arena.valid else (0, 0, 255))
            if not arena.acquiring:
                for cid, exp in arena.expected.items():
                    ok = arena.status.get(cid) == "ok"
                    pts = self._pts(exp).astype(np.int32)
                    cv2.polylines(img, [pts], True, (0, 200, 0) if ok else (0, 140, 255), 2)
        if loc.tracker.roi is not None:
            x0, y0, x1, y1 = loc.tracker.roi
            box = self._pts(np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], dtype=np.float64))
            cv2.polylines(img, [box.astype(np.int32)], True, (160, 160, 160), 1)
        p = loc.pose
        if p is not None and loc.tracker.last is not None and loc._last_t - p.t < 0.3:
            pts = self._pts(p.corners_raw)
            cv2.polylines(img, [pts.astype(np.int32)], True, (0, 255, 0), 2)
            centre = pts.mean(axis=0)
            tip = centre + 3.0 * ((pts[0] + pts[1]) / 2 - centre)
            cv2.arrowedLine(img, tuple(centre.astype(int)), tuple(tip.astype(int)), (255, 0, 255), 2,
                            tipLength=0.3)

    def _draw_text(self, img, loc):
        text, colour = _STATE_TEXT[loc.state]
        if loc.state == "calibrating" and loc.arena.moves:
            text = "ARENA MOVED - re-snapshot once it is still"
        if loc.state == "tracking" and loc.pose is not None:
            p = loc.pose
            text += (f"  row {p.row}  col {p.col}  bearing {p.bearing_deg:.0f} ({'NESW'[p.direction]})"
                     f"  x {p.x_cm:.1f}  y {p.y_cm:.1f} cm")
        exposure_ms, gain = loc.exposure.setting
        level = "--" if loc.exposure.level is None else f"{loc.exposure.level:.0f}"
        exposure = ("camera auto-exposure" if exposure_ms is None
                    else f"exposure {exposure_ms:.1f} ms  gain {gain}")
        corners = "  ".join(f"{cid}:{loc.arena.status.get(cid, '')}" for cid in CORNER_IDS)
        _put_lines(img, [
            (text, colour),
            (f"FPS {loc.fps:.1f}  proc {loc.proc_ms:.0f} ms", (0, 255, 0)),
            (f"{exposure}  mat level {level} (target {AE_LEVEL_BAND[0]}-{AE_LEVEL_BAND[1]})", (255, 255, 255)),
            (f"corners  {corners}", (255, 255, 255)),
        ])
        _put_lines(img, [("q quit   c re-snapshot arena", (200, 200, 200))], y=img.shape[0] - 30, scale=0.5)

    def close(self):
        cv2.destroyAllWindows()


# ============================== MAIN =========================================

def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mode", choices=["live", "saved"], default=CALIBRATION_MODE,
        help="'live': take a fresh arena snapshot at startup. 'saved': start from the "
             "snapshot in CALIBRATION_FILE (still verified, and replaced if the arena moved).",
    )
    parser.add_argument("--headless", action="store_true", help="no window (Ctrl+C to stop)")
    return parser.parse_args()


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    args = parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        datefmt="%H:%M:%S")
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)   # clean shutdown under systemd/kill
    log.info("Lens calibration: %s", CAMERA_CALIBRATION_SOURCE)

    camera = Camera(VIDEO_SOURCE)
    publisher = Publisher(LOCALIZER_BROKER, MQTT_PORT)
    localizer = Localizer(camera, publisher, args.mode)
    display = None if args.headless else Display()
    log.info("Running (%s mode)%s", args.mode, " -- Ctrl+C to stop" if args.headless
             else " -- keys: q quit, c re-snapshot arena")

    seq, frame, errors = 0, None, 0
    try:
        while True:
            item = camera.wait_frame(seq, timeout=0.1)
            now = time.monotonic()
            if item is None:
                localizer.no_frame(now)
            else:
                seq, t, frame = item
                try:
                    localizer.process(frame, t)
                except Exception:   # one bad frame must not take localization down
                    errors += 1
                    if errors <= 3 or errors % 100 == 0:
                        log.exception("Frame processing failed (%d so far) -- continuing", errors)
            publisher.status(localizer.status_payload(now), now)
            if display is not None:
                key = display.show(frame, localizer)
                if key == ord("q") or display.closed:
                    break
                if key == ord("c"):
                    localizer.arena.restart("re-snapshot requested with 'c'")
    except KeyboardInterrupt:
        pass
    finally:
        log.info("Shutting down")
        publisher.close()
        camera.stop(CAMERA_EXIT_CONTROLS)
        if display is not None:
            display.close()


if __name__ == "__main__":
    main()
