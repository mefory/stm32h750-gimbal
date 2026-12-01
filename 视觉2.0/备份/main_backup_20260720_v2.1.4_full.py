# -*- coding: utf-8 -*-
"""
MaixCAM2 A4 center + purple laser two-stage tracker.

Control strategy:
  1. COARSE: YOLO black-frame center points the gimbal roughly at the A4.
  2. LOCK_PENDING: confirm the purple spot for several consecutive samples.
  3. FINE: send image_center + (A4_center - laser_center).
  4. HOLD: after a short laser miss, follow the A4 center while reacquiring.
  5. A4 short miss: extrapolate recent target motion with decaying velocity.

The STM32 keeps using the original 9-byte 0xAA target packet. Only bits 1..2
of FLAGS are used for diagnostics; bit 0 remains the target-lost flag.
"""

from struct import pack
import os
import socket

from maix import app, camera, display, err, image, nn, pinmap, sys, time, uart

try:
    from maix import network
except Exception:
    network = None

try:
    import cv2
    import numpy as np
    HAS_OPENCV = True
except Exception as cv_import_error:
    cv2 = None
    np = None
    HAS_OPENCV = False
    print("[!] OpenCV unavailable, use YOLO box center only: %s" % cv_import_error)


# ============================================================================
# User tuning
# ============================================================================
MODEL_PATH = "/root/models/best.mud"
CONF_TH = 0.50
IOU_TH = 0.45

# Official MaixPy docs: dual_buff=True returns the previous frame's detection.
# Keep it False here so YOLO, black-frame CV and laser coordinates belong to
# the same frame. If measured FPS is too low, True can be tested later.
YOLO_DUAL_BUFF = False

DISPLAY = True
DRAW_BOX = False
SHOW_FPS = True
DRAW_DEBUG = False
SHOW_TIMING = False
DEBUG_PRINT_EVERY = 30

# Packaged-app debug output. Files are created beside this main.py, normally:
# /maixapp/apps/<app_id>/debug/
APP_DIR = (os.path.dirname(os.path.abspath(__file__))
           if "__file__" in globals() else os.getcwd())
DEBUG_DIR = os.path.join(APP_DIR, "debug")
DEBUG_FILE_LOG = False
DEBUG_FILE_LOG_EVERY = 30       # One CSV row about every second at 30 FPS.
DEBUG_FILE_FLUSH_EVERY = 5      # Flush every N rows; state events flush at once.
DEBUG_TX_FLUSH_EVERY = 50       # Flush the per-packet link log in batches.
DEBUG_ROTATE_ON_START_BYTES = 4 * 1024 * 1024

# Frame writes cause a visible hitch, so both options are disabled by default.
# Saved files use fixed slots and are overwritten instead of growing forever.
DEBUG_SAVE_FRAMES = False
DEBUG_SAVE_FRAME_EVERY = 300
DEBUG_SAVE_ON_STATE_CHANGE = False
DEBUG_MAX_SAVED_FRAMES = 30

CAM_FPS = 120
CAM_BUFF_NUM = 1

# Color thresholds are more repeatable with fixed exposure/white balance.
# Leave these disabled for the first test, observe a stable scene, then record
# suitable values and enable them. WB order is [R, Gr, Gb, B].
CAM_EXPOSURE_US = 0             # 0 keeps auto exposure; e.g. 1000 = manual.
CAM_GAIN = -1                   # <0 keeps current/auto gain.
CAM_MANUAL_AWB = False
CAM_WB_GAIN = [0.0682, 0.0, 0.0, 0.04897]  # MaixCAM2 official starting point.

# Pure UART test: MaixCAM2 A21(TX)/A22(RX) connects directly to STM32 UART4.
LINK_MODE = "uart"

WIFI_CONNECT_IN_SCRIPT = False
WIFI_SSID = "666"
WIFI_PASSWORD = "12345689"
WIFI_CONNECT_TIMEOUT_S = 15
ESP32_UDP_IP = "255.255.255.255"
ESP32_UDP_PORT = 5005
MAIX_UDP_PORT = 5006
UDP_HELLO_PERIOD_MS = 500

# Best-effort diagnostics go directly to the PC. They never participate in
# the gimbal control path and are safe to drop if the PC is offline.
PC_DEBUG_IP = "255.255.255.255"
PC_DEBUG_PORT = 5100
LIVE_DEBUG = False
LIVE_DEBUG_TRACK_EVERY = 3

UART_BAUDRATE = 460800
UART_DEVICE = "/dev/ttyS4" if sys.device_id() == "maixcam2" else "/dev/ttyS0"

FRAME_CENTER_X = 320
FRAME_CENTER_Y = 240

# If an axis moves away from the target in FINE state, change its sign to -1.
ERR_SIGN_X = 1
ERR_SIGN_Y = 1

# Target detection and precise black-frame center. During a short YOLO miss,
# extrapolate the recent A4 image motion instead of immediately stopping.
TARGET_LOST_CONFIRM = 7
TARGET_TREND_COAST_FRAMES = 5
TARGET_TREND_FILTER_GAIN = 0.55
TARGET_TREND_MAX_STEP_X = 48.0
TARGET_TREND_MAX_STEP_Y = 42.0
TARGET_TREND_SPEED_DEADZONE = 0.8
TARGET_TREND_DECAY = (1.00, 0.82, 0.64, 0.46, 0.28)
TARGET_ASSOC_MAX_DIST = 140
TARGET_JUMP_MAX_PX = 90
TARGET_JUMP_CONFIRM_FRAMES = 2
TARGET_JUMP_CONFIRM_DIST = 45
TARGET_CV_INTERVAL = 8          # Precise center changes slowly; reduce CV hitches.
TARGET_CV_MARGIN = 0.35         # Crop expansion relative to YOLO box size.
TARGET_CV_MIN_BOX = 32
TARGET_OFFSET_GAIN = 0.35       # New precise-center correction weight.
TARGET_OFFSET_MAX_PX = 80

# Purple/UV laser LAB threshold: [L_MIN, L_MAX, A_MIN, A_MAX, B_MIN, B_MAX].
# This is only used as a fallback if OpenCV local-contrast detection fails.
UV_LAB_THRESHOLDS = [
    [45, 100, -45, 45, -90, 5],
]

UV_MIN_PIXELS = 2
UV_MIN_AREA = 2
UV_MAX_AREA = 500
UV_MAX_ASPECT = 4.0
UV_ACQUIRE_STRIDE = 2
UV_TRACK_STRIDE = 1
UV_MERGE = True

# Primary laser detector. Use the RGB crop without a memory copy, then combine
# purple excess and local brightness contrast. This avoids RGB->BGR->LAB
# conversion on every frame while retaining the compact-highlight constraint.
LASER_USE_LOCAL_CONTRAST = True
UV_LOCAL_GRAY_MIN = 160.0
UV_LOCAL_PURPLE_EXCESS_MIN = 6   # min(R, B) - G
UV_LOCAL_RB_DIFF_MAX = 30        # purple has similar R and B components
UV_LOCAL_CONTRAST_MIN = 10.0
UV_LOCAL_BLUR_SIGMA = 3.0
UV_LOCAL_MIN_AREA = 2
UV_LOCAL_MAX_AREA = 120
UV_LOCAL_MAX_SIZE = 20

# Once locked, use a wider mask inside the small tracking ROI. A hard motion
# gate prevents the wider threshold from switching to another highlight.
UV_TRACK_GRAY_MIN = 130.0
UV_TRACK_PURPLE_EXCESS_MIN = 4
UV_TRACK_RB_DIFF_MAX = 45
UV_TRACK_CONTRAST_MIN = 6.0
LASER_TRACK_MAX_STEP = 26

# Interior tracking still rejects the black-frame purple fringe. Near an A4
# edge, release the paper mask and rely on the small motion gate so the real
# laser can cross the border without repeatedly disappearing and relocking.
LASER_PAPER_INSET_X = 0.03
LASER_PAPER_INSET_Y = 0.06
LASER_PAPER_FALLBACK_INSET_X = 0.04
LASER_PAPER_FALLBACK_INSET_Y = 0.08
LASER_PAPER_CORNERS_MAX_AGE = TARGET_CV_INTERVAL * 3
LASER_PAPER_EDGE_RELEASE_PX = 28
LASER_OUTSIDE_SCORE_PENALTY = 0.012
LASER_REACQUIRE_DISTANCE_PENALTY = 0.025

# Laser search schedule. Acquisition is deliberately wider than the paper so
# an initially off-paper spot can still be found and pulled back.
LASER_ACQUIRE_EVERY = 2
LASER_ACQUIRE_TARGET_RADIUS = 180
LASER_ACQUIRE_EXPAND = 0.45
LASER_ACQUIRE_MIN_PAD = 50
LASER_TRACK_ROI_RADIUS = 42
LASER_RECOVER_EXPAND_AFTER = 1
LASER_CONFIRM_FRAMES = 3
LASER_HOLD_ENTER_FRAMES = 3
LASER_RECOVER_CONFIRM_FRAMES = 2
LASER_CONFIRM_MAX_STEP = 70
LASER_FALLBACK_FRAMES = 8

# Filter the relative error once. Do not filter target and laser separately.
ERROR_FILTER_GAIN_NEAR = 0.55
ERROR_FILTER_GAIN_FAR = 0.80
ERROR_FILTER_FAR_PX = 45
FINE_BLEND_FRAMES = 5

# COARSE follows the A4 frame rather than the laser.  Keep full useful Pan
# response while preventing one bad box at the image edge from producing an
# unbounded command.
COARSE_COMMAND_MAX_X = 180
COARSE_COMMAND_MAX_Y = 140
COARSE_TRACK_GAIN_X = 1.35
COARSE_TRACK_GAIN_Y = 1.25

# While the laser is missing, combine A4 coarse tracking with the last known
# laser correction. The correction decays to zero, so recovery keeps moving in
# the useful direction briefly but cannot run indefinitely on stale data.
LASER_RECOVERY_COMMAND_DECAY = (1.00, 0.85, 0.68, 0.50,
                                0.34, 0.22, 0.12, 0.0)

COLOR_BOX = image.COLOR_RED
COLOR_TARGET = image.COLOR_YELLOW
COLOR_SEARCH = image.COLOR_BLUE
COLOR_ERROR = image.COLOR_GREEN
COLOR_TEXT = image.COLOR_WHITE
COLOR_LASER = image.Color.from_rgb(180, 40, 255)


# ============================================================================
# States and UART protocol
# ============================================================================
STATE_COARSE = 0
STATE_LOCK_PENDING = 1
STATE_FINE = 2
STATE_HOLD = 3

STATE_NAMES = {
    STATE_COARSE: "COARSE",
    STATE_LOCK_PENDING: "LOCK_PENDING",
    STATE_FINE: "FINE",
    STATE_HOLD: "HOLD",
}

MODE_FINE = 0
MODE_HOLD = 1
MODE_COARSE = 2


def send_target(ser, seq_ref, cx, cy, lost, mode=MODE_FINE,
                frame_index=-1):
    if ser is None:
        return seq_ref

    flags = 0x01 if lost else ((mode & 0x03) << 1)
    if lost:
        x_val = 0xFFFF
        y_val = 0xFFFF
    else:
        x_val = int(max(0, min(65535, cx))) & 0xFFFF
        y_val = int(max(0, min(65535, cy))) & 0xFFFF

    x_h, x_l = (x_val >> 8) & 0xFF, x_val & 0xFF
    y_h, y_l = (y_val >> 8) & 0xFF, y_val & 0xFF
    seq = seq_ref & 0xFF
    checksum = x_h ^ x_l ^ y_h ^ y_l ^ seq ^ flags
    packet = pack("<9B", 0xAA, x_h, x_l, y_h, y_l,
                  seq, flags, checksum, 0x55)
    send_tick = time.ticks_ms()
    write_len = ser.write(packet)
    debug_recorder.tx(frame_index, send_tick, seq, x_val, y_val,
                      flags, mode, write_len, LINK_MODE)
    if live_debug is not None:
        live_debug.tx(frame_index, send_tick, seq, x_val, y_val,
                      flags, mode, write_len)
    return (seq_ref + 1) & 0xFFFF


# ============================================================================
# Geometry and common helpers
# ============================================================================
def clamp_roi(roi, img_w, img_h):
    x, y, w, h = roi
    x0 = max(0, int(x))
    y0 = max(0, int(y))
    x1 = min(img_w, int(x + w))
    y1 = min(img_h, int(y + h))
    return (x0, y0, max(0, x1 - x0), max(0, y1 - y0))


def expand_roi(roi, img_w, img_h, ratio, min_pad=0):
    x, y, w, h = roi
    px = max(min_pad, int(w * ratio))
    py = max(min_pad, int(h * ratio))
    return clamp_roi((x - px, y - py, w + 2 * px, h + 2 * py),
                     img_w, img_h)


def point_roi(point, radius, img_w, img_h):
    return clamp_roi((point[0] - radius, point[1] - radius,
                      2 * radius, 2 * radius), img_w, img_h)


def point_dist_sq(a, b):
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return dx * dx + dy * dy


def draw_cross(img, x, y, color, size=8, thickness=2):
    x = int(x)
    y = int(y)
    img.draw_line(x - size, y, x + size, y, color=color, thickness=thickness)
    img.draw_line(x, y - size, x, y + size, color=color, thickness=thickness)


def smooth_ms(old, new, gain=0.20):
    return old + gain * (new - old) if old > 0 else new


def update_error_filter(old, raw):
    if old is None:
        return raw
    mag = max(abs(raw[0]), abs(raw[1]))
    gain = ERROR_FILTER_GAIN_FAR if mag >= ERROR_FILTER_FAR_PX else ERROR_FILTER_GAIN_NEAR
    return (old[0] + gain * (raw[0] - old[0]),
            old[1] + gain * (raw[1] - old[1]))


def blend_command(start, target, step, total):
    if start is None or total <= 0 or step >= total:
        return target
    ratio = float(step + 1) / float(total)
    return (start[0] + ratio * (target[0] - start[0]),
            start[1] + ratio * (target[1] - start[1]))


def clamp_center_command(point, max_x, max_y):
    return (max(FRAME_CENTER_X - max_x,
                min(FRAME_CENTER_X + max_x, point[0])),
            max(FRAME_CENTER_Y - max_y,
                min(FRAME_CENTER_Y + max_y, point[1])))


def make_coarse_command(target_center):
    """Amplify A4-center error enough to cross the STM32 start deadzone."""
    command = (
        FRAME_CENTER_X +
        COARSE_TRACK_GAIN_X * (target_center[0] - FRAME_CENTER_X),
        FRAME_CENTER_Y +
        COARSE_TRACK_GAIN_Y * (target_center[1] - FRAME_CENTER_Y),
    )
    return clamp_center_command(
        command, COARSE_COMMAND_MAX_X, COARSE_COMMAND_MAX_Y)


def make_laser_recovery_command(target_center, fine_command, miss_count):
    """Follow A4 while briefly continuing the last useful laser correction."""
    coarse_command = make_coarse_command(target_center)
    if fine_command is None or miss_count <= 0:
        return coarse_command

    index = min(miss_count - 1, len(LASER_RECOVERY_COMMAND_DECAY) - 1)
    gain = LASER_RECOVERY_COMMAND_DECAY[index]
    recovery_command = (
        coarse_command[0] + gain * (fine_command[0] - FRAME_CENTER_X),
        coarse_command[1] + gain * (fine_command[1] - FRAME_CENTER_Y),
    )
    return clamp_center_command(
        recovery_command, COARSE_COMMAND_MAX_X, COARSE_COMMAND_MAX_Y)


def update_target_trend(last_center, last_frame, velocity,
                        new_center, new_frame):
    """Estimate accepted YOLO center velocity in pixels per frame."""
    if last_center is None or last_frame < 0:
        return new_center, new_frame, (0.0, 0.0)

    frame_gap = max(1, new_frame - last_frame)
    raw_vx = (new_center[0] - last_center[0]) / frame_gap
    raw_vy = (new_center[1] - last_center[1]) / frame_gap
    raw_vx = max(-TARGET_TREND_MAX_STEP_X,
                 min(TARGET_TREND_MAX_STEP_X, raw_vx))
    raw_vy = max(-TARGET_TREND_MAX_STEP_Y,
                 min(TARGET_TREND_MAX_STEP_Y, raw_vy))
    if abs(raw_vx) < TARGET_TREND_SPEED_DEADZONE:
        raw_vx = 0.0
    if abs(raw_vy) < TARGET_TREND_SPEED_DEADZONE:
        raw_vy = 0.0

    if velocity is None:
        filtered = (raw_vx, raw_vy)
    else:
        gain = TARGET_TREND_FILTER_GAIN
        filtered = (velocity[0] + gain * (raw_vx - velocity[0]),
                    velocity[1] + gain * (raw_vy - velocity[1]))
    return new_center, new_frame, filtered


def predict_target_center(last_center, velocity, missing_frames,
                          offset=None, clamp_output=True):
    """Predict A4 center with a decaying finite-horizon velocity model."""
    if last_center is None:
        return None
    if velocity is None:
        velocity = (0.0, 0.0)

    horizon = min(max(0, missing_frames), len(TARGET_TREND_DECAY))
    travel_gain = 0.0
    for index in range(horizon):
        travel_gain += TARGET_TREND_DECAY[index]

    offset_x = offset[0] if offset is not None else 0.0
    offset_y = offset[1] if offset is not None else 0.0
    predicted = (last_center[0] + velocity[0] * travel_gain + offset_x,
                 last_center[1] + velocity[1] * travel_gain + offset_y)
    if clamp_output:
        return clamp_center_command(
            predicted, COARSE_COMMAND_MAX_X, COARSE_COMMAND_MAX_Y)
    return predicted


def gate_target_candidate(center, roi, last_center, last_roi,
                          pending_center, pending_count):
    """Require two consistent frames before accepting a large YOLO jump."""
    if last_center is None:
        return center, roi, None, 0, True

    max_step_sq = TARGET_JUMP_MAX_PX * TARGET_JUMP_MAX_PX
    if point_dist_sq(center, last_center) <= max_step_sq:
        return center, roi, None, 0, True

    confirm_dist_sq = TARGET_JUMP_CONFIRM_DIST * TARGET_JUMP_CONFIRM_DIST
    if (pending_center is not None and
            point_dist_sq(center, pending_center) <= confirm_dist_sq):
        pending_count += 1
    else:
        pending_center = center
        pending_count = 1

    if pending_count >= TARGET_JUMP_CONFIRM_FRAMES:
        return center, roi, None, 0, True

    return last_center, last_roi, pending_center, pending_count, False


# ============================================================================
# YOLO target selection
# ============================================================================
def pick_target(objs, last_center=None):
    best = None

    if last_center is not None:
        max_dist_sq = TARGET_ASSOC_MAX_DIST * TARGET_ASSOC_MAX_DIST
        best_dist_sq = max_dist_sq
        for obj in objs:
            center = (obj.x + obj.w * 0.5, obj.y + obj.h * 0.5)
            dist_sq = point_dist_sq(center, last_center)
            if dist_sq <= best_dist_sq:
                best_dist_sq = dist_sq
                best = obj

    if best is None:
        best_area = 0
        for obj in objs:
            area = obj.w * obj.h
            if area > best_area:
                best_area = area
                best = obj

    if best is None:
        return None, None

    center = (best.x + best.w * 0.5, best.y + best.h * 0.5)
    roi = (best.x, best.y, best.w, best.h)
    return center, roi


# ============================================================================
# Precise A4 center from the black frame
# ============================================================================
def order_points(points):
    rect = np.zeros((4, 2), dtype=np.float32)
    sums = points.sum(axis=1)
    diffs = np.diff(points, axis=1).reshape(-1)
    rect[0] = points[np.argmin(sums)]
    rect[2] = points[np.argmax(sums)]
    rect[1] = points[np.argmin(diffs)]
    rect[3] = points[np.argmax(diffs)]
    return rect


def cross_2d(a, b):
    return float(a[0] * b[1] - a[1] * b[0])


def diagonal_center(corners):
    """Projective center: intersection of TL-BR and TR-BL diagonals."""
    tl, tr, br, bl = corners
    r = br - tl
    s = bl - tr
    denominator = cross_2d(r, s)
    if abs(denominator) < 1e-6:
        return None
    t = cross_2d(tr - tl, s) / denominator
    if t < 0.0 or t > 1.0:
        return None
    point = tl + t * r
    return (float(point[0]), float(point[1]))


def find_contours(binary):
    result = cv2.findContours(binary, cv2.RETR_CCOMP,
                              cv2.CHAIN_APPROX_SIMPLE)
    if len(result) == 2:
        return result[0], result[1]
    return result[1], result[2]


def detect_black_frame_center(img, yolo_roi):
    if not HAS_OPENCV:
        return None, None

    x, y, w, h = yolo_roi
    if w < TARGET_CV_MIN_BOX or h < TARGET_CV_MIN_BOX:
        return None, None

    crop_roi = expand_roi(yolo_roi, img.width(), img.height(),
                           TARGET_CV_MARGIN, 4)
    cx, cy, cw, ch = crop_roi
    if cw < 16 or ch < 16:
        return None, None

    try:
        crop_img = img.crop(cx, cy, cw, ch)
        crop_bgr = image.image2cv(crop_img, ensure_bgr=True, copy=True)
    except Exception as exc:
        print("[cv] crop/image2cv failed: %s" % exc)
        return None, None

    gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    binary_images = []

    _, otsu = cv2.threshold(blur, 0, 255,
                            cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    binary_images.append(otsu)
    try:
        adaptive = cv2.adaptiveThreshold(
            blur, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            cv2.THRESH_BINARY_INV, 31, 5)
        binary_images.append(adaptive)
    except Exception:
        pass

    yolo_local_center = (x + w * 0.5 - cx, y + h * 0.5 - cy)
    crop_area = float(cw * ch)
    best = None
    best_score = -1.0

    for binary in binary_images:
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        closed = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel,
                                  iterations=2)
        contours, hierarchy = find_contours(closed)
        if not contours or hierarchy is None:
            continue

        hierarchy = hierarchy[0]
        holes = [contours[i] for i in range(len(contours))
                 if hierarchy[i][3] != -1]
        holes.sort(key=cv2.contourArea, reverse=True)

        for contour in holes[:6]:
            contour_area = cv2.contourArea(contour)
            area_ratio = contour_area / crop_area
            if area_ratio < 0.08 or area_ratio > 0.90:
                continue

            perimeter = cv2.arcLength(contour, True)
            if perimeter < 20:
                continue

            corners = None
            for factor in (0.02, 0.03, 0.05, 0.08, 0.10):
                approx = cv2.approxPolyDP(contour, factor * perimeter, True)
                if len(approx) == 4 and cv2.isContourConvex(approx):
                    corners = order_points(
                        approx.reshape(4, 2).astype(np.float32))
                    break
            if corners is None:
                continue

            edges = [float(np.linalg.norm(corners[i] - corners[(i + 1) % 4]))
                     for i in range(4)]
            if min(edges) < 8 or max(edges) / max(1.0, min(edges)) > 5.0:
                continue

            center = diagonal_center(corners)
            if center is None:
                continue

            dx = center[0] - yolo_local_center[0]
            dy = center[1] - yolo_local_center[1]
            if abs(dx) > w * 0.65 or abs(dy) > h * 0.65:
                continue

            distance = (dx * dx + dy * dy) ** 0.5
            score = contour_area / (1.0 + 0.08 * distance)
            if score > best_score:
                best_score = score
                best = (center, corners)

        if best is not None:
            break

    if best is None:
        return None, None

    center_local, corners_local = best
    center_global = (center_local[0] + cx, center_local[1] + cy)
    corners_global = corners_local + np.float32([cx, cy])
    return center_global, corners_global


def update_target_offset(old_offset, precise_center, yolo_center):
    measured = (precise_center[0] - yolo_center[0],
                precise_center[1] - yolo_center[1])
    if (abs(measured[0]) > TARGET_OFFSET_MAX_PX or
            abs(measured[1]) > TARGET_OFFSET_MAX_PX):
        return old_offset
    if old_offset is None:
        return measured
    return (old_offset[0] + TARGET_OFFSET_GAIN * (measured[0] - old_offset[0]),
            old_offset[1] + TARGET_OFFSET_GAIN * (measured[1] - old_offset[1]))


# ============================================================================
# Purple laser detection
# ============================================================================
def blob_value(blob, name, fallback_index=None, default=0):
    attr = getattr(blob, name, None)
    if callable(attr):
        return attr()
    if attr is not None:
        return attr
    if isinstance(blob, dict):
        return blob.get(name, default)
    if fallback_index is not None and isinstance(blob, (tuple, list)):
        if fallback_index < len(blob):
            return blob[fallback_index]
    return default


def pick_laser_blob(blobs, last_local=None):
    best = None
    best_score = -1.0

    for blob in blobs:
        x = float(blob_value(blob, "x", 0))
        y = float(blob_value(blob, "y", 1))
        w = float(blob_value(blob, "w", 2))
        h = float(blob_value(blob, "h", 3))
        pixels = float(blob_value(blob, "pixels", 4, w * h))
        center_x = float(blob_value(blob, "cx", 5, x + w * 0.5))
        center_y = float(blob_value(blob, "cy", 6, y + h * 0.5))
        area = max(1.0, w * h)

        if area < UV_MIN_AREA or area > UV_MAX_AREA:
            continue
        aspect = max(w, h) / max(1.0, min(w, h))
        if aspect > UV_MAX_ASPECT:
            continue

        density = min(1.0, pixels / area)
        compactness = 1.0 / aspect
        score = pixels * (0.5 + 0.5 * density) * (0.6 + 0.4 * compactness)

        if last_local is not None:
            distance = point_dist_sq((center_x, center_y), last_local) ** 0.5
            score /= 1.0 + 0.04 * distance

        if score > best_score:
            best_score = score
            best = (center_x, center_y, int(x), int(y), int(w), int(h),
                    int(pixels))

    return best


try:
    RGB_FORMAT = image.Format.FMT_RGB888
except Exception:
    RGB_FORMAT = image.Format.FMT_RGB


laser_api_warned = False
laser_cv_warned = False


def detect_laser_blob(img, search_roi, last_laser=None, stride=1):
    global laser_api_warned

    x, y, w, h = clamp_roi(search_roi, img.width(), img.height())
    if w < 3 or h < 3:
        return None, (x, y, w, h), 0

    try:
        work_img = img.crop(x, y, w, h)
        if work_img.format() != RGB_FORMAT:
            work_img = work_img.to_format(RGB_FORMAT)

        last_local = None
        if last_laser is not None:
            last_local = (last_laser[0] - x, last_laser[1] - y)

        blobs = work_img.find_blobs(
            UV_LAB_THRESHOLDS,
            roi=[0, 0, w, h],
            x_stride=stride,
            y_stride=stride,
            pixels_threshold=UV_MIN_PIXELS,
            area_threshold=UV_MIN_AREA,
            merge=UV_MERGE,
        )
        local = pick_laser_blob(blobs, last_local)
    except Exception as exc:
        if not laser_api_warned:
            laser_api_warned = True
            print("[uv] find_blobs failed: %s" % exc)
        return None, (x, y, w, h), 0

    if local is None:
        return None, (x, y, w, h), len(blobs)

    return ((local[0] + x, local[1] + y,
             local[2] + x, local[3] + y,
             local[4], local[5], local[6]),
            (x, y, w, h), len(blobs))


def distance_outside_roi(point, roi):
    px, py = point
    x, y, w, h = roi
    dx = max(x - px, 0.0, px - (x + w))
    dy = max(y - py, 0.0, py - (y + h))
    return (dx * dx + dy * dy) ** 0.5


def point_inside_roi_margin(point, roi, margin):
    px, py = point
    x, y, w, h = roi
    margin = min(float(margin), max(0.0, min(w, h) * 0.45))
    return (x + margin <= px <= x + w - margin and
            y + margin <= py <= y + h - margin)


def make_laser_paper_mask(search_roi, target_roi, paper_corners):
    """Return a crop-local mask that excludes the A4 black frame."""
    x, y, w, h = search_roi
    valid = np.zeros((h, w), dtype=np.uint8)

    if paper_corners is not None:
        try:
            corners = np.asarray(paper_corners, dtype=np.float32).reshape(4, 2)
            center = np.mean(corners, axis=0)
            tx, ty, tw, th = target_roi
            center_matches_target = (
                tx - 0.25 * tw <= center[0] <= tx + 1.25 * tw and
                ty - 0.25 * th <= center[1] <= ty + 1.25 * th
            )
            if center_matches_target:
                inset = corners.copy()
                inset[:, 0] = center[0] + (corners[:, 0] - center[0]) * \
                    (1.0 - LASER_PAPER_INSET_X)
                inset[:, 1] = center[1] + (corners[:, 1] - center[1]) * \
                    (1.0 - LASER_PAPER_INSET_Y)
                local = np.rint(
                    inset - np.float32([x, y])).astype(np.int32)
                cv2.fillConvexPoly(valid, local, 1)
                return valid
        except Exception:
            valid.fill(0)

    # Conservative fallback until precise black-frame corners are available.
    tx, ty, tw, th = target_roi
    x0 = int(tx + tw * LASER_PAPER_FALLBACK_INSET_X)
    x1 = int(tx + tw * (1.0 - LASER_PAPER_FALLBACK_INSET_X))
    y0 = int(ty + th * LASER_PAPER_FALLBACK_INSET_Y)
    y1 = int(ty + th * (1.0 - LASER_PAPER_FALLBACK_INSET_Y))
    local_x0 = max(0, x0 - x)
    local_y0 = max(0, y0 - y)
    local_x1 = min(w, x1 - x)
    local_y1 = min(h, y1 - y)
    if local_x1 > local_x0 and local_y1 > local_y0:
        valid[local_y0:local_y1, local_x0:local_x1] = 1
    return valid


def detect_laser_local_contrast(img, search_roi, target_roi,
                                last_laser=None, tracking=False,
                                paper_corners=None,
                                restrict_to_paper=True):
    """Detect a compact purple local highlight in a small ROI."""
    global laser_cv_warned

    x, y, w, h = clamp_roi(search_roi, img.width(), img.height())
    if w < 5 or h < 5:
        return None, (x, y, w, h), 0, True

    try:
        crop_img = img.crop(x, y, w, h)
        # Official MaixPy API: no copy is safe while crop_img remains alive.
        crop_rgb = image.image2cv(crop_img, ensure_bgr=False, copy=False)
        red = crop_rgb[:, :, 0].astype(np.int16)
        green = crop_rgb[:, :, 1].astype(np.int16)
        blue = crop_rgb[:, :, 2].astype(np.int16)
        gray = (30 * red + 59 * green + 11 * blue).astype(np.float32) / 100.0
        local_gray = cv2.GaussianBlur(
            gray, (0, 0), UV_LOCAL_BLUR_SIGMA)
        contrast = gray - local_gray
        purple_excess = np.minimum(red, blue) - green
        rb_difference = np.abs(red - blue)

        if tracking:
            gray_min = UV_TRACK_GRAY_MIN
            purple_excess_min = UV_TRACK_PURPLE_EXCESS_MIN
            rb_difference_max = UV_TRACK_RB_DIFF_MAX
            contrast_min = UV_TRACK_CONTRAST_MIN
        else:
            gray_min = UV_LOCAL_GRAY_MIN
            purple_excess_min = UV_LOCAL_PURPLE_EXCESS_MIN
            rb_difference_max = UV_LOCAL_RB_DIFF_MAX
            contrast_min = UV_LOCAL_CONTRAST_MIN

        mask = (
            (gray >= gray_min) &
            (purple_excess >= purple_excess_min) &
            (rb_difference <= rb_difference_max) &
            (contrast >= contrast_min)
        ).astype(np.uint8)
        if restrict_to_paper:
            paper_mask = make_laser_paper_mask(
                (x, y, w, h), target_roi, paper_corners)
            mask &= paper_mask

        # After lock, the spot is nearly fixed in camera coordinates. Select
        # the strongest valid local peak near the previous point directly;
        # connected-component analysis is only needed for first acquisition.
        if tracking and last_laser is not None:
            valid = mask.astype(bool)
            grid_y, grid_x = np.ogrid[:h, :w]
            last_local_x = last_laser[0] - x
            last_local_y = last_laser[1] - y
            valid &= ((grid_x - last_local_x) ** 2 +
                      (grid_y - last_local_y) ** 2 <=
                      LASER_TRACK_MAX_STEP * LASER_TRACK_MAX_STEP)
            if not np.any(valid):
                return None, (x, y, w, h), 0, True

            score_map = (2.0 * contrast + 0.25 * gray +
                         0.5 * purple_excess)
            score_map[~valid] = -1.0e9
            peak_y, peak_x = np.unravel_index(
                int(np.argmax(score_map)), score_map.shape)

            patch_radius = 2
            patch_x0 = max(0, peak_x - patch_radius)
            patch_y0 = max(0, peak_y - patch_radius)
            patch_x1 = min(w, peak_x + patch_radius + 1)
            patch_y1 = min(h, peak_y + patch_radius + 1)
            patch_valid = valid[patch_y0:patch_y1, patch_x0:patch_x1]
            patch_contrast = contrast[patch_y0:patch_y1,
                                      patch_x0:patch_x1]
            local_ys, local_xs = np.nonzero(patch_valid)
            weights = np.maximum(
                patch_contrast[patch_valid] - contrast_min + 1.0, 0.1)
            weight_sum = float(np.sum(weights))
            center_x = float(np.sum((local_xs + patch_x0) * weights) /
                             weight_sum) + x
            center_y = float(np.sum((local_ys + patch_y0) * weights) /
                             weight_sum) + y

            box_x0 = int(np.min(local_xs) + patch_x0 + x)
            box_y0 = int(np.min(local_ys) + patch_y0 + y)
            box_x1 = int(np.max(local_xs) + patch_x0 + x)
            box_y1 = int(np.max(local_ys) + patch_y0 + y)
            measurement = (
                center_x, center_y, box_x0, box_y0,
                box_x1 - box_x0 + 1, box_y1 - box_y0 + 1,
                int(len(local_xs)),
            )
            return measurement, (x, y, w, h), 1, True

        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
        candidates = []

        for label_id in range(1, count):
            bx, by, bw, bh, area = stats[label_id]
            if area < UV_LOCAL_MIN_AREA or area > UV_LOCAL_MAX_AREA:
                continue
            if bw > UV_LOCAL_MAX_SIZE or bh > UV_LOCAL_MAX_SIZE:
                continue

            component = labels == label_id
            ys, xs = np.nonzero(component)
            if len(xs) == 0:
                continue

            pixel_weights = np.maximum(
                contrast[component] - contrast_min + 1.0, 0.1)
            weight_sum = float(np.sum(pixel_weights))
            center_x = float(np.sum(xs * pixel_weights) / weight_sum) + x
            center_y = float(np.sum(ys * pixel_weights) / weight_sum) + y

            peak_contrast = float(np.max(contrast[component]))
            peak_gray = float(np.max(gray[component]))
            mean_gray = float(np.mean(gray[component]))

            # Brightness and local contrast dominate. Color separation keeps
            # neutral paper noise from winning; compact area adds confidence.
            color_separation = max(
                0.0, float(np.mean(purple_excess[component])))
            score = (2.0 * peak_contrast + peak_gray + 0.5 * mean_gray +
                     float(area) + 0.5 * color_separation)
            outside_distance = distance_outside_roi(
                (center_x, center_y), target_roi)
            score /= 1.0 + LASER_OUTSIDE_SCORE_PENALTY * outside_distance
            if last_laser is not None:
                reacquire_distance = point_dist_sq(
                    (center_x, center_y), last_laser) ** 0.5
                score /= (1.0 + LASER_REACQUIRE_DISTANCE_PENALTY *
                          reacquire_distance)

            candidates.append((
                score, center_x, center_y,
                int(bx + x), int(by + y), int(bw), int(bh), int(area),
            ))

        if not candidates:
            return None, (x, y, w, h), 0, True

        candidates.sort(key=lambda item: item[0], reverse=True)
        best = candidates[0]
        measurement = (best[1], best[2], best[3], best[4],
                       best[5], best[6], best[7])
        return measurement, (x, y, w, h), len(candidates), True
    except Exception as exc:
        if not laser_cv_warned:
            laser_cv_warned = True
            print("[uv] local-contrast detector failed, use blob fallback: %s" % exc)
        return None, (x, y, w, h), 0, False


def detect_laser(img, search_roi, target_roi, last_laser=None, stride=1,
                 tracking=False, paper_corners=None,
                 restrict_to_paper=True):
    if LASER_USE_LOCAL_CONTRAST and HAS_OPENCV:
        measurement, used_roi, count, ok = detect_laser_local_contrast(
            img, search_roi, target_roi, last_laser, tracking, paper_corners,
            restrict_to_paper)
        if ok:
            return measurement, used_roi, count
    return detect_laser_blob(img, search_roi, last_laser, stride)


def make_laser_search_roi(state, target_roi, last_laser, laser_misses,
                          img_w, img_h):
    if (state in (STATE_FINE, STATE_HOLD) and last_laser is not None and
            laser_misses < LASER_RECOVER_EXPAND_AFTER):
        return point_roi(last_laser, LASER_TRACK_ROI_RADIUS, img_w, img_h)
    return expand_roi(target_roi, img_w, img_h, LASER_ACQUIRE_EXPAND,
                      LASER_ACQUIRE_MIN_PAD)


def warm_up_opencv(cam):
    """Move OpenCV/image conversion lazy initialization before control starts."""
    if not HAS_OPENCV:
        return
    start = time.ticks_ms()
    warm_img = cam.read()
    width = min(96, warm_img.width())
    height = min(96, warm_img.height())
    roi = ((warm_img.width() - width) // 2,
           (warm_img.height() - height) // 2,
           width, height)
    detect_laser_local_contrast(warm_img, roi, roi, None, False)
    detect_black_frame_center(warm_img, roi)
    end = time.ticks_ms()
    print("[+] OpenCV warmup: %d ms" % time.ticks_diff(start, end))


def ensure_debug_dir(path):
    try:
        os.makedirs(path, exist_ok=True)
    except TypeError:
        if not os.path.exists(path):
            os.makedirs(path)


class DebugRecorder:
    TRACK_HEADER = (
        "ticks_ms,frame,state,target_x,target_y,laser_x,laser_y,"
        "error_x,error_y,uv_candidates,laser_misses,target_lost,"
        "cap_ms,det_ms,cv_ms,uv_ms,core_ms,show_ms,total_ms,link\n"
    )
    TX_HEADER = (
        "ticks_ms,frame,seq,x,y,flags,mode,write_len,link\n"
    )

    def __init__(self, root_dir):
        self.root_dir = root_dir
        self.frames_dir = os.path.join(root_dir, "frames")
        self.track_path = os.path.join(root_dir, "track.csv")
        self.tx_path = os.path.join(root_dir, "tx.csv")
        self.events_path = os.path.join(root_dir, "events.log")
        self.track_file = None
        self.tx_file = None
        self.events_file = None
        self.row_count = 0
        self.tx_row_count = 0
        self.saved_frame_count = 0
        self.pending_snapshot = False
        self.ready = False

        if not (DEBUG_FILE_LOG or DEBUG_SAVE_FRAMES or
                DEBUG_SAVE_ON_STATE_CHANGE):
            return

        try:
            ensure_debug_dir(root_dir)
            if DEBUG_SAVE_FRAMES or DEBUG_SAVE_ON_STATE_CHANGE:
                ensure_debug_dir(self.frames_dir)
            if DEBUG_FILE_LOG:
                self._rotate_on_start(self.track_path)
                self._rotate_on_start(self.tx_path)
                self._rotate_on_start(self.events_path)
                track_exists = (os.path.exists(self.track_path) and
                                os.path.getsize(self.track_path) > 0)
                tx_exists = (os.path.exists(self.tx_path) and
                             os.path.getsize(self.tx_path) > 0)
                self.track_file = open(self.track_path, "a")
                self.tx_file = open(self.tx_path, "a")
                self.events_file = open(self.events_path, "a")
                if not track_exists:
                    self.track_file.write(self.TRACK_HEADER)
                    self.track_file.flush()
                if not tx_exists:
                    self.tx_file.write(self.TX_HEADER)
                    self.tx_file.flush()
            self.ready = True
            print("[+] debug directory: %s" % root_dir)
        except Exception as debug_error:
            self.close()
            print("[!] debug output disabled: %s" % debug_error)

    def _rotate_on_start(self, path):
        if (DEBUG_ROTATE_ON_START_BYTES <= 0 or
                not os.path.exists(path) or
                os.path.getsize(path) < DEBUG_ROTATE_ON_START_BYTES):
            return
        old_path = path + ".old"
        try:
            if os.path.exists(old_path):
                os.remove(old_path)
            os.rename(path, old_path)
        except Exception as rotate_error:
            print("[!] debug log rotation failed for %s: %s" %
                  (path, rotate_error))

    @staticmethod
    def _point_fields(point):
        if point is None:
            return "", ""
        return "%.3f" % point[0], "%.3f" % point[1]

    def event(self, kind, message):
        if self.events_file is None:
            return
        try:
            clean_message = str(message).replace("\r", " ").replace("\n", " ")
            self.events_file.write("%d [%s] %s\n" %
                                   (time.ticks_ms(), kind, clean_message))
            self.events_file.flush()
        except Exception as event_error:
            print("[!] debug event write failed: %s" % event_error)

    def track(self, frame_index, state_name, target, laser, error,
              uv_candidates, laser_miss_count, target_lost_count,
              timing, link_mode):
        if (self.track_file is None or DEBUG_FILE_LOG_EVERY <= 0 or
                frame_index % DEBUG_FILE_LOG_EVERY != 0):
            return
        try:
            tx, ty = self._point_fields(target)
            lx, ly = self._point_fields(laser)
            ex, ey = self._point_fields(error)
            values = [
                str(time.ticks_ms()), str(frame_index), state_name,
                tx, ty, lx, ly, ex, ey,
                str(uv_candidates), str(laser_miss_count),
                str(target_lost_count),
                "%.2f" % timing[0], "%.2f" % timing[1],
                "%.2f" % timing[2], "%.2f" % timing[3],
                "%.2f" % timing[4], "%.2f" % timing[5],
                "%.2f" % timing[6], link_mode,
            ]
            self.track_file.write(",".join(values) + "\n")
            self.row_count += 1
            if (DEBUG_FILE_FLUSH_EVERY <= 1 or
                    self.row_count % DEBUG_FILE_FLUSH_EVERY == 0):
                self.track_file.flush()
        except Exception as track_error:
            print("[!] debug track write failed: %s" % track_error)

    def tx(self, frame_index, send_tick, seq, x, y, flags, mode,
           write_len, link_mode):
        if self.tx_file is None:
            return
        try:
            if write_len is None:
                write_len = -1
            values = [
                str(send_tick), str(frame_index), str(seq), str(x), str(y),
                str(flags), str(mode), str(write_len), link_mode,
            ]
            self.tx_file.write(",".join(values) + "\n")
            self.tx_row_count += 1
            if (DEBUG_TX_FLUSH_EVERY <= 1 or
                    self.tx_row_count % DEBUG_TX_FLUSH_EVERY == 0):
                self.tx_file.flush()
        except Exception as tx_error:
            print("[!] debug tx write failed: %s" % tx_error)

    def request_state_snapshot(self):
        if DEBUG_SAVE_ON_STATE_CHANGE:
            self.pending_snapshot = True

    def maybe_save_frame(self, img, frame_index):
        periodic = (DEBUG_SAVE_FRAMES and DEBUG_SAVE_FRAME_EVERY > 0 and
                    frame_index % DEBUG_SAVE_FRAME_EVERY == 0)
        if not periodic and not self.pending_snapshot:
            return
        self.pending_snapshot = False
        if not self.ready or DEBUG_MAX_SAVED_FRAMES <= 0:
            return
        try:
            ensure_debug_dir(self.frames_dir)
            slot = self.saved_frame_count % DEBUG_MAX_SAVED_FRAMES
            path = os.path.join(self.frames_dir, "frame_%02d.jpg" % slot)
            img.save(path)
            self.saved_frame_count += 1
            self.event("FRAME", "frame=%d path=%s" % (frame_index, path))
        except Exception as save_error:
            self.event("ERROR", "frame save failed: %s" % save_error)
            print("[!] debug frame save failed: %s" % save_error)

    def close(self):
        for file_obj in (self.track_file, self.tx_file, self.events_file):
            if file_obj is not None:
                try:
                    file_obj.flush()
                    file_obj.close()
                except Exception:
                    pass
        self.track_file = None
        self.tx_file = None
        self.events_file = None


class LiveDebugMirror:
    """Best-effort binary telemetry for the PC-side live debug service."""

    MAGIC = b"MX"
    VERSION = 1
    TYPE_TX = 1
    TYPE_TRACK = 2
    TYPE_HELLO = 3

    def __init__(self, host, port):
        self.remote = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setblocking(False)
        except Exception:
            self.sock.settimeout(0)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except Exception:
            pass
        self.last_hello_ms = 0
        self.last_error_ms = 0
        self.send_hello(0)
        print("[+] PC live debug: %s:%d" % self.remote)

    def _send(self, payload):
        try:
            self.sock.sendto(payload, self.remote)
        except Exception as send_error:
            now = time.ticks_ms()
            if time.ticks_diff(self.last_error_ms, now) > 2000:
                self.last_error_ms = now
                print("[!] PC debug mirror failed: %s" % send_error)

    def send_hello(self, frame_index):
        now = time.ticks_ms()
        payload = pack("<2sBBII", self.MAGIC, self.VERSION,
                       self.TYPE_HELLO, now & 0xFFFFFFFF,
                       frame_index & 0xFFFFFFFF)
        self._send(payload)
        self.last_hello_ms = now

    def service(self, frame_index):
        now = time.ticks_ms()
        if time.ticks_diff(self.last_hello_ms, now) >= 1000:
            self.send_hello(frame_index)

    def tx(self, frame_index, ticks_ms, seq, x, y, flags, mode,
           write_len):
        if write_len is None or write_len < 0:
            write_len = 255
        payload = pack(
            "<2sBBIIHHBBBB", self.MAGIC, self.VERSION, self.TYPE_TX,
            ticks_ms & 0xFFFFFFFF, frame_index & 0xFFFFFFFF,
            int(x) & 0xFFFF, int(y) & 0xFFFF, int(seq) & 0xFF,
            int(flags) & 0xFF, int(mode) & 0xFF,
            min(255, int(write_len)))
        self._send(payload)

    @staticmethod
    def _coord(value):
        if value is None:
            return 32767
        value = int(round(value))
        return max(-32768, min(32766, value))

    @staticmethod
    def _timing(value):
        return max(0, min(65535, int(round(float(value) * 10.0))))

    def track(self, frame_index, state_value, target, laser, error,
              uv_candidates, laser_misses, target_lost, timing):
        self.service(frame_index)
        if (LIVE_DEBUG_TRACK_EVERY <= 0 or
                frame_index % LIVE_DEBUG_TRACK_EVERY != 0):
            return
        tx = self._coord(target[0] if target is not None else None)
        ty = self._coord(target[1] if target is not None else None)
        lx = self._coord(laser[0] if laser is not None else None)
        ly = self._coord(laser[1] if laser is not None else None)
        ex = self._coord(error[0] if error is not None else None)
        ey = self._coord(error[1] if error is not None else None)
        times = [self._timing(value) for value in timing]
        payload = pack(
            "<2sBBIIBhhhhhhHHH7H", self.MAGIC, self.VERSION,
            self.TYPE_TRACK, time.ticks_ms() & 0xFFFFFFFF,
            frame_index & 0xFFFFFFFF, int(state_value) & 0xFF,
            tx, ty, lx, ly, ex, ey,
            min(65535, int(uv_candidates)),
            min(65535, int(laser_misses)),
            min(65535, int(target_lost)),
            times[0], times[1], times[2], times[3], times[4], times[5],
            times[6])
        self._send(payload)

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass


class UdpVisionLink:
    """Expose the UDP gateway through the same write interface as UART."""

    def __init__(self, remote_ip, remote_port, local_port):
        self.remote = (remote_ip, remote_port)
        self.discovery_remote = (remote_ip, remote_port)
        self.rx_buf = bytearray()
        self.last_hello_ms = 0
        self.last_error_ms = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except Exception:
            pass
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except Exception:
            pass
        self.sock.bind(("0.0.0.0", local_port))
        try:
            self.sock.setblocking(False)
        except Exception:
            self.sock.settimeout(0)
        self._send_hello()
        print("[+] UDP link ready: local=0.0.0.0:%d -> %s:%d" %
              (local_port, remote_ip, remote_port))

    def _report_error(self, message, exception):
        now = time.ticks_ms()
        if time.ticks_diff(self.last_error_ms, now) > 2000:
            self.last_error_ms = now
            print("[!] %s: %s" % (message, exception))
            debug_recorder.event("LINK_ERROR", "%s: %s" %
                                 (message, exception))

    def _send_hello(self):
        try:
            self.sock.sendto(b"\xE0MAIX", self.discovery_remote)
            self.last_hello_ms = time.ticks_ms()
        except Exception as udp_error:
            self._report_error("UDP hello failed", udp_error)

    def _service(self):
        now = time.ticks_ms()
        if time.ticks_diff(self.last_hello_ms, now) >= UDP_HELLO_PERIOD_MS:
            self._send_hello()

        for _ in range(4):
            try:
                data, source = self.sock.recvfrom(128)
            except Exception:
                break
            if data.startswith(b"\xE1ESP"):
                discovered = (source[0], ESP32_UDP_PORT)
                if discovered != self.remote:
                    self.remote = discovered
                    print("[+] ESP32-S3 discovered at %s:%d" % self.remote)
                    debug_recorder.event(
                        "LINK", "ESP discovered at %s:%d" % self.remote)
                continue
            if data:
                if len(self.rx_buf) + len(data) > 256:
                    self.rx_buf.clear()
                self.rx_buf.extend(data)

    def available(self):
        self._service()
        return len(self.rx_buf)

    def read(self, n=None):
        self._service()
        if not self.rx_buf:
            return b""
        if n is None or n <= 0 or n > len(self.rx_buf):
            n = len(self.rx_buf)
        data = bytes(self.rx_buf[:n])
        del self.rx_buf[:n]
        return data

    def write(self, data):
        if not data:
            return 0
        self._service()
        now = time.ticks_ms()
        if time.ticks_diff(self.last_hello_ms, now) >= UDP_HELLO_PERIOD_MS:
            self._send_hello()
        try:
            return self.sock.sendto(data, self.remote)
        except Exception as udp_error:
            self._report_error("UDP send failed", udp_error)
            return 0


def wifi_text(value):
    if value is None:
        return ""
    try:
        if isinstance(value, bytes):
            value = value.decode()
    except Exception:
        pass
    return str(value).strip().strip("\x00")


def read_wifi_ssid(wlan):
    try:
        return wifi_text(wlan.get_ssid(False))
    except TypeError:
        try:
            return wifi_text(wlan.get_ssid())
        except Exception:
            return ""
    except Exception:
        return ""


def read_wifi_gateway(wlan):
    try:
        return wifi_text(wlan.get_gateway())
    except Exception:
        return ""


def wifi_is_debug_link(wlan):
    ip = wifi_text(wlan.get_ip()) if wlan.is_connected() else ""
    ssid = read_wifi_ssid(wlan)
    gateway = read_wifi_gateway(wlan)
    print("[i] Wi-Fi current: ssid=%s ip=%s gw=%s" %
          (ssid or "<unknown>", ip or "<none>", gateway or "<none>"))
    ip_ok = bool(ip and ip != "0.0.0.0")
    ssid_ok = (ssid == WIFI_SSID) or (not ssid and ip_ok)
    return ssid_ok and ip_ok


def ensure_wifi_connected():
    if not WIFI_CONNECT_IN_SCRIPT:
        print("[i] Wi-Fi auto connect disabled; use current network settings")
        return True
    if network is None:
        print("[!] maix.network unavailable; connect to %s manually" % WIFI_SSID)
        return False

    try:
        wlan = network.wifi.Wifi()
        if wlan.is_connected():
            if wifi_is_debug_link(wlan):
                print("[+] Wi-Fi already on PC hotspot: ip=%s" %
                      wifi_text(wlan.get_ip()))
                return True
            print("[i] switching Wi-Fi to %s" % WIFI_SSID)
            try:
                wlan.disconnect()
            except Exception:
                pass

        print("[+] connecting Wi-Fi SSID=%s ..." % WIFI_SSID)
        wlan.connect(WIFI_SSID, WIFI_PASSWORD, wait=True,
                     timeout=WIFI_CONNECT_TIMEOUT_S)
        if wlan.is_connected() and wifi_is_debug_link(wlan):
            print("[+] Wi-Fi connected to %s: ip=%s" %
                  (WIFI_SSID, wifi_text(wlan.get_ip())))
            return True
        print("[!] Wi-Fi connect finished, but not on PC hotspot subnet")
    except Exception as wifi_error:
        print("[!] Wi-Fi connect failed: %s" % wifi_error)
    return False


def init_vision_link():
    if LINK_MODE == "udp":
        wifi_ok = ensure_wifi_connected()
        debug_recorder.event("WIFI", "connected=%s ssid=%s" %
                             (wifi_ok, WIFI_SSID))
        try:
            link = UdpVisionLink(ESP32_UDP_IP, ESP32_UDP_PORT, MAIX_UDP_PORT)
            debug_recorder.event(
                "LINK", "udp local=%d remote=%s:%d" %
                (MAIX_UDP_PORT, ESP32_UDP_IP, ESP32_UDP_PORT))
            return link
        except Exception as udp_error:
            print("[!] UDP link init failed: %s" % udp_error)
            debug_recorder.event("LINK_ERROR", "UDP init failed: %s" %
                                 udp_error)
            return None

    if LINK_MODE != "uart":
        print("[!] Unsupported LINK_MODE: %s" % LINK_MODE)
        return None

    if sys.device_id() == "maixcam2":
        for pin, function in (("A21", "UART4_TX"), ("A22", "UART4_RX")):
            err.check_raise(pinmap.set_pin_function(pin, function),
                            "Failed set pin %s to %s" % (pin, function))
    try:
        link = uart.UART(UART_DEVICE, UART_BAUDRATE)
        print("[+] UART link ready: %s @ %d" %
              (UART_DEVICE, UART_BAUDRATE))
        debug_recorder.event("LINK", "uart device=%s baud=%d" %
                             (UART_DEVICE, UART_BAUDRATE))
        return link
    except Exception as uart_error:
        print("[!] UART init failed: %s" % uart_error)
        debug_recorder.event("LINK_ERROR", "UART init failed: %s" %
                             uart_error)
        return None


# ============================================================================
# Initialization
# ============================================================================
debug_recorder = DebugRecorder(DEBUG_DIR)
debug_recorder.event(
    "START", "model=%s link=%s display=%s opencv=%s" %
    (MODEL_PATH, LINK_MODE, DISPLAY, HAS_OPENCV))

print("[+] loading YOLO model: %s" % MODEL_PATH)
detector = nn.YOLO11(model=MODEL_PATH, dual_buff=YOLO_DUAL_BUFF)
CAM_W = detector.input_width()
CAM_H = detector.input_height()
CAM_FMT = detector.input_format()
print("[+] model input: %dx%d %s" % (CAM_W, CAM_H, CAM_FMT))
print("[+] labels: %s" % detector.labels)

cam = camera.Camera(CAM_W, CAM_H, CAM_FMT,
                    fps=CAM_FPS, buff_num=CAM_BUFF_NUM)
disp = display.Display() if DISPLAY else None
if CAM_EXPOSURE_US > 0:
    cam.exposure(CAM_EXPOSURE_US)
if CAM_GAIN >= 0:
    cam.gain(CAM_GAIN)
if CAM_MANUAL_AWB:
    cam.awb_mode(camera.AwbMode.Manual)
    cam.set_wb_gain(CAM_WB_GAIN)
cam.skip_frames(30)
print("[+] camera actual: %dx%d fps=%s" %
      (cam.width(), cam.height(), cam.fps()))
warm_up_opencv(cam)

stm32_link = init_vision_link()
live_debug = None
if LIVE_DEBUG and LINK_MODE == "udp":
    try:
        live_debug = LiveDebugMirror(PC_DEBUG_IP, PC_DEBUG_PORT)
        debug_recorder.event(
            "LINK", "PC debug mirror=%s:%d" %
            (PC_DEBUG_IP, PC_DEBUG_PORT))
    except Exception as live_debug_error:
        print("[!] PC live debug disabled: %s" % live_debug_error)


# ============================================================================
# Main loop
# ============================================================================
seq_cnt = 0
frame_cnt = 0
target_lost_cnt = 0

state = STATE_COARSE
last_yolo_center = None
last_target_roi = None
pending_yolo_center = None
pending_yolo_count = 0
target_offset = None
last_precise_center = None
last_precise_corners = None
last_precise_frame = -LASER_PAPER_CORNERS_MAX_AGE - 1
last_valid_target_center = None
last_valid_target_frame = -1
target_trend_velocity = None

last_laser = None
laser_confirm_cnt = 0
laser_recover_cnt = 0
laser_misses = 0
error_filtered = None

last_send_xy = None
last_fine_command = None
transition_start_xy = None
transition_step = FINE_BLEND_FRAMES

sm_cap = 0.0
sm_det = 0.0
sm_cv = 0.0
sm_uv = 0.0
sm_core = 0.0
sm_show = 0.0
sm_total = 0.0

time.fps_start()
print("[+] entering A4 + purple laser tracker")


def change_state(new_state, reason):
    global state
    if state != new_state:
        old_state = state
        print("[state] %s -> %s: %s" %
              (STATE_NAMES[state], STATE_NAMES[new_state], reason))
        state = new_state
        debug_recorder.event(
            "STATE", "%s -> %s: %s" %
            (STATE_NAMES[old_state], STATE_NAMES[new_state], reason))
        debug_recorder.request_state_snapshot()


while not app.need_exit():
    t0 = time.ticks_ms()
    img = cam.read()
    t1 = time.ticks_ms()

    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)
    t2 = time.ticks_ms()

    association_center = last_yolo_center
    if target_lost_cnt > 0 and last_valid_target_center is not None:
        association_center = predict_target_center(
            last_valid_target_center, target_trend_velocity,
            target_lost_cnt, None, False)
    candidate_center, candidate_roi = pick_target(objs, association_center)
    yolo_center = None
    target_roi = None
    target_measurement_accepted = False
    if candidate_center is not None:
        (yolo_center, target_roi, pending_yolo_center,
         pending_yolo_count, target_measurement_accepted) = \
            gate_target_candidate(
                candidate_center, candidate_roi,
                last_yolo_center, last_target_roi,
                pending_yolo_center, pending_yolo_count)
    else:
        pending_yolo_center = None
        pending_yolo_count = 0
    target_center = None
    laser_measurement = None
    laser_search_roi = None
    laser_blob_count = 0
    cv_ran = False
    cv_ms = 0
    uv_ms = 0

    if target_measurement_accepted and yolo_center is not None:
        reacquired_after_miss = target_lost_cnt > 0
        target_lost_cnt = 0
        last_yolo_center = yolo_center
        last_target_roi = target_roi

        if (HAS_OPENCV and frame_cnt % TARGET_CV_INTERVAL == 0):
            cv_ran = True
            cv_t0 = time.ticks_ms()
            precise_center, precise_corners = detect_black_frame_center(
                img, target_roi)
            cv_t1 = time.ticks_ms()
            cv_ms = time.ticks_diff(cv_t0, cv_t1)
            if precise_center is not None:
                target_offset = update_target_offset(
                    target_offset, precise_center, yolo_center)
                last_precise_center = precise_center
                last_precise_corners = precise_corners
                last_precise_frame = frame_cnt

        if target_offset is None:
            target_center = yolo_center
        else:
            target_center = (yolo_center[0] + target_offset[0],
                             yolo_center[1] + target_offset[1])

        (last_valid_target_center, last_valid_target_frame,
         target_trend_velocity) = update_target_trend(
            last_valid_target_center, last_valid_target_frame,
            target_trend_velocity, yolo_center, frame_cnt)

        if reacquired_after_miss:
            last_fine_command = None
            if state in (STATE_FINE, STATE_HOLD) and last_send_xy is not None:
                transition_start_xy = last_send_xy
                transition_step = 0

        coarse_distance = point_dist_sq(
            target_center, (FRAME_CENTER_X, FRAME_CENTER_Y)) ** 0.5

        should_search_laser = False
        if state in (STATE_FINE, STATE_HOLD):
            should_search_laser = True
        elif (coarse_distance <= LASER_ACQUIRE_TARGET_RADIUS and
              frame_cnt % LASER_ACQUIRE_EVERY == 0):
            should_search_laser = True

        if should_search_laser:
            laser_search_roi = make_laser_search_roi(
                state, target_roi, last_laser, laser_misses,
                img.width(), img.height())
            tracking_gate = (
                state in (STATE_FINE, STATE_HOLD) and
                laser_misses < LASER_RECOVER_EXPAND_AFTER
            )
            stride = (UV_TRACK_STRIDE if tracking_gate else UV_ACQUIRE_STRIDE)
            restrict_to_paper = (
                tracking_gate and last_laser is not None and
                point_inside_roi_margin(
                    last_laser, target_roi, LASER_PAPER_EDGE_RELEASE_PX)
            )
            paper_corners = (
                last_precise_corners
                if frame_cnt - last_precise_frame <=
                LASER_PAPER_CORNERS_MAX_AGE else None
            )
            uv_t0 = time.ticks_ms()
            laser_measurement, laser_search_roi, laser_blob_count = detect_laser(
                img, laser_search_roi, target_roi, last_laser, stride,
                tracking_gate, paper_corners, restrict_to_paper)
            uv_t1 = time.ticks_ms()
            uv_ms = time.ticks_diff(uv_t0, uv_t1)

        # -------------------- Coarse acquisition --------------------
        if state in (STATE_COARSE, STATE_LOCK_PENDING):
            if should_search_laser and laser_measurement is not None:
                measured_point = (laser_measurement[0], laser_measurement[1])
                consistent = (last_laser is None or
                              point_dist_sq(measured_point, last_laser) <=
                              LASER_CONFIRM_MAX_STEP * LASER_CONFIRM_MAX_STEP)
                laser_confirm_cnt = laser_confirm_cnt + 1 if consistent else 1
                last_laser = measured_point

                if laser_confirm_cnt >= LASER_CONFIRM_FRAMES:
                    raw_error = (
                        ERR_SIGN_X * (target_center[0] - last_laser[0]),
                        ERR_SIGN_Y * (target_center[1] - last_laser[1]),
                    )
                    error_filtered = raw_error
                    laser_misses = 0
                    transition_start_xy = last_send_xy
                    transition_step = 0
                    change_state(STATE_FINE, "purple laser confirmed")
                else:
                    change_state(STATE_LOCK_PENDING,
                                 "purple candidate %d/%d" %
                                 (laser_confirm_cnt, LASER_CONFIRM_FRAMES))
            elif should_search_laser:
                laser_confirm_cnt = 0
                last_laser = None
                change_state(STATE_COARSE, "purple candidate lost")

        # -------------------- Fine tracking --------------------
        elif state == STATE_FINE:
            if laser_measurement is not None and not tracking_gate:
                last_laser = (laser_measurement[0], laser_measurement[1])
                laser_recover_cnt = 1
                change_state(
                    STATE_HOLD,
                    "purple relock pending 1/%d" %
                    LASER_RECOVER_CONFIRM_FRAMES)
            elif laser_measurement is not None:
                recovered_after_miss = laser_misses > 0
                last_laser = (laser_measurement[0], laser_measurement[1])
                laser_misses = 0
                if recovered_after_miss:
                    transition_start_xy = last_send_xy
                    transition_step = 0
                raw_error = (
                    ERR_SIGN_X * (target_center[0] - last_laser[0]),
                    ERR_SIGN_Y * (target_center[1] - last_laser[1]),
                )
                error_filtered = update_error_filter(error_filtered, raw_error)
            else:
                laser_misses += 1
                if laser_misses >= LASER_HOLD_ENTER_FRAMES:
                    laser_recover_cnt = 0
                    change_state(STATE_HOLD,
                                 "purple missing %d frames" % laser_misses)

        # -------------------- Hold and recovery --------------------
        elif state == STATE_HOLD:
            if laser_measurement is not None:
                measured_point = (laser_measurement[0], laser_measurement[1])
                consistent = (last_laser is None or
                              point_dist_sq(measured_point, last_laser) <=
                              LASER_CONFIRM_MAX_STEP * LASER_CONFIRM_MAX_STEP)
                laser_recover_cnt = laser_recover_cnt + 1 if consistent else 1
                last_laser = measured_point

                if laser_recover_cnt >= LASER_RECOVER_CONFIRM_FRAMES:
                    raw_error = (
                        ERR_SIGN_X * (target_center[0] - last_laser[0]),
                        ERR_SIGN_Y * (target_center[1] - last_laser[1]),
                    )
                    error_filtered = raw_error
                    laser_misses = 0
                    transition_start_xy = last_send_xy
                    transition_step = 0
                    change_state(STATE_FINE, "purple laser recovered")
            else:
                laser_recover_cnt = 0
                laser_misses += 1
                if laser_misses >= LASER_FALLBACK_FRAMES:
                    laser_confirm_cnt = 0
                    last_laser = None
                    last_fine_command = None
                    error_filtered = None
                    transition_step = FINE_BLEND_FRAMES
                    change_state(STATE_COARSE, "purple timeout, coarse fallback")

        # -------------------- Build and send command --------------------
        if (state == STATE_FINE and error_filtered is not None and
                laser_measurement is not None):
            fine_command = (FRAME_CENTER_X + error_filtered[0],
                            FRAME_CENTER_Y + error_filtered[1])
            command = blend_command(transition_start_xy, fine_command,
                                    transition_step, FINE_BLEND_FRAMES)
            if transition_step < FINE_BLEND_FRAMES:
                transition_step += 1
            last_fine_command = command
            send_mode = MODE_FINE
        else:
            # No confirmed laser means active A4 tracking, never a HOLD stop.
            command = make_laser_recovery_command(
                target_center, last_fine_command, laser_misses)
            send_mode = MODE_COARSE

        seq_cnt = send_target(stm32_link, seq_cnt,
                              command[0], command[1], False, send_mode,
                              frame_cnt)
        last_send_xy = command

    else:
        target_lost_cnt += 1
        if target_lost_cnt == 1:
            last_fine_command = None
        predicted_target = None
        if target_lost_cnt <= TARGET_TREND_COAST_FRAMES:
            predicted_target = predict_target_center(
                last_valid_target_center, target_trend_velocity,
                target_lost_cnt, target_offset)

        if predicted_target is not None:
            predicted_command = make_coarse_command(predicted_target)
            seq_cnt = send_target(stm32_link, seq_cnt,
                                  predicted_command[0], predicted_command[1],
                                  False, MODE_COARSE, frame_cnt)
            last_send_xy = predicted_command
        elif (target_lost_cnt < TARGET_LOST_CONFIRM and
              last_send_xy is not None):
            seq_cnt = send_target(stm32_link, seq_cnt,
                                  last_send_xy[0], last_send_xy[1],
                                  False, MODE_COARSE, frame_cnt)
        else:
            seq_cnt = send_target(stm32_link, seq_cnt, 0, 0, True,
                                  MODE_COARSE, frame_cnt)
            last_yolo_center = None
            last_target_roi = None
            pending_yolo_center = None
            pending_yolo_count = 0
            target_offset = None
            last_precise_center = None
            last_precise_corners = None
            last_precise_frame = -LASER_PAPER_CORNERS_MAX_AGE - 1
            last_valid_target_center = None
            last_valid_target_frame = -1
            target_trend_velocity = None
            last_laser = None
            laser_confirm_cnt = 0
            laser_recover_cnt = 0
            laser_misses = 0
            error_filtered = None
            last_send_xy = None
            last_fine_command = None
            transition_step = FINE_BLEND_FRAMES
            change_state(STATE_COARSE, "A4 target lost")

    t3 = time.ticks_ms()

    if DISPLAY:
        if DRAW_BOX:
            for obj in objs:
                img.draw_rect(obj.x, obj.y, obj.w, obj.h,
                              color=COLOR_BOX, thickness=2)

        if target_center is not None:
            draw_cross(img, target_center[0], target_center[1],
                       COLOR_TARGET, size=10, thickness=2)

        if laser_search_roi is not None:
            img.draw_rect(laser_search_roi[0], laser_search_roi[1],
                          laser_search_roi[2], laser_search_roi[3],
                          color=COLOR_SEARCH, thickness=1)

        if last_laser is not None:
            img.draw_circle(int(last_laser[0]), int(last_laser[1]), 7,
                            color=COLOR_LASER, thickness=2)
            draw_cross(img, last_laser[0], last_laser[1],
                       COLOR_LASER, size=5, thickness=1)

        if target_center is not None and last_laser is not None:
            img.draw_line(int(target_center[0]), int(target_center[1]),
                          int(last_laser[0]), int(last_laser[1]),
                          color=COLOR_ERROR, thickness=2)

        if SHOW_FPS:
            img.draw_string(8, 8, "FPS:%.1f" % time.fps(),
                            color=COLOR_TEXT, scale=1.0)

        if DRAW_DEBUG:
            error_text = "--"
            if error_filtered is not None:
                error_text = "%d,%d" % (int(error_filtered[0]),
                                         int(error_filtered[1]))
            img.draw_string(8, 27,
                            "%s err:%s uv:%d" %
                            (STATE_NAMES[state], error_text, laser_blob_count),
                            color=COLOR_TEXT, scale=1.0)
            if SHOW_TIMING:
                img.draw_string(
                    8, 46,
                    "cap:%.1f det:%.1f cv:%.1f uv:%.1f" %
                    (sm_cap, sm_det, sm_cv, sm_uv),
                    color=COLOR_ERROR, scale=1.0)
                img.draw_string(8, 65, "core:%.1f show:%.1f total:%.1f" %
                                (sm_core, sm_show, sm_total),
                                color=COLOR_ERROR, scale=1.0)

        show_t0 = time.ticks_ms()
        disp.show(img)
        show_t1 = time.ticks_ms()
        show_ms = time.ticks_diff(show_t0, show_t1)
    else:
        show_ms = 0

    debug_recorder.maybe_save_frame(img, frame_cnt)

    t4 = time.ticks_ms()
    sm_cap = smooth_ms(sm_cap, time.ticks_diff(t0, t1))
    sm_det = smooth_ms(sm_det, time.ticks_diff(t1, t2))
    if cv_ran:
        sm_cv = smooth_ms(sm_cv, cv_ms)
    if laser_search_roi is not None:
        sm_uv = smooth_ms(sm_uv, uv_ms)
    sm_core = smooth_ms(sm_core, time.ticks_diff(t0, t3))
    sm_show = smooth_ms(sm_show, show_ms)
    sm_total = smooth_ms(sm_total, time.ticks_diff(t0, t4))

    debug_recorder.track(
        frame_cnt, STATE_NAMES[state], target_center, last_laser,
        error_filtered, laser_blob_count, laser_misses, target_lost_cnt,
        (sm_cap, sm_det, sm_cv, sm_uv, sm_core, sm_show, sm_total),
        LINK_MODE)
    if live_debug is not None:
        live_debug.track(
            frame_cnt, state, target_center, last_laser, error_filtered,
            laser_blob_count, laser_misses, target_lost_cnt,
            (sm_cap, sm_det, sm_cv, sm_uv, sm_core, sm_show, sm_total))

    if DRAW_DEBUG and frame_cnt % DEBUG_PRINT_EVERY == 0:
        print("[track] state=%s target=%s laser=%s err=%s "
              "cap=%.1f det=%.1f cv=%.1f uv=%.1f "
              "core=%.1f show=%.1f total=%.1f" %
              (STATE_NAMES[state], target_center, last_laser, error_filtered,
               sm_cap, sm_det, sm_cv, sm_uv,
               sm_core, sm_show, sm_total))

    frame_cnt += 1

debug_recorder.event("STOP", "normal exit frame=%d" % frame_cnt)
debug_recorder.close()
if live_debug is not None:
    live_debug.close()
print("[+] exited")
