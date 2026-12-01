# -*- coding: utf-8 -*-
"""
MaixCAM2 A4 center + purple laser two-stage tracker (UART lite).

Control strategy:
  1. COARSE: YOLO black-frame center points the gimbal roughly at the A4.
  2. LOCK_PENDING: confirm the purple spot for several consecutive samples.
  3. FINE: send image_center + (A4_center - laser_center).
  4. HOLD: hold briefly after laser loss, then fall back to COARSE.
  5. A4 short miss: extrapolate recent target motion with decaying velocity.

Communication is direct UART4 only:
  - MaixCAM2 -> STM32: 9-byte 0xAA target packet.
  - STM32 -> MaixCAM2: 7-byte 0xC0 mode packet.

This lite version intentionally has no Wi-Fi/UDP, file logging, frame saving or
per-frame timing statistics. FLAGS bit0 remains target-lost; bits1..2 retain
FINE/HOLD/COARSE control modes required by the STM32 visual servo.
"""

from maix import app, camera, display, err, image, nn, pinmap, sys, time, uart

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
DRAW_BOX = True
DRAW_OVERLAY = True

CAM_FPS = 120
CAM_BUFF_NUM = 1

# Color thresholds are more repeatable with fixed exposure/white balance.
# Leave these disabled for the first test, observe a stable scene, then record
# suitable values and enable them. WB order is [R, Gr, Gb, B].
CAM_EXPOSURE_US = 0             # 0 keeps auto exposure; e.g. 1000 = manual.
CAM_GAIN = -1                   # <0 keeps current/auto gain.
CAM_MANUAL_AWB = False
CAM_WB_GAIN = [0.0682, 0.0, 0.0, 0.04897]  # MaixCAM2 official starting point.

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
UV_LOCAL_PURPLE_EXCESS_MIN = 8   # min(R, B) - G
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
LASER_TRACK_MAX_STEP = 18

# Laser search schedule.
LASER_ACQUIRE_EVERY = 2
LASER_ACQUIRE_TARGET_RADIUS = 180
LASER_ACQUIRE_EXPAND = 0.20     # Prefer the A4 area, reject scene interference.
LASER_ACQUIRE_MIN_PAD = 20
LASER_TRACK_ROI_RADIUS = 32
LASER_RECOVER_EXPAND_AFTER = 2
LASER_CONFIRM_FRAMES = 3
LASER_HOLD_ENTER_FRAMES = 3
LASER_RECOVER_CONFIRM_FRAMES = 1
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

STM32_MODE_SEARCH = 0
STM32_MODE_CENTER = 1
STM32_MODE_CIRCLE6 = 2
STM32_MODE_NAMES = {
    STM32_MODE_SEARCH: "SEARCH",
    STM32_MODE_CENTER: "CENTER",
    STM32_MODE_CIRCLE6: "CIRCLE6",
}


def send_target(ser, seq_ref, cx, cy, lost, mode=MODE_FINE):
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
    packet = bytes((0xAA, x_h, x_l, y_h, y_l,
                    seq, flags, checksum, 0x55))
    ser.write(packet)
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


def update_target_trend(last_center, last_frame, velocity,
                        new_center, new_frame):
    """Estimate A4 image velocity in pixels per processed frame."""
    if last_center is None or last_frame < 0:
        return new_center, new_frame, (0.0, 0.0)

    frame_gap = max(1, new_frame - last_frame)
    raw_vx = (new_center[0] - last_center[0]) / frame_gap
    raw_vy = (new_center[1] - last_center[1]) / frame_gap
    raw_vx = max(-TARGET_TREND_MAX_STEP_X,
                 min(TARGET_TREND_MAX_STEP_X, raw_vx))
    raw_vy = max(-TARGET_TREND_MAX_STEP_Y,
                 min(TARGET_TREND_MAX_STEP_Y, raw_vy))

    if velocity is None:
        filtered = (raw_vx, raw_vy)
    else:
        gain = TARGET_TREND_FILTER_GAIN
        filtered = (velocity[0] + gain * (raw_vx - velocity[0]),
                    velocity[1] + gain * (raw_vy - velocity[1]))
    return new_center, new_frame, filtered


def predict_target_center(last_center, velocity, missing_frames):
    """Predict A4 center with a decaying finite-horizon velocity model."""
    if last_center is None:
        return None
    if velocity is None:
        velocity = (0.0, 0.0)

    horizon = min(missing_frames, len(TARGET_TREND_DECAY))
    travel_gain = 0.0
    for index in range(horizon):
        travel_gain += TARGET_TREND_DECAY[index]

    predicted = (last_center[0] + velocity[0] * travel_gain,
                 last_center[1] + velocity[1] * travel_gain)
    return clamp_center_command(
        predicted, COARSE_COMMAND_MAX_X, COARSE_COMMAND_MAX_Y)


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


def detect_laser_local_contrast(img, search_roi, target_roi,
                                last_laser=None, tracking=False):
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

            outside = distance_outside_roi((center_x, center_y), target_roi)
            if outside <= 0.0:
                score *= 1.5
            else:
                score /= 1.0 + 0.10 * outside

            if last_laser is not None:
                distance = point_dist_sq(
                    (center_x, center_y), last_laser) ** 0.5
                if tracking and distance > LASER_TRACK_MAX_STEP:
                    continue
                score /= 1.0 + 0.02 * distance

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
                 tracking=False):
    if LASER_USE_LOCAL_CONTRAST and HAS_OPENCV:
        measurement, used_roi, count, ok = detect_laser_local_contrast(
            img, search_roi, target_roi, last_laser, tracking)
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


cmd_rx_buf = bytearray()
current_stm32_mode = STM32_MODE_CENTER
last_stm32_param = 0


def init_uart_link():
    """Initialize direct MaixCAM2 UART4 connection to STM32."""
    if sys.device_id() == "maixcam2":
        for pin, function in (("A21", "UART4_TX"), ("A22", "UART4_RX")):
            err.check_raise(pinmap.set_pin_function(pin, function),
                            "Failed set pin %s to %s" % (pin, function))
    try:
        link = uart.UART(UART_DEVICE, UART_BAUDRATE)
        print("[+] UART ready: %s @ %d" % (UART_DEVICE, UART_BAUDRATE))
        return link
    except Exception as uart_error:
        print("[!] UART init failed: %s" % uart_error)
        return None


def poll_stm32_command(ser):
    """Parse STM32 7-byte 0xC0 mode commands without blocking the frame loop."""
    global current_stm32_mode, last_stm32_param

    if ser is None:
        return
    try:
        count = ser.available()
        if not count or count <= 0:
            return
        data = ser.read(count)
    except Exception:
        return

    if not data:
        return
    if isinstance(data, int):
        data = bytes((data,))
    cmd_rx_buf.extend(data)

    while len(cmd_rx_buf) >= 7:
        if cmd_rx_buf[0] != 0xC0:
            del cmd_rx_buf[0]
            continue
        if cmd_rx_buf[6] != 0x55:
            del cmd_rx_buf[0]
            continue

        mode = cmd_rx_buf[1]
        seq = cmd_rx_buf[2]
        param_h = cmd_rx_buf[3]
        param_l = cmd_rx_buf[4]
        checksum = mode ^ seq ^ param_h ^ param_l
        if checksum != cmd_rx_buf[5]:
            del cmd_rx_buf[0]
            continue

        del cmd_rx_buf[:7]
        if mode not in STM32_MODE_NAMES:
            continue

        last_stm32_param = (param_h << 8) | param_l
        if mode != current_stm32_mode:
            current_stm32_mode = mode
            print("[UART RX] mode=%s param=%d" %
                  (STM32_MODE_NAMES[mode], last_stm32_param))

# ============================================================================
# Initialization
# ============================================================================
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

stm32_link = init_uart_link()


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
last_valid_target_center = None
last_valid_target_frame = -1
target_trend_velocity = None

last_laser = None
laser_confirm_cnt = 0
laser_recover_cnt = 0
laser_misses = 0
error_filtered = None

last_send_xy = None
transition_start_xy = None
transition_step = FINE_BLEND_FRAMES

time.fps_start()
print("[+] entering A4 + purple laser tracker")


def change_state(new_state, reason):
    global state
    if state != new_state:
        print("[state] %s -> %s: %s" %
              (STATE_NAMES[state], STATE_NAMES[new_state], reason))
        state = new_state


while not app.need_exit():
    img = cam.read()
    poll_stm32_command(stm32_link)

    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)

    candidate_center, candidate_roi = pick_target(objs, last_yolo_center)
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

    if yolo_center is not None:
        reacquired_after_miss = target_lost_cnt > 0
        target_lost_cnt = 0
        if target_measurement_accepted:
            last_yolo_center = yolo_center
            last_target_roi = target_roi

        if (target_measurement_accepted and HAS_OPENCV and
                frame_cnt % TARGET_CV_INTERVAL == 0):
            precise_center, _ = detect_black_frame_center(img, target_roi)
            if precise_center is not None:
                target_offset = update_target_offset(
                    target_offset, precise_center, yolo_center)

        if target_offset is None:
            target_center = yolo_center
        else:
            target_center = (yolo_center[0] + target_offset[0],
                             yolo_center[1] + target_offset[1])

        if target_measurement_accepted:
            (last_valid_target_center, last_valid_target_frame,
             target_trend_velocity) = update_target_trend(
                last_valid_target_center, last_valid_target_frame,
                target_trend_velocity, target_center, frame_cnt)

        if (reacquired_after_miss and state in (STATE_FINE, STATE_HOLD) and
                last_send_xy is not None):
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
            stride = (UV_TRACK_STRIDE if state in (STATE_FINE, STATE_HOLD)
                      else UV_ACQUIRE_STRIDE)
            laser_measurement, laser_search_roi, _ = detect_laser(
                img, laser_search_roi, target_roi, last_laser, stride,
                state in (STATE_FINE, STATE_HOLD))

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
            if laser_measurement is not None:
                last_laser = (laser_measurement[0], laser_measurement[1])
                laser_misses = 0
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
            send_mode = MODE_FINE
        elif state == STATE_FINE and last_send_xy is not None:
            # Tolerate one or two missed laser frames without a velocity notch.
            command = last_send_xy
            send_mode = MODE_FINE
        elif state in (STATE_FINE, STATE_HOLD) and last_send_xy is not None:
            command = last_send_xy
            send_mode = MODE_HOLD
        else:
            command = clamp_center_command(
                target_center, COARSE_COMMAND_MAX_X, COARSE_COMMAND_MAX_Y)
            send_mode = MODE_COARSE

        seq_cnt = send_target(stm32_link, seq_cnt,
                              command[0], command[1], False, send_mode)
        last_send_xy = command

    else:
        target_lost_cnt += 1
        predicted_target = None
        if target_lost_cnt <= TARGET_TREND_COAST_FRAMES:
            predicted_target = predict_target_center(
                last_valid_target_center, target_trend_velocity,
                target_lost_cnt)

        if predicted_target is not None:
            seq_cnt = send_target(stm32_link, seq_cnt,
                                  predicted_target[0], predicted_target[1],
                                  False, MODE_COARSE)
            last_send_xy = predicted_target
        elif (target_lost_cnt < TARGET_LOST_CONFIRM and
              last_send_xy is not None):
            seq_cnt = send_target(stm32_link, seq_cnt,
                                  last_send_xy[0], last_send_xy[1],
                                  False, MODE_HOLD)
        else:
            seq_cnt = send_target(stm32_link, seq_cnt, 0, 0, True,
                                  MODE_COARSE)
            last_yolo_center = None
            last_target_roi = None
            pending_yolo_center = None
            pending_yolo_count = 0
            target_offset = None
            last_valid_target_center = None
            last_valid_target_frame = -1
            target_trend_velocity = None
            last_laser = None
            laser_confirm_cnt = 0
            laser_recover_cnt = 0
            laser_misses = 0
            error_filtered = None
            last_send_xy = None
            transition_step = FINE_BLEND_FRAMES
            change_state(STATE_COARSE, "A4 target lost")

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

        if DRAW_OVERLAY:
            img.draw_string(
                8, 8, "%s %s FPS:%.1f" %
                (STATE_NAMES[state], STM32_MODE_NAMES[current_stm32_mode],
                 time.fps()),
                color=COLOR_TEXT, scale=1.0)
            if error_filtered is not None:
                img.draw_string(
                    8, 27, "err:%d,%d" %
                    (int(error_filtered[0]), int(error_filtered[1])),
                    color=COLOR_ERROR, scale=1.0)

        disp.show(img)

    frame_cnt += 1

print("[+] exited")
