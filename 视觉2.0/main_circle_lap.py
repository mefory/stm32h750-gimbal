# -*- coding: utf-8 -*-
"""
MaixCAM2 A4 perspective-circle tracker with one vehicle-lap synchronization.

Control strategy:
  1. COARSE: YOLO black-frame center points the gimbal roughly at the A4.
  2. LOCK_PENDING: confirm the purple spot for several consecutive samples.
  3. FINE: close the purple-laser loop around the current desired circle point.
  4. HOLD: after a short laser miss, follow the A4 center while reacquiring.
  5. A4 short miss: extrapolate recent target motion with decaying velocity.

The first 0xBB trace packet arms STM32 lap detection. STM32 then reports an
8-byte 0xC1 frame; four confirmed approximately 90-degree turns anchor circle
phase to 25/50/75/100 percent without discontinuously jumping the laser target.
"""

from struct import pack
import math
import os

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
SHOW_FPS = True
LOG_STATE = False

# Packaged-app debug output. Files are created beside this main.py, normally:
# /maixapp/apps/<app_id>/debug/
APP_DIR = (os.path.dirname(os.path.abspath(__file__))
           if "__file__" in globals() else os.getcwd())
DEBUG_DIR = os.path.join(APP_DIR, "debug_circle")
DEBUG_FILE_LOG = True
DEBUG_FILE_LOG_EVERY = 1        # Record every camera frame for deadzone analysis.
DEBUG_FILE_FLUSH_EVERY = 30     # Flush about once per second at 30 FPS.
DEBUG_TX_FLUSH_EVERY = 30
DEBUG_ROTATE_ON_START_BYTES = 4 * 1024 * 1024
DEBUG_LINK_MODE = "uart"

CAM_FPS = 120
CAM_BUFF_NUM = 1

# Color thresholds are more repeatable with fixed exposure/white balance.
# Leave these disabled for the first test, observe a stable scene, then record
# suitable values and enable them. WB order is [R, Gr, Gb, B].
CAM_EXPOSURE_US = 0             # 0 keeps auto exposure; e.g. 1000 = manual.
CAM_GAIN = -1                   # <0 keeps current/auto gain.
CAM_MANUAL_AWB = False
CAM_WB_GAIN = [0.0682, 0.0, 0.0, 0.04897]  # MaixCAM2 official starting point.

# MaixCAM2 A21(TX)/A22(RX) connects directly to STM32 UART4.
UART_BAUDRATE = 460800
UART_DEVICE = "/dev/ttyS4" if sys.device_id() == "maixcam2" else "/dev/ttyS0"
UART_RETRY_MS = 1000
UART_MAX_CONSECUTIVE_ERRORS = 3
UART_RX_BUFFER_MAX = 128

FRAME_CENTER_X = 320
FRAME_CENTER_Y = 240

# A4 black-frame inner dimensions and one-lap circle pacing.
INNER_SHORT_CM = 17.4
INNER_LONG_CM = 26.1
CIRCLE_RADIUS_CM = 6.0
CIRCLE_ID = 2
CIRCLE_DEFAULT_DURATION_MS = 20000
CIRCLE_LEAD_IN_MS = 800
CIRCLE_CLOCKWISE = True
CIRCLE_WAYPOINT_COUNT = 360
CIRCLE_CORNER_FILTER_GAIN = 0.45
CIRCLE_ERROR_SLOW_START_PX = 14.0
CIRCLE_ERROR_PAUSE_PX = 42.0
CIRCLE_MIN_SPEED_FACTOR = 0.12
CIRCLE_ANCHOR_APPROACH_PHASE = 0.045
CIRCLE_ANCHOR_CREEP_FACTOR = 0.18
CIRCLE_ANCHOR_CORRECTION_RATE = 0.10
CIRCLE_ANCHOR_TIMEOUT_FACTOR = 0.45
CIRCLE_ANCHOR_TIMEOUT_MIN_MS = 3500
LAP_TELEMETRY_TIMEOUT_MS = 500

# Quantized A4 linear occupancy carried in FLAGS bit3..7. Code 0 means the
# current packet has no usable scale; codes 1..31 cover the useful YOLO range.
A4_SCALE_ENCODE_MIN = 0.04
A4_SCALE_ENCODE_MAX = 0.65
A4_SCALE_CODE_MAX = 31

# If an axis moves away from the target in FINE state, change its sign to -1.
ERR_SIGN_X = 1
ERR_SIGN_Y = 1

# Target detection and precise black-frame center. During a short YOLO miss,
# extrapolate the recent A4 image motion instead of immediately stopping.
TARGET_LOST_CONFIRM = 12
TARGET_TREND_COAST_FRAMES = 8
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
TARGET_CV_PHASE = 1             # Stagger black-frame CV from even-frame laser search.
TARGET_CV_MAX_DISTANCE = 150    # Far targets only need low-cost YOLO coarse tracking.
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
UV_TRACK_DISTANCE_PENALTY = 0.08
LASER_TRACK_MAX_STEP = 18

# Keep a dead band around the A4 black frame. The paper interior and the area
# clearly outside the frame remain searchable, but the frame/hanger itself can
# never become a laser candidate while the real spot crosses the border.
LASER_PAPER_INSET_X = 0.10
LASER_PAPER_INSET_Y = 0.18
LASER_FRAME_OUTSET_X = 0.20
LASER_FRAME_OUTSET_Y = 0.40
LASER_PAPER_FALLBACK_INSET_X = 0.12
LASER_PAPER_FALLBACK_INSET_Y = 0.24
LASER_FRAME_FALLBACK_OUTSET_X = 0.08
LASER_FRAME_FALLBACK_OUTSET_Y = 0.16
LASER_PAPER_CORNERS_MAX_AGE = TARGET_CV_INTERVAL * 3
LASER_OUTSIDE_SCORE_PENALTY = 0.012
LASER_REACQUIRE_DISTANCE_PENALTY = 0.025

# Laser search schedule. Acquisition is deliberately wider than the paper so
# normal CV stays close to the black frame. After several misses, temporarily
# expand the ROI so an initially off-paper spot can still be pulled back.
LASER_ACQUIRE_EVERY = 2
LASER_ACQUIRE_TARGET_RADIUS = 180
LASER_ACQUIRE_EXPAND = 0.12
LASER_ACQUIRE_MIN_PAD = 12
LASER_ACQUIRE_WIDE_AFTER = 6
LASER_ACQUIRE_WIDE_PERIOD = 4
LASER_ACQUIRE_WIDE_EXPAND = 0.45
LASER_ACQUIRE_WIDE_MIN_PAD = 50
LASER_TRACK_ROI_RADIUS = 42
LASER_RECOVER_EXPAND_AFTER = 1
LASER_CONFIRM_FRAMES = 3
LASER_HOLD_ENTER_FRAMES = 3
LASER_RECOVER_CONFIRM_FRAMES = 2
LASER_CONFIRM_MAX_STEP = 18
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

COLOR_TARGET = image.COLOR_YELLOW
COLOR_SEARCH = image.COLOR_BLUE
COLOR_ERROR = image.COLOR_GREEN
COLOR_TEXT = image.COLOR_WHITE
COLOR_LASER = image.Color.from_rgb(180, 40, 255)
COLOR_CIRCLE = image.COLOR_RED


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
MODE_COARSE = 2

STM32_MODE_SEARCH = 0
STM32_MODE_CENTER = 1
STM32_MODE_CIRCLE6 = 2
STM32_MODE_NAMES = {
    STM32_MODE_SEARCH: "SEARCH",
    STM32_MODE_CENTER: "CENTER",
    STM32_MODE_CIRCLE6: "CIRCLE6",
}

uart_link_failed = False
uart_tx_error_count = 0
uart_rx_error_count = 0

current_stm32_mode = STM32_MODE_CENTER
circle_duration_ms = CIRCLE_DEFAULT_DURATION_MS
stm32_rx_buf = bytearray()
lap_telemetry = {
    "seq": 0,
    "turns": 0,
    "flags": 0,
    "progress_deg": 0.0,
    "last_rx_ms": None,
}


def send_target(ser, seq_ref, cx, cy, lost, mode=MODE_FINE,
                frame_index=-1, scale_code=0):
    global uart_link_failed, uart_tx_error_count

    if ser is None:
        return seq_ref

    scale_code = max(0, min(A4_SCALE_CODE_MAX, int(scale_code)))
    flags = (0x01 if lost else
             (((mode & 0x03) << 1) | ((scale_code & 0x1F) << 3)))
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
    try:
        written = ser.write(packet)
        if written is not None and written != len(packet):
            raise RuntimeError("UART short write: %s/9" % written)
        debug_recorder.tx(frame_index, send_tick, seq, x_val, y_val,
                          flags, mode, written, DEBUG_LINK_MODE, scale_code)
        uart_tx_error_count = 0
    except Exception as send_error:
        uart_tx_error_count += 1
        debug_recorder.event(
            "LINK_ERROR", "frame=%d seq=%d UART tx failed: %s" %
            (frame_index, seq, send_error))
        if uart_tx_error_count >= UART_MAX_CONSECUTIVE_ERRORS:
            uart_link_failed = True
        return seq_ref
    return (seq_ref + 1) & 0xFFFF


def send_circle_waypoint(ser, waypoint_idx, cx, cy, frame_index=-1):
    global uart_link_failed, uart_tx_error_count

    if ser is None:
        return False
    x_val = int(max(0, min(65535, cx))) & 0xFFFF
    y_val = int(max(0, min(65535, cy))) & 0xFFFF
    waypoint_idx = max(0, min(CIRCLE_WAYPOINT_COUNT, int(waypoint_idx)))
    w_h, w_l = (waypoint_idx >> 8) & 0xFF, waypoint_idx & 0xFF
    x_h, x_l = (x_val >> 8) & 0xFF, x_val & 0xFF
    y_h, y_l = (y_val >> 8) & 0xFF, y_val & 0xFF
    checksum = CIRCLE_ID ^ w_h ^ w_l ^ x_h ^ x_l ^ y_h ^ y_l
    packet = pack("<10B", 0xBB, CIRCLE_ID, w_h, w_l,
                  x_h, x_l, y_h, y_l, checksum, 0x55)
    send_tick = time.ticks_ms()
    try:
        written = ser.write(packet)
        if written is not None and written != len(packet):
            raise RuntimeError("UART short write: %s/10" % written)
        debug_recorder.tx(frame_index, send_tick, waypoint_idx & 0xFF,
                          x_val, y_val, 0, MODE_FINE, written,
                          DEBUG_LINK_MODE, 0, "BB")
        uart_tx_error_count = 0
        return True
    except Exception as send_error:
        uart_tx_error_count += 1
        debug_recorder.event(
            "LINK_ERROR", "frame=%d wp=%d UART tx failed: %s" %
            (frame_index, waypoint_idx, send_error))
        if uart_tx_error_count >= UART_MAX_CONSECUTIVE_ERRORS:
            uart_link_failed = True
        return False


def poll_stm32_frames(ser):
    global current_stm32_mode, circle_duration_ms
    global uart_link_failed, uart_rx_error_count

    if ser is None:
        return
    try:
        count = ser.available()
        if not count or count <= 0:
            uart_rx_error_count = 0
            return
        data = ser.read(min(count, UART_RX_BUFFER_MAX))
        uart_rx_error_count = 0
    except Exception as receive_error:
        uart_rx_error_count += 1
        if uart_rx_error_count >= UART_MAX_CONSECUTIVE_ERRORS:
            uart_link_failed = True
        return

    if not data:
        return
    if isinstance(data, int):
        data = bytes((data,))
    stm32_rx_buf.extend(data)
    if len(stm32_rx_buf) > UART_RX_BUFFER_MAX:
        del stm32_rx_buf[:-UART_RX_BUFFER_MAX]

    while stm32_rx_buf:
        header = stm32_rx_buf[0]
        if header == 0xC0:
            frame_len = 7
        elif header == 0xC1:
            frame_len = 8
        else:
            del stm32_rx_buf[0]
            continue
        if len(stm32_rx_buf) < frame_len:
            return
        if stm32_rx_buf[frame_len - 1] != 0x55:
            del stm32_rx_buf[0]
            continue

        frame = stm32_rx_buf[:frame_len]
        if header == 0xC0:
            checksum = frame[1] ^ frame[2] ^ frame[3] ^ frame[4]
            if checksum != frame[5]:
                del stm32_rx_buf[0]
                continue
            mode = frame[1]
            if mode in STM32_MODE_NAMES:
                old_mode = current_stm32_mode
                current_stm32_mode = mode
                param = (frame[3] << 8) | frame[4]
                if mode == STM32_MODE_CIRCLE6 and param > 0:
                    circle_duration_ms = param * 100
                if mode != old_mode:
                    lap_telemetry["turns"] = 0
                    lap_telemetry["flags"] = 0
                    lap_telemetry["progress_deg"] = 0.0
                    lap_telemetry["last_rx_ms"] = None
                    debug_recorder.event(
                        "MODE", "%s duration=%dms" %
                        (STM32_MODE_NAMES[mode], circle_duration_ms))
        else:
            checksum = frame[1] ^ frame[2] ^ frame[3] ^ frame[4] ^ frame[5]
            if checksum != frame[6]:
                del stm32_rx_buf[0]
                continue
            previous_turns = lap_telemetry["turns"]
            lap_telemetry["seq"] = frame[1]
            lap_telemetry["turns"] = min(4, frame[2])
            lap_telemetry["flags"] = frame[3]
            lap_telemetry["progress_deg"] = ((frame[4] << 8) | frame[5]) / 10.0
            lap_telemetry["last_rx_ms"] = time.ticks_ms()
            if lap_telemetry["turns"] != previous_turns:
                debug_recorder.event(
                    "LAP_ANCHOR", "turn=%d progress=%.1f flags=0x%02X" %
                    (lap_telemetry["turns"],
                     lap_telemetry["progress_deg"], frame[3]))
        del stm32_rx_buf[:frame_len]


# ============================================================================
# Geometry and common helpers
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


def encode_a4_scale(target_roi):
    """Encode sqrt(YOLO box area / frame area) into FLAGS bit3..7."""
    if target_roi is None or CAM_W <= 0 or CAM_H <= 0:
        return 0.0, 0
    box_w = max(0.0, float(target_roi[2]))
    box_h = max(0.0, float(target_roi[3]))
    if box_w <= 0.0 or box_h <= 0.0:
        return 0.0, 0

    scale = ((box_w * box_h) / float(CAM_W * CAM_H)) ** 0.5
    clamped = max(A4_SCALE_ENCODE_MIN,
                  min(A4_SCALE_ENCODE_MAX, scale))
    span = A4_SCALE_ENCODE_MAX - A4_SCALE_ENCODE_MIN
    code = 1 + int((clamped - A4_SCALE_ENCODE_MIN) *
                   (A4_SCALE_CODE_MAX - 1) / span + 0.5)
    return scale, max(1, min(A4_SCALE_CODE_MAX, code))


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


CIRCLE_STAGE_WAIT = 0
CIRCLE_STAGE_LEAD_IN = 1
CIRCLE_STAGE_TRACE = 2
CIRCLE_STAGE_DONE = 3
CIRCLE_STAGE_NAMES = {
    CIRCLE_STAGE_WAIT: "WAIT",
    CIRCLE_STAGE_LEAD_IN: "LEAD_IN",
    CIRCLE_STAGE_TRACE: "TRACE",
    CIRCLE_STAGE_DONE: "DONE",
}


class PerspectiveCircle:
    def __init__(self):
        self.matrix = None
        self.center = None
        self.corners = None

    def update(self, corners):
        if not HAS_OPENCV or corners is None:
            return False
        try:
            measured = np.asarray(corners, dtype=np.float32).reshape(4, 2)
            if self.corners is None:
                self.corners = measured.copy()
            else:
                self.corners += CIRCLE_CORNER_FILTER_GAIN * \
                    (measured - self.corners)
            ordered = self.corners
            top_len = float(np.linalg.norm(ordered[1] - ordered[0]))
            left_len = float(np.linalg.norm(ordered[3] - ordered[0]))
            if top_len > left_len:
                width_cm = INNER_LONG_CM
                height_cm = INNER_SHORT_CM
            else:
                width_cm = INNER_SHORT_CM
                height_cm = INNER_LONG_CM
            source = np.float32([
                [-width_cm * 0.5, -height_cm * 0.5],
                [width_cm * 0.5, -height_cm * 0.5],
                [width_cm * 0.5, height_cm * 0.5],
                [-width_cm * 0.5, height_cm * 0.5],
            ])
            self.matrix = cv2.getPerspectiveTransform(source, ordered)
            projected_center = cv2.perspectiveTransform(
                np.float32([[[0.0, 0.0]]]), self.matrix)[0][0]
            self.center = (float(projected_center[0]),
                           float(projected_center[1]))
            return True
        except Exception:
            self.matrix = None
            self.center = None
            self.corners = None
            return False

    def valid(self):
        return self.matrix is not None and self.center is not None

    def point(self, phase, radial_fraction, current_center):
        if not self.valid():
            return current_center
        angle = 2.0 * math.pi * max(0.0, min(1.0, phase))
        y_sign = 1.0 if CIRCLE_CLOCKWISE else -1.0
        radius = CIRCLE_RADIUS_CM * max(0.0, min(1.0, radial_fraction))
        physical = np.float32([[[radius * math.cos(angle),
                                 y_sign * radius * math.sin(angle)]]])
        projected = cv2.perspectiveTransform(physical, self.matrix)[0][0]
        shift_x = current_center[0] - self.center[0]
        shift_y = current_center[1] - self.center[1]
        return (float(projected[0]) + shift_x,
                float(projected[1]) + shift_y)


class CircleLapController:
    def __init__(self):
        self.stage = CIRCLE_STAGE_WAIT
        self.phase = 0.0
        self.lead_fraction = 0.0
        self.last_update_ms = None
        self.last_anchor_turns = 0
        self.last_anchor_rx_ms = None
        self.desired = None

    def reset(self):
        self.stage = CIRCLE_STAGE_WAIT
        self.phase = 0.0
        self.lead_fraction = 0.0
        self.last_update_ms = None
        self.last_anchor_turns = 0
        self.last_anchor_rx_ms = None
        self.desired = None

    def stage_name(self):
        return CIRCLE_STAGE_NAMES[self.stage]

    def waypoint_index(self):
        return min(CIRCLE_WAYPOINT_COUNT,
                   int(self.phase * CIRCLE_WAYPOINT_COUNT + 0.5))

    def uses_circle_packet(self):
        return self.stage in (CIRCLE_STAGE_TRACE, CIRCLE_STAGE_DONE)

    @staticmethod
    def _telemetry_fresh(now_ms):
        last_rx = lap_telemetry["last_rx_ms"]
        return (last_rx is not None and
                time.ticks_diff(last_rx) <= LAP_TELEMETRY_TIMEOUT_MS and
                (lap_telemetry["flags"] & 0x01) != 0)

    @staticmethod
    def _speed_factor(error_px):
        if error_px is None or error_px <= CIRCLE_ERROR_SLOW_START_PX:
            return 1.0
        if error_px >= CIRCLE_ERROR_PAUSE_PX:
            return 0.0
        span = CIRCLE_ERROR_PAUSE_PX - CIRCLE_ERROR_SLOW_START_PX
        ratio = (error_px - CIRCLE_ERROR_SLOW_START_PX) / span
        return max(CIRCLE_MIN_SPEED_FACTOR, 1.0 - ratio)

    def update(self, now_ms, enabled, fine_ready, geometry,
               target_center, laser_point, duration_ms):
        if not enabled:
            self.reset()
            self.desired = target_center
            return self.desired

        if self.last_update_ms is None:
            elapsed_ms = 0
        else:
            elapsed_ms = min(100, max(0, time.ticks_diff(self.last_update_ms)))
        self.last_update_ms = now_ms

        if self.stage == CIRCLE_STAGE_WAIT:
            if fine_ready and geometry.valid():
                self.stage = CIRCLE_STAGE_LEAD_IN
                debug_recorder.event("CIRCLE", "lead-in started")
            self.desired = target_center

        if self.stage == CIRCLE_STAGE_LEAD_IN:
            if fine_ready and geometry.valid():
                self.lead_fraction = min(
                    1.0, self.lead_fraction + elapsed_ms / float(CIRCLE_LEAD_IN_MS))
            blend = self.lead_fraction * self.lead_fraction * \
                (3.0 - 2.0 * self.lead_fraction)
            self.desired = geometry.point(0.0, blend, target_center)
            if self.lead_fraction >= 1.0:
                self.stage = CIRCLE_STAGE_TRACE
                self.phase = 0.0
                self.last_anchor_turns = lap_telemetry["turns"]
                self.last_anchor_rx_ms = now_ms
                debug_recorder.event("CIRCLE", "trace started")

        elif self.stage == CIRCLE_STAGE_TRACE:
            telemetry_fresh = self._telemetry_fresh(now_ms)
            turns = lap_telemetry["turns"] if telemetry_fresh else 0
            if telemetry_fresh and turns != self.last_anchor_turns:
                self.last_anchor_turns = turns
                self.last_anchor_rx_ms = now_ms

            tracking_error = None
            if self.desired is not None and laser_point is not None:
                tracking_error = point_dist_sq(self.desired, laser_point) ** 0.5

            step = 0.0
            if fine_ready and elapsed_ms > 0:
                duration_ms = max(1000, int(duration_ms))
                speed_factor = self._speed_factor(tracking_error)
                step = elapsed_ms * speed_factor / float(duration_ms)

                if telemetry_fresh:
                    anchor = min(1.0, turns * 0.25)
                    if self.phase < anchor:
                        correction = (CIRCLE_ANCHOR_CORRECTION_RATE *
                                      elapsed_ms / 1000.0)
                        step += min(anchor - self.phase, correction)

                    anchor_timeout_ms = max(
                        CIRCLE_ANCHOR_TIMEOUT_MIN_MS,
                        int(duration_ms * CIRCLE_ANCHOR_TIMEOUT_FACTOR))
                    anchor_age_ms = (time.ticks_diff(self.last_anchor_rx_ms)
                                     if self.last_anchor_rx_ms is not None else 0)
                    if turns < 4 and anchor_age_ms <= anchor_timeout_ms:
                        next_anchor = (turns + 1) * 0.25
                        remaining = next_anchor - self.phase
                        if remaining <= 0.0:
                            step = 0.0
                        elif remaining < CIRCLE_ANCHOR_APPROACH_PHASE:
                            approach_factor = max(
                                CIRCLE_ANCHOR_CREEP_FACTOR,
                                remaining / CIRCLE_ANCHOR_APPROACH_PHASE)
                            step *= approach_factor
                        step = min(step, max(0.0, remaining))

            self.phase = min(1.0, self.phase + step)
            self.desired = geometry.point(self.phase, 1.0, target_center)
            if self.phase >= 1.0:
                self.stage = CIRCLE_STAGE_DONE
                debug_recorder.event(
                    "CIRCLE", "trace complete turns=%d imu=%.1f" %
                    (lap_telemetry["turns"], lap_telemetry["progress_deg"]))

        elif self.stage == CIRCLE_STAGE_DONE:
            self.phase = 1.0
            self.desired = geometry.point(1.0, 1.0, target_center)

        return self.desired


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


def make_laser_frame_guard_mask(search_roi, target_roi, paper_corners):
    """Allow paper interior and clear exterior, but reject the frame band."""
    x, y, w, h = search_roi
    valid = np.ones((h, w), dtype=np.uint8)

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
                inner = corners.copy()
                inner[:, 0] = center[0] + (corners[:, 0] - center[0]) * \
                    (1.0 - LASER_PAPER_INSET_X)
                inner[:, 1] = center[1] + (corners[:, 1] - center[1]) * \
                    (1.0 - LASER_PAPER_INSET_Y)
                outer = corners.copy()
                outer[:, 0] = center[0] + (corners[:, 0] - center[0]) * \
                    (1.0 + LASER_FRAME_OUTSET_X)
                outer[:, 1] = center[1] + (corners[:, 1] - center[1]) * \
                    (1.0 + LASER_FRAME_OUTSET_Y)
                offset = np.float32([x, y])
                local_outer = np.rint(outer - offset).astype(np.int32)
                local_inner = np.rint(inner - offset).astype(np.int32)
                cv2.fillConvexPoly(valid, local_outer, 0)
                cv2.fillConvexPoly(valid, local_inner, 1)
                return valid
        except Exception:
            valid.fill(1)

    # Rectangular fallback until fresh black-frame corners are available.
    tx, ty, tw, th = target_roi
    outer_x0 = int(tx - tw * LASER_FRAME_FALLBACK_OUTSET_X)
    outer_x1 = int(tx + tw * (1.0 + LASER_FRAME_FALLBACK_OUTSET_X))
    outer_y0 = int(ty - th * LASER_FRAME_FALLBACK_OUTSET_Y)
    outer_y1 = int(ty + th * (1.0 + LASER_FRAME_FALLBACK_OUTSET_Y))
    local_outer_x0 = max(0, outer_x0 - x)
    local_outer_y0 = max(0, outer_y0 - y)
    local_outer_x1 = min(w, outer_x1 - x)
    local_outer_y1 = min(h, outer_y1 - y)
    if (local_outer_x1 > local_outer_x0 and
            local_outer_y1 > local_outer_y0):
        valid[local_outer_y0:local_outer_y1,
              local_outer_x0:local_outer_x1] = 0

    inner_x0 = int(tx + tw * LASER_PAPER_FALLBACK_INSET_X)
    inner_x1 = int(tx + tw * (1.0 - LASER_PAPER_FALLBACK_INSET_X))
    inner_y0 = int(ty + th * LASER_PAPER_FALLBACK_INSET_Y)
    inner_y1 = int(ty + th * (1.0 - LASER_PAPER_FALLBACK_INSET_Y))
    local_inner_x0 = max(0, inner_x0 - x)
    local_inner_y0 = max(0, inner_y0 - y)
    local_inner_x1 = min(w, inner_x1 - x)
    local_inner_y1 = min(h, inner_y1 - y)
    if (local_inner_x1 > local_inner_x0 and
            local_inner_y1 > local_inner_y0):
        valid[local_inner_y0:local_inner_y1,
              local_inner_x0:local_inner_x1] = 1
    return valid


def detect_laser_local_contrast(img, search_roi, target_roi,
                                last_laser=None, tracking=False,
                                paper_corners=None):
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
        frame_guard_mask = make_laser_frame_guard_mask(
            (x, y, w, h), target_roi, paper_corners)
        mask &= frame_guard_mask

        # After lock, the spot is nearly fixed in camera coordinates. Select
        # the strongest valid local peak near the previous point directly;
        # connected-component analysis is only needed for first acquisition.
        if tracking and last_laser is not None:
            valid = mask.astype(bool)
            grid_y, grid_x = np.ogrid[:h, :w]
            last_local_x = last_laser[0] - x
            last_local_y = last_laser[1] - y
            distance_sq = ((grid_x - last_local_x) ** 2 +
                           (grid_y - last_local_y) ** 2)
            valid &= (distance_sq <=
                      LASER_TRACK_MAX_STEP * LASER_TRACK_MAX_STEP)
            if not np.any(valid):
                return None, (x, y, w, h), 0, True

            score_map = (2.0 * contrast + 0.25 * gray +
                         0.5 * purple_excess)
            score_map /= (1.0 + UV_TRACK_DISTANCE_PENALTY *
                          np.sqrt(distance_sq))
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
                 tracking=False, paper_corners=None):
    if LASER_USE_LOCAL_CONTRAST and HAS_OPENCV:
        measurement, used_roi, count, ok = detect_laser_local_contrast(
            img, search_roi, target_roi, last_laser, tracking, paper_corners)
        if ok:
            return measurement, used_roi, count
    return detect_laser_blob(img, search_roi, last_laser, stride)


def make_laser_search_roi(state, target_roi, last_laser, laser_misses,
                          img_w, img_h):
    if (state in (STATE_FINE, STATE_HOLD) and last_laser is not None and
            laser_misses < LASER_RECOVER_EXPAND_AFTER):
        return point_roi(last_laser, LASER_TRACK_ROI_RADIUS, img_w, img_h)
    wide_scan_index = laser_misses - LASER_ACQUIRE_WIDE_AFTER
    if (wide_scan_index >= 0 and
            wide_scan_index % LASER_ACQUIRE_WIDE_PERIOD == 0):
        return expand_roi(target_roi, img_w, img_h,
                          LASER_ACQUIRE_WIDE_EXPAND,
                          LASER_ACQUIRE_WIDE_MIN_PAD)
    return expand_roi(target_roi, img_w, img_h, LASER_ACQUIRE_EXPAND,
                      LASER_ACQUIRE_MIN_PAD)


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
        "cap_ms,det_ms,cv_ms,uv_ms,core_ms,show_ms,total_ms,link,"
        "target_roi_x,target_roi_y,target_roi_w,target_roi_h,"
        "a4_scale,a4_scale_code,desired_x,desired_y,circle_stage,"
        "circle_phase,lap_turns,lap_progress_deg,lap_flags\n"
    )
    TX_HEADER = (
        "ticks_ms,frame,seq,x,y,flags,mode,write_len,link,a4_scale_code,packet\n"
    )

    def __init__(self, root_dir):
        self.track_path = os.path.join(root_dir, "track.csv")
        self.tx_path = os.path.join(root_dir, "tx.csv")
        self.events_path = os.path.join(root_dir, "events.log")
        self.track_file = None
        self.tx_file = None
        self.events_file = None
        self.row_count = 0
        self.tx_row_count = 0

        if not DEBUG_FILE_LOG:
            return

        try:
            ensure_debug_dir(root_dir)
            self._rotate_on_start(self.track_path, self.TRACK_HEADER)
            self._rotate_on_start(self.tx_path, self.TX_HEADER)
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
            print("[+] debug directory: %s" % root_dir)
        except Exception as debug_error:
            self.close()
            print("[!] debug output disabled: %s" % debug_error)

    def _rotate_on_start(self, path, expected_header=None):
        if not os.path.exists(path) or os.path.getsize(path) <= 0:
            return
        rotate = (DEBUG_ROTATE_ON_START_BYTES > 0 and
                  os.path.getsize(path) >= DEBUG_ROTATE_ON_START_BYTES)
        if expected_header is not None and not rotate:
            try:
                with open(path, "r") as existing_file:
                    rotate = existing_file.readline() != expected_header
            except Exception:
                rotate = True
        if not rotate:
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
              target_roi, a4_scale, a4_scale_code, desired,
              circle_stage, circle_phase):
        if (self.track_file is None or DEBUG_FILE_LOG_EVERY <= 0 or
                frame_index % DEBUG_FILE_LOG_EVERY != 0):
            return
        try:
            target_x, target_y = self._point_fields(target)
            laser_x, laser_y = self._point_fields(laser)
            error_x, error_y = self._point_fields(error)
            desired_x, desired_y = self._point_fields(desired)
            if target_roi is None:
                roi_fields = ("", "", "", "")
            else:
                roi_fields = tuple(str(int(value)) for value in target_roi)
            fps = time.fps()
            total_ms = 1000.0 / fps if fps > 0 else 0.0
            values = [
                str(time.ticks_ms()), str(frame_index), state_name,
                target_x, target_y, laser_x, laser_y, error_x, error_y,
                str(uv_candidates), str(laser_miss_count),
                str(target_lost_count),
                "", "", "", "", "", "", "%.2f" % total_ms,
                DEBUG_LINK_MODE,
                roi_fields[0], roi_fields[1], roi_fields[2], roi_fields[3],
                "%.5f" % a4_scale if a4_scale > 0.0 else "",
                str(a4_scale_code),
                desired_x, desired_y, circle_stage, "%.6f" % circle_phase,
                str(lap_telemetry["turns"]),
                "%.1f" % lap_telemetry["progress_deg"],
                str(lap_telemetry["flags"]),
            ]
            self.track_file.write(",".join(values) + "\n")
            self.row_count += 1
            if (DEBUG_FILE_FLUSH_EVERY <= 1 or
                    self.row_count % DEBUG_FILE_FLUSH_EVERY == 0):
                self.track_file.flush()
        except Exception as track_error:
            print("[!] debug track write failed: %s" % track_error)

    def tx(self, frame_index, send_tick, seq, x, y, flags, mode,
           write_len, link_mode, a4_scale_code, packet_type="AA"):
        if self.tx_file is None:
            return
        try:
            if write_len is None:
                write_len = -1
            values = [
                str(send_tick), str(frame_index), str(seq), str(x), str(y),
                str(flags), str(mode), str(write_len), link_mode,
                str(a4_scale_code), packet_type,
            ]
            self.tx_file.write(",".join(values) + "\n")
            self.tx_row_count += 1
            if (DEBUG_TX_FLUSH_EVERY <= 1 or
                    self.tx_row_count % DEBUG_TX_FLUSH_EVERY == 0):
                self.tx_file.flush()
        except Exception as tx_error:
            print("[!] debug tx write failed: %s" % tx_error)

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


def warm_up_opencv(cam):
    """Move OpenCV/image conversion lazy initialization before control starts."""
    if not HAS_OPENCV:
        return
    warm_img = cam.read()
    width = min(96, warm_img.width())
    height = min(96, warm_img.height())
    roi = ((warm_img.width() - width) // 2,
           (warm_img.height() - height) // 2,
           width, height)
    detect_laser_local_contrast(warm_img, roi, roi, None, False)
    detect_black_frame_center(warm_img, roi)
    print("[+] OpenCV warmup done")


def init_uart_link(quiet=False):
    try:
        if sys.device_id() == "maixcam2":
            for pin, function in (("A21", "UART4_TX"), ("A22", "UART4_RX")):
                err.check_raise(pinmap.set_pin_function(pin, function),
                                "Failed set pin %s to %s" % (pin, function))
        link = uart.UART(UART_DEVICE, UART_BAUDRATE)
        if not quiet:
            print("[+] UART link ready: %s @ %d" %
                  (UART_DEVICE, UART_BAUDRATE))
        return link
    except Exception as uart_error:
        if not quiet:
            print("[!] UART init failed: %s" % uart_error)
        return None


# ============================================================================
# Initialization
# ============================================================================
# Initialization
# ============================================================================
debug_recorder = DebugRecorder(DEBUG_DIR)
debug_recorder.event(
    "START", "model=%s link=%s display=%s opencv=%s" %
    (MODEL_PATH, DEBUG_LINK_MODE, DISPLAY, HAS_OPENCV))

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
debug_recorder.event(
    "LINK", "device=%s baud=%d ready=%s" %
    (UART_DEVICE, UART_BAUDRATE, stm32_link is not None))
uart_last_retry_ms = time.ticks_ms()


# ============================================================================
# Main loop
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
last_precise_corners = None
last_precise_frame = -LASER_PAPER_CORNERS_MAX_AGE - 1
last_valid_target_center = None
last_valid_target_frame = -1
target_trend_velocity = None
a4_scale_raw = 0.0
a4_scale_code = 0

last_laser = None
laser_confirm_cnt = 0
laser_recover_cnt = 0
laser_misses = 0
error_filtered = None

last_send_xy = None
last_fine_command = None
transition_start_xy = None
transition_step = FINE_BLEND_FRAMES
circle_geometry = PerspectiveCircle()
circle_controller = CircleLapController()
last_applied_stm32_mode = current_stm32_mode
desired_target = None

time.fps_start()
print("[+] entering one-lap 6cm perspective-circle tracker")


def change_state(new_state, reason):
    global state
    if state != new_state:
        message = "%s -> %s: %s" % (
            STATE_NAMES[state], STATE_NAMES[new_state], reason)
        if LOG_STATE:
            print("[state] %s" % message)
        debug_recorder.event("STATE", message)
        state = new_state


while not app.need_exit():
    frame_now_ms = time.ticks_ms()
    if uart_link_failed:
        stm32_link = None
        uart_link_failed = False
        uart_tx_error_count = 0
        uart_rx_error_count = 0
        stm32_rx_buf.clear()
        uart_last_retry_ms = frame_now_ms
    if (stm32_link is None and
            time.ticks_diff(uart_last_retry_ms) >= UART_RETRY_MS):
        uart_last_retry_ms = frame_now_ms
        stm32_link = init_uart_link(quiet=True)

    img = cam.read()
    poll_stm32_frames(stm32_link)
    if current_stm32_mode != last_applied_stm32_mode:
        circle_controller.reset()
        last_applied_stm32_mode = current_stm32_mode

    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)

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
    tracking_gate = False
    desired_target = None

    if target_measurement_accepted and yolo_center is not None:
        reacquired_after_miss = target_lost_cnt > 0
        target_lost_cnt = 0
        last_yolo_center = yolo_center
        last_target_roi = target_roi
        a4_scale_raw, a4_scale_code = encode_a4_scale(target_roi)

        yolo_distance = point_dist_sq(
            yolo_center, (FRAME_CENTER_X, FRAME_CENTER_Y)) ** 0.5
        if (HAS_OPENCV and yolo_distance <= TARGET_CV_MAX_DISTANCE and
                frame_cnt % TARGET_CV_INTERVAL == TARGET_CV_PHASE):
            precise_center, precise_corners = detect_black_frame_center(
                img, target_roi)
            if precise_center is not None:
                target_offset = update_target_offset(
                    target_offset, precise_center, yolo_center)
                last_precise_corners = precise_corners
                last_precise_frame = frame_cnt
                circle_geometry.update(precise_corners)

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
            paper_corners = (
                last_precise_corners
                if frame_cnt - last_precise_frame <=
                LASER_PAPER_CORNERS_MAX_AGE else None
            )
            laser_measurement, laser_search_roi, laser_blob_count = detect_laser(
                img, laser_search_roi, target_roi, last_laser, stride,
                tracking_gate, paper_corners)

        fine_ready = (state == STATE_FINE and
                      laser_measurement is not None and tracking_gate)
        desired_target = circle_controller.update(
            frame_now_ms,
            current_stm32_mode == STM32_MODE_CIRCLE6,
            fine_ready,
            circle_geometry,
            target_center,
            ((laser_measurement[0], laser_measurement[1])
             if laser_measurement is not None else last_laser),
            circle_duration_ms)

        # -------------------- Coarse acquisition --------------------
        if state in (STATE_COARSE, STATE_LOCK_PENDING):
            if should_search_laser and laser_measurement is not None:
                measured_point = (laser_measurement[0], laser_measurement[1])
                consistent = (last_laser is None or
                              point_dist_sq(measured_point, last_laser) <=
                              LASER_CONFIRM_MAX_STEP * LASER_CONFIRM_MAX_STEP)
                laser_misses = 0
                laser_confirm_cnt = laser_confirm_cnt + 1 if consistent else 1
                last_laser = measured_point

                if laser_confirm_cnt >= LASER_CONFIRM_FRAMES:
                    raw_error = (
                        ERR_SIGN_X * (desired_target[0] - last_laser[0]),
                        ERR_SIGN_Y * (desired_target[1] - last_laser[1]),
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
                laser_misses += 1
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
                    ERR_SIGN_X * (desired_target[0] - last_laser[0]),
                    ERR_SIGN_Y * (desired_target[1] - last_laser[1]),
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
                        ERR_SIGN_X * (desired_target[0] - last_laser[0]),
                        ERR_SIGN_Y * (desired_target[1] - last_laser[1]),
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

        if (send_mode == MODE_FINE and
                current_stm32_mode == STM32_MODE_CIRCLE6 and
                circle_controller.uses_circle_packet()):
            send_circle_waypoint(
                stm32_link, circle_controller.waypoint_index(),
                command[0], command[1], frame_cnt)
        else:
            seq_cnt = send_target(stm32_link, seq_cnt,
                                  command[0], command[1], False, send_mode,
                                  frame_cnt, a4_scale_code)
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
                                  False, MODE_COARSE, frame_cnt,
                                  a4_scale_code)
            last_send_xy = predicted_command
        elif (target_lost_cnt < TARGET_LOST_CONFIRM and
              last_send_xy is not None):
            seq_cnt = send_target(stm32_link, seq_cnt,
                                  last_send_xy[0], last_send_xy[1],
                                  False, MODE_COARSE, frame_cnt,
                                  a4_scale_code)
        else:
            seq_cnt = send_target(stm32_link, seq_cnt, 0, 0, True,
                                  MODE_COARSE, frame_cnt)
            last_yolo_center = None
            last_target_roi = None
            pending_yolo_center = None
            pending_yolo_count = 0
            target_offset = None
            last_precise_corners = None
            last_precise_frame = -LASER_PAPER_CORNERS_MAX_AGE - 1
            last_valid_target_center = None
            last_valid_target_frame = -1
            target_trend_velocity = None
            a4_scale_raw = 0.0
            a4_scale_code = 0
            last_laser = None
            laser_confirm_cnt = 0
            laser_recover_cnt = 0
            laser_misses = 0
            error_filtered = None
            last_send_xy = None
            last_fine_command = None
            transition_step = FINE_BLEND_FRAMES
            change_state(STATE_COARSE, "A4 target lost")

    if DISPLAY:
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

        if desired_target is not None:
            draw_cross(img, desired_target[0], desired_target[1],
                       COLOR_CIRCLE, size=7, thickness=2)

        if desired_target is not None and last_laser is not None:
            img.draw_line(int(desired_target[0]), int(desired_target[1]),
                          int(last_laser[0]), int(last_laser[1]),
                          color=COLOR_ERROR, thickness=2)

        if SHOW_FPS:
            img.draw_string(8, 8, "FPS:%.1f" % time.fps(),
                            color=COLOR_TEXT, scale=1.0)
            if current_stm32_mode == STM32_MODE_CIRCLE6:
                img.draw_string(
                    8, 27, "%s %d%% Q%d" %
                    (circle_controller.stage_name(),
                     int(circle_controller.phase * 100.0 + 0.5),
                     lap_telemetry["turns"]),
                    color=COLOR_CIRCLE, scale=1.0)

        disp.show(img)

    debug_recorder.track(
        frame_cnt, STATE_NAMES[state], target_center, last_laser,
        error_filtered, laser_blob_count, laser_misses, target_lost_cnt,
        target_roi, a4_scale_raw, a4_scale_code, desired_target,
        circle_controller.stage_name(), circle_controller.phase)

    frame_cnt += 1

debug_recorder.event("STOP", "normal exit frame=%d" % frame_cnt)
debug_recorder.close()
print("[+] exited")
