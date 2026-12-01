# -*- coding: utf-8 -*-
"""
MaixCAM2 YOLO A4 black-frame fast center tracker (minimal).

Stripped down from main.py: keeps ONLY the core YOLO A4 black-frame detector and
the 9-byte 0xAA UART protocol the STM32 visual servo expects. No OpenCV precise
center, no purple laser two-stage tracker, no COARSE/FINE/HOLD state machine.

Pipeline per frame:
    cam.read() -> detector.detect() -> pick largest "A4" box ->
    -> (optionally) coast a few frames during short YOLO misses ->
    -> pack 0xAA 9-byte packet -> ser.write()

The STM32 firmware (`Core/Src/vision_uart.c`) reads the exact same 0xAA frame as
produced by main.py / main_uart_lite.py, so this file is a drop-in replacement
when only fast A4 center tracking is needed.

    0xAA frame layout (little-endian uint16 X/Y):
    +------+------+------+------+------+------+------+------+------+
    | 0xAA |  XH  |  XL  |  YH  |  YL  | SEQ  |FLAGS | CSUM | 0x55 |
    +------+------+------+------+------+------+------+------+------+
    FLAGS: bit0 = target lost, bit1..2 = mode (00 FINE / 10 COARSE)
           This lite build always reports MODE_FINE when a target is found.
"""

from struct import pack

from maix import app, camera, display, err, image, nn, pinmap, sys, time, uart


# ============================================================================
# User tuning
# ============================================================================
MODEL_PATH = "/root/models/best.mud"
CONF_TH = 0.50
IOU_TH = 0.45

# dual_buff=True roughly doubles FPS (one frame of pipeline latency is fine here
# because we no longer fuse YOLO with per-frame CV / laser detection).
YOLO_DUAL_BUFF = True

DISPLAY = True
SHOW_FPS = True

CAM_FPS = 120
CAM_BUFF_NUM = 1

# Fixed exposure / white balance give more repeatable detection. Leave disabled
# for the first test, observe a stable scene, then enable as needed.
# WB order is [R, Gr, Gb, B].
CAM_EXPOSURE_US = 0             # 0 keeps auto exposure; e.g. 1000 = manual.
CAM_GAIN = -1                   # <0 keeps current/auto gain.
CAM_MANUAL_AWB = False
CAM_WB_GAIN = [0.0682, 0.0, 0.0, 0.04897]  # MaixCAM2 official starting point.

# MaixCAM2 A21(TX)/A22(RX) connects directly to STM32 UART4.
UART_BAUDRATE = 460800
UART_DEVICE = "/dev/ttyS4" if sys.device_id() == "maixcam2" else "/dev/ttyS0"
UART_RETRY_MS = 1000
UART_MAX_CONSECUTIVE_ERRORS = 3

# Image center used as the "zero error" reference sent to the STM32. MaixCAM2
# default YOLO input is 640x480 RGB, so 320/240 matches the detector input.
FRAME_CENTER_X = 320
FRAME_CENTER_Y = 240

# When the A4 box temporarily disappears, send the last known center for a few
# frames (with a tiny velocity extrapolation) instead of immediately flagging
# target-lost. This smooths the gimbal reaction to single-frame detection gaps.
TARGET_LOST_CONFIRM = 12          # frames before declaring target lost
TARGET_TREND_COAST_FRAMES = 8     # frames to coast using last velocity
TARGET_TREND_FILTER_GAIN = 0.55   # EMA gain on per-frame velocity
TARGET_TREND_MAX_STEP_X = 48.0    # velocity clamp (px/frame)
TARGET_TREND_MAX_STEP_Y = 42.0
TARGET_TREND_SPEED_DEADZONE = 0.8
TARGET_TREND_DECAY = (1.00, 0.82, 0.64, 0.46, 0.28)

# Reject a sudden large jump unless it repeats for N consecutive frames. This
# avoids the gimbal snapping to a false positive on the image edge.
TARGET_ASSOC_MAX_DIST = 140
TARGET_JUMP_MAX_PX = 90
TARGET_JUMP_CONFIRM_FRAMES = 2
TARGET_JUMP_CONFIRM_DIST = 45

# Optional: limit the A4 label name. If the model has only one class, leave
# empty to accept any class. Otherwise put the exact label string, e.g. "A4".
TARGET_LABEL = ""

COLOR_TARGET = image.COLOR_YELLOW
COLOR_TEXT = image.COLOR_WHITE


# ============================================================================
# 0xAA 9-byte UART protocol (shared with STM32 vision_uart.c)
# ============================================================================
MODE_FINE = 0

uart_link_failed = False
uart_tx_error_count = 0


def send_target(ser, seq_ref, cx, cy, lost, mode=MODE_FINE):
    """Pack and send the 9-byte 0xAA target frame. Returns next SEQ."""
    global uart_link_failed, uart_tx_error_count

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
    try:
        written = ser.write(packet)
        if written is not None and written != len(packet):
            raise RuntimeError("UART short write: %s/9" % written)
        uart_tx_error_count = 0
    except Exception:
        uart_tx_error_count += 1
        if uart_tx_error_count >= UART_MAX_CONSECUTIVE_ERRORS:
            uart_link_failed = True
        return seq_ref
    return (seq_ref + 1) & 0xFFFF


# ============================================================================
# Geometry / filter helpers
# ============================================================================
def point_dist_sq(a, b):
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    return dx * dx + dy * dy


def draw_cross(img, x, y, color, size=8, thickness=2):
    x = int(x)
    y = int(y)
    img.draw_line(x - size, y, x + size, y, color=color, thickness=thickness)
    img.draw_line(x, y - size, x, y + size, color=color, thickness=thickness)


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


def predict_target_center(last_center, velocity, missing_frames):
    """Predict A4 center with a decaying finite-horizon velocity model."""
    if last_center is None:
        return None
    if velocity is None:
        velocity = (0.0, 0.0)

    horizon = min(max(0, missing_frames), len(TARGET_TREND_DECAY))
    travel_gain = 0.0
    for index in range(horizon):
        travel_gain += TARGET_TREND_DECAY[index]

    return (last_center[0] + velocity[0] * travel_gain,
            last_center[1] + velocity[1] * travel_gain)


def gate_target_candidate(center, last_center, pending_center, pending_count):
    """Require two consistent frames before accepting a large YOLO jump."""
    if last_center is None:
        return center, None, 0, True

    max_step_sq = TARGET_JUMP_MAX_PX * TARGET_JUMP_MAX_PX
    if point_dist_sq(center, last_center) <= max_step_sq:
        return center, None, 0, True

    confirm_dist_sq = TARGET_JUMP_CONFIRM_DIST * TARGET_JUMP_CONFIRM_DIST
    if (pending_center is not None and
            point_dist_sq(center, pending_center) <= confirm_dist_sq):
        pending_count += 1
    else:
        pending_center = center
        pending_count = 1

    if pending_count >= TARGET_JUMP_CONFIRM_FRAMES:
        return center, None, 0, True

    return last_center, pending_center, pending_count, False


# ============================================================================
# YOLO target selection
# ============================================================================
def pick_target(objs, labels, last_center=None):
    """Pick the most plausible A4 box: nearest to last center, else largest."""
    if not objs:
        return None

    # Optional class filter: TARGET_LABEL == "" means accept any class.
    if TARGET_LABEL and labels:
        filtered = [o for o in objs
                    if (o.class_id < len(labels) and
                        labels[o.class_id] == TARGET_LABEL)]
        candidates = filtered if filtered else objs
    else:
        candidates = objs

    if last_center is not None:
        max_dist_sq = TARGET_ASSOC_MAX_DIST * TARGET_ASSOC_MAX_DIST
        best_dist_sq = max_dist_sq
        best = None
        for obj in candidates:
            center = (obj.x + obj.w * 0.5, obj.y + obj.h * 0.5)
            dist_sq = point_dist_sq(center, last_center)
            if dist_sq <= best_dist_sq:
                best_dist_sq = dist_sq
                best = obj

    else:
        best = None
        best_area = 0
        for obj in candidates:
            area = obj.w * obj.h
            if area > best_area:
                best_area = area
                best = obj

    if best is None:
        return None
    return (best.x + best.w * 0.5, best.y + best.h * 0.5)


# ============================================================================
# UART init
# ============================================================================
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

stm32_link = init_uart_link()
uart_last_retry_ms = time.ticks_ms()


# ============================================================================
# Main loop
# ============================================================================
seq_cnt = 0
frame_cnt = 0
target_lost_cnt = 0

last_yolo_center = None
last_valid_target_center = None
last_valid_target_frame = -1
target_trend_velocity = None
pending_yolo_center = None
pending_yolo_count = 0
last_send_xy = None

time.fps_start()
print("[+] entering YOLO A4 center tracker")


while not app.need_exit():
    frame_now_ms = time.ticks_ms()
    if uart_link_failed:
        stm32_link = None
        uart_link_failed = False
        uart_tx_error_count = 0
        uart_last_retry_ms = frame_now_ms
    if (stm32_link is None and
            time.ticks_diff(uart_last_retry_ms) >= UART_RETRY_MS):
        uart_last_retry_ms = frame_now_ms
        stm32_link = init_uart_link(quiet=True)

    img = cam.read()
    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)

    # Nearest-to-last-center association, falling back to predicted position
    # during short misses so a fast-moving A4 still picks the right box.
    association_center = last_yolo_center
    if target_lost_cnt > 0 and last_valid_target_center is not None:
        association_center = predict_target_center(
            last_valid_target_center, target_trend_velocity, target_lost_cnt)

    candidate_center = pick_target(objs, detector.labels, association_center)
    yolo_center = None
    target_accepted = False
    if candidate_center is not None:
        (yolo_center, pending_yolo_center, pending_yolo_count,
         target_accepted) = gate_target_candidate(
            candidate_center, last_yolo_center,
            pending_yolo_center, pending_yolo_count)
    else:
        pending_yolo_center = None
        pending_yolo_count = 0

    if target_accepted and yolo_center is not None:
        target_lost_cnt = 0
        last_yolo_center = yolo_center

        (last_valid_target_center, last_valid_target_frame,
         target_trend_velocity) = update_target_trend(
            last_valid_target_center, last_valid_target_frame,
            target_trend_velocity, yolo_center, frame_cnt)

        seq_cnt = send_target(stm32_link, seq_cnt,
                              yolo_center[0], yolo_center[1],
                              lost=False, mode=MODE_FINE)
        last_send_xy = yolo_center

        if DISPLAY:
            img.draw_rect(int(yolo_center[0] - 15),
                          int(yolo_center[1] - 15),
                          30, 30, color=COLOR_TARGET, thickness=2)
            draw_cross(img, yolo_center[0], yolo_center[1],
                       COLOR_TARGET, size=10, thickness=2)

    else:
        target_lost_cnt += 1

        if target_lost_cnt <= TARGET_TREND_COAST_FRAMES:
            # Coast: keep sending the predicted next position for a few frames.
            predicted = predict_target_center(
                last_valid_target_center, target_trend_velocity,
                target_lost_cnt)
            if predicted is not None:
                seq_cnt = send_target(stm32_link, seq_cnt,
                                      predicted[0], predicted[1],
                                      lost=False, mode=MODE_FINE)
                last_send_xy = predicted
        elif target_lost_cnt < TARGET_LOST_CONFIRM and last_send_xy is not None:
            # Hold: no movement prediction left, keep the last command steady.
            seq_cnt = send_target(stm32_link, seq_cnt,
                                  last_send_xy[0], last_send_xy[1],
                                  lost=False, mode=MODE_FINE)
        else:
            # Confirm lost: tell STM32 to switch into search mode.
            seq_cnt = send_target(stm32_link, seq_cnt, 0, 0,
                                  lost=True, mode=MODE_FINE)
            last_yolo_center = None
            pending_yolo_center = None
            pending_yolo_count = 0
            last_valid_target_center = None
            last_valid_target_frame = -1
            target_trend_velocity = None
            last_send_xy = None

    if DISPLAY:
        if SHOW_FPS:
            img.draw_string(8, 8, "FPS:%.1f" % time.fps(),
                            color=COLOR_TEXT, scale=1.0)
        disp.show(img)

    frame_cnt += 1

print("[+] exited")
