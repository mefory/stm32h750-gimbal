# -*- coding: utf-8 -*-
"""
MaixCAM2 UV laser closed-loop tracker for STM32 gimbal.

This script keeps the original UART target protocol, but changes the meaning of
the sent coordinate:

    send_x = 320 + (target_center_x - laser_spot_x)
    send_y = 240 + (target_center_y - laser_spot_y)

So the STM32 visual servo can reuse its existing "track image center" logic.
When the virtual coordinate reaches (320, 240), the laser spot coincides with
the target center on the camera image.

No OpenCV is used in the real-time loop. YOLO finds the target ROI, and MaixPy
image blob detection or a light RGB scan finds the UV fluorescent spot.
"""

from maix import camera, display, image, nn, app, time, uart, pinmap, sys, err
from struct import pack


# ==================== User config ====================
MODEL_PATH = "/root/models/best.mud"

CONF_TH = 0.50
IOU_TH = 0.45
LOST_CONFIRM = 3

# Competition run: set DISPLAY=False and DRAW_DEBUG=False to reduce latency.
DISPLAY = True
DRAW_BOX = True
DRAW_CROSS = True
DRAW_DEBUG = True
SHOW_TIMING = True

CAM_FPS = 120
CAM_BUFF_NUM = 1

UART_BAUDRATE = 460800
UART_DEVICE = "/dev/ttyS4" if sys.device_id() == "maixcam2" else "/dev/ttyS0"

# Original STM32 visual-servo image center.
FRAME_CENTER_X = 320
FRAME_CENTER_Y = 240

# Extra diagnostic bits in the 0xAA flags byte. STM32 still treats bit0 as lost.
MODE_LASER = 0
MODE_HOLD = 1
MODE_COARSE = 2

# If the closed-loop direction is reversed on an axis, change that sign to -1.
ERR_SIGN_X = 1
ERR_SIGN_Y = 1

# If laser is not detected but the target is visible, fall back to old coarse
# target-centering, helping the spot enter the target ROI.
COARSE_WHEN_LASER_LOST = True
LASER_LOST_CONFIRM = 3

# Search the laser only inside the detected target ROI plus a little margin.
ROI_PAD = 16

# YOLO reads the camera in detector.input_format(), matching official examples.
# UV blob detection works best on RGB images, but converting the full 640x480
# frame is expensive. We crop the laser search ROI first, then convert only that
# small image to RGB.
LASER_CONVERT_CROP_TO_RGB = True
LASER_TRACK_ROI_RADIUS = 70   # after the laser is found, search near last spot

# LAB thresholds: [L_MIN, L_MAX, A_MIN, A_MAX, B_MIN, B_MAX].
# Green laser on white paper: negative A, B near 0~positive.
GREEN_LASER_THRESHOLDS = [
    [70, 100, -80, -10, -20, 25],   # green laser main lobe
]

# Blue/purple UV fluorescence preset: B is usually negative.
UV_FLUORESCENT_THRESHOLDS = [
    [45, 100, -45, 45, -90, 5],   # blue / violet fluorescence
    [70, 100, -30, 30, -35, 45],  # bright blue-white hot spot
]

UV_LAB_THRESHOLDS = GREEN_LASER_THRESHOLDS

UV_MIN_PIXELS = 3
UV_MIN_AREA = 3
UV_MAX_AREA = 900
UV_X_STRIDE = 2
UV_Y_STRIDE = 2
UV_MERGE = True

# Fallback RGB scan if find_blobs is unavailable or unsuitable.
SCAN_STRIDE = 2
SCAN_MAX_SAMPLES = 3500
RGB_BLUE_MIN = 70
RGB_LUMA_MIN = 80
RGB_BLUE_MARGIN = 18
RGB_WHITE_LUMA_MIN = 205
GRAY_SPOT_MIN = 230
UV_GRAY_THRESHOLDS = [[GRAY_SPOT_MIN, 255]]

# Coordinate smoothing. Larger alpha means smoother but slower.
TARGET_ALPHA = 0.55
LASER_ALPHA = 0.35
TARGET_MAX_STEP_PX = 50
LASER_MAX_STEP_PX = 35
TARGET_ASSOC_MAX_DIST = 120
HOLD_WHEN_LASER_LOST = True

COLOR_BOX = image.COLOR_RED
COLOR_TARGET = image.COLOR_YELLOW
COLOR_LASER = image.Color.from_rgb(0, 220, 255)
COLOR_TEXT = image.COLOR_WHITE
COLOR_ERR = image.COLOR_GREEN
COLOR_LOST = image.COLOR_RED

blob_api_warned = False
blob_api_disabled = False
rgb_convert_warned = False

try:
    RGB_FORMAT = image.Format.FMT_RGB888
except Exception:
    RGB_FORMAT = image.Format.FMT_RGB


# ==================== UART protocol ====================
def send_target(ser, seq_ref, cx, cy, lost, mode=MODE_LASER):
    """Send original 9-byte target packet to STM32."""
    if ser is None:
        return seq_ref
    flags = 0x01 if lost else ((mode & 0x03) << 1)
    if lost:
        x_val, y_val = 0xFFFF, 0xFFFF
    else:
        x_val = int(max(0, min(65535, cx))) & 0xFFFF
        y_val = int(max(0, min(65535, cy))) & 0xFFFF
    x_h, x_l = (x_val >> 8) & 0xFF, x_val & 0xFF
    y_h, y_l = (y_val >> 8) & 0xFF, y_val & 0xFF
    seq = seq_ref & 0xFF
    csum = x_h ^ x_l ^ y_h ^ y_l ^ seq ^ flags
    pkt = pack("<9B", 0xAA, x_h, x_l, y_h, y_l, seq, flags, csum, 0x55)
    ser.write(pkt)
    return (seq_ref + 1) & 0xFFFF


# ==================== Helpers ====================
def clamp_roi(roi, img_w, img_h, pad=0):
    x, y, w, h = roi
    x0 = max(0, int(x) - pad)
    y0 = max(0, int(y) - pad)
    x1 = min(img_w, int(x + w) + pad)
    y1 = min(img_h, int(y + h) + pad)
    return (x0, y0, max(0, x1 - x0), max(0, y1 - y0))


def intersect_roi(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x0 = max(ax, bx)
    y0 = max(ay, by)
    x1 = min(ax + aw, bx + bw)
    y1 = min(ay + ah, by + bh)
    if x1 <= x0 or y1 <= y0:
        return None
    return (x0, y0, x1 - x0, y1 - y0)


def laser_search_roi(target_roi, img_w, img_h, last_laser=None):
    full = clamp_roi(target_roi, img_w, img_h, ROI_PAD)
    if last_laser is None or LASER_TRACK_ROI_RADIUS <= 0:
        return full

    r = LASER_TRACK_ROI_RADIUS
    near = clamp_roi((last_laser[0] - r, last_laser[1] - r, 2 * r, 2 * r),
                     img_w, img_h, 0)
    limited = intersect_roi(full, near)
    return limited if limited is not None else full


def offset_spot(spot, ox, oy):
    if spot is None:
        return None
    return (
        spot[0] + ox,
        spot[1] + oy,
        spot[2] + ox,
        spot[3] + oy,
        spot[4],
        spot[5],
    )


def smooth_point(old, new, alpha, max_step_px=None):
    if new is None:
        return old
    if old is None:
        return new
    dx = new[0] - old[0]
    dy = new[1] - old[1]
    dist_sq = dx * dx + dy * dy
    if max_step_px is not None and dist_sq > max_step_px * max_step_px:
        dist = dist_sq ** 0.5
        scale = max_step_px / dist
        new = (old[0] + dx * scale, old[1] + dy * scale)
    return (
        old[0] * alpha + new[0] * (1.0 - alpha),
        old[1] * alpha + new[1] * (1.0 - alpha),
    )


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


def pick_target(objs, last_target=None):
    """Pick a stable YOLO target box."""
    best = None
    best_area = 0
    if last_target is not None:
        best_dist_sq = TARGET_ASSOC_MAX_DIST * TARGET_ASSOC_MAX_DIST
        for obj in objs:
            cx = obj.x + obj.w * 0.5
            cy = obj.y + obj.h * 0.5
            dx = cx - last_target[0]
            dy = cy - last_target[1]
            dist_sq = dx * dx + dy * dy
            if dist_sq <= best_dist_sq:
                best_dist_sq = dist_sq
                best = obj

    if best is None:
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


def detect_laser_blob(img, roi, last_laser=None):
    """Fast UV spot detection using MaixPy/OpenMV-style blob detection."""
    global blob_api_warned, blob_api_disabled
    if blob_api_disabled:
        return None

    try:
        blobs = img.find_blobs(
            UV_LAB_THRESHOLDS,
            roi=list(roi),
            x_stride=UV_X_STRIDE,
            y_stride=UV_Y_STRIDE,
            pixels_threshold=UV_MIN_PIXELS,
            area_threshold=UV_MIN_AREA,
            merge=UV_MERGE,
        )
    except Exception as rgb_exc:
        try:
            blobs = img.find_blobs(
                UV_GRAY_THRESHOLDS,
                roi=list(roi),
                x_stride=UV_X_STRIDE,
                y_stride=UV_Y_STRIDE,
                pixels_threshold=UV_MIN_PIXELS,
                area_threshold=UV_MIN_AREA,
                merge=UV_MERGE,
            )
        except Exception as gray_exc:
            blob_api_disabled = True
            if not blob_api_warned:
                blob_api_warned = True
                print(f"[uv] find_blobs unavailable, fallback to get_pixel scan: "
                      f"rgb={rgb_exc}, gray={gray_exc}")
            return None

    if not blobs:
        return None

    best = None
    best_score = -1.0
    for blob in blobs:
        x = blob_value(blob, "x", 0)
        y = blob_value(blob, "y", 1)
        w = blob_value(blob, "w", 2)
        h = blob_value(blob, "h", 3)
        cx = blob_value(blob, "cx", 5, x + w * 0.5)
        cy = blob_value(blob, "cy", 6, y + h * 0.5)
        pixels = blob_value(blob, "pixels", None, w * h)
        area = max(1, w * h)

        if area > UV_MAX_AREA:
            continue

        score = float(pixels)
        if last_laser is not None:
            dx = cx - last_laser[0]
            dy = cy - last_laser[1]
            score = score / (1.0 + 0.035 * (dx * dx + dy * dy) ** 0.5)

        if score > best_score:
            best_score = score
            best = (float(cx), float(cy), int(x), int(y), int(w), int(h))

    return best


def is_uv_pixel(pixel):
    """RGB fallback predicate for blue/purple or bright blue-white fluorescence."""
    if pixel is None:
        return False

    def unpack(v):
        v = int(v)
        if 0 <= v <= 255:
            return v, v, v
        return (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF

    if isinstance(pixel, int):
        r, g, b = unpack(pixel)
    else:
        if len(pixel) >= 3:
            r, g, b = pixel[0], pixel[1], pixel[2]
        elif len(pixel) >= 1:
            r, g, b = unpack(pixel[0])
        else:
            return False

    luma = (r * 30 + g * 59 + b * 11) // 100
    if r == g and g == b:
        return luma >= GRAY_SPOT_MIN
    blue_spot = b >= RGB_BLUE_MIN and luma >= RGB_LUMA_MIN and b >= max(r, g) + RGB_BLUE_MARGIN
    white_hot = luma >= RGB_WHITE_LUMA_MIN and b >= r - 20 and b >= g - 20
    return blue_spot or white_hot


def detect_laser_scan(img, roi):
    """Fallback centroid scan. Slower than find_blobs, but still ROI-limited."""
    x0, y0, w, h = roi
    if w <= 0 or h <= 0:
        return None

    stride = SCAN_STRIDE
    while stride < 16 and ((w + stride - 1) // stride) * ((h + stride - 1) // stride) > SCAN_MAX_SAMPLES:
        stride += 1

    cnt = 0
    sum_x = 0
    sum_y = 0
    min_x = x0 + w
    min_y = y0 + h
    max_x = x0
    max_y = y0

    for y in range(y0, y0 + h, stride):
        for x in range(x0, x0 + w, stride):
            try:
                pix = img.get_pixel(x, y)
            except Exception:
                return None
            if is_uv_pixel(pix):
                cnt += 1
                sum_x += x
                sum_y += y
                if x < min_x:
                    min_x = x
                if y < min_y:
                    min_y = y
                if x > max_x:
                    max_x = x
                if y > max_y:
                    max_y = y

    if cnt < UV_MIN_PIXELS:
        return None

    area = max(1, (max_x - min_x + 1) * (max_y - min_y + 1))
    if area > UV_MAX_AREA:
        return None

    return (
        float(sum_x) / cnt,
        float(sum_y) / cnt,
        int(min_x),
        int(min_y),
        int(max_x - min_x + 1),
        int(max_y - min_y + 1),
    )


def detect_laser(img, target_roi, last_laser=None):
    global rgb_convert_warned
    roi = laser_search_roi(target_roi, img.width(), img.height(), last_laser)
    x, y, w, h = roi

    work_img = img
    work_roi = roi
    last_local = last_laser

    if LASER_CONVERT_CROP_TO_RGB:
        try:
            work_img = img.crop(x, y, w, h)
            if work_img.format() != RGB_FORMAT:
                work_img = work_img.to_format(RGB_FORMAT)
            work_roi = (0, 0, w, h)
            if last_laser is not None:
                last_local = (last_laser[0] - x, last_laser[1] - y)
        except Exception as convert_exc:
            if not rgb_convert_warned:
                rgb_convert_warned = True
                print(f"[uv] crop/RGB convert failed, use original ROI: {convert_exc}")
            work_img = img
            work_roi = roi
            last_local = last_laser

    spot = detect_laser_blob(work_img, work_roi, last_local)
    if spot is None:
        spot = detect_laser_scan(work_img, work_roi)

    if spot is not None and work_roi[0] == 0 and work_roi[1] == 0 and work_img is not img:
        spot = offset_spot(spot, x, y)

    return spot, roi


def draw_cross(img, x, y, color, size=8, thickness=2):
    xi = int(x)
    yi = int(y)
    img.draw_line(xi - size, yi, xi + size, yi, color=color, thickness=thickness)
    img.draw_line(xi, yi - size, xi, yi + size, color=color, thickness=thickness)


def smooth_ms(old, new, alpha=0.8):
    return old * alpha + new * (1.0 - alpha) if old > 0 else new


# ==================== Init ====================
print(f"[+] loading YOLO model: {MODEL_PATH}")
detector = nn.YOLO11(model=MODEL_PATH, dual_buff=True)

CAM_W = detector.input_width()
CAM_H = detector.input_height()
CAM_FMT = detector.input_format()
print(f"[+] model expects: {CAM_W}x{CAM_H} {CAM_FMT}")
print(f"[+] labels: {detector.labels}")

cam = camera.Camera(CAM_W, CAM_H, CAM_FMT, fps=CAM_FPS, buff_num=CAM_BUFF_NUM)
print(f"[+] camera actual: {cam.width()}x{cam.height()} fps={cam.fps()}")
disp = display.Display() if DISPLAY else None
cam.skip_frames(30)

if sys.device_id() == "maixcam2":
    pin_func = {"A21": "UART4_TX", "A22": "UART4_RX"}
    for pin, func in pin_func.items():
        err.check_raise(pinmap.set_pin_function(pin, func),
                        f"Failed set pin {pin} to {func}")

try:
    stm32_uart = uart.UART(UART_DEVICE, UART_BAUDRATE)
    print(f"[+] UART ready: {UART_DEVICE} @ {UART_BAUDRATE}")
except Exception as e:
    stm32_uart = None
    print(f"[!] UART init failed: {e}")


# ==================== Main loop ====================
seq_cnt = 0
frame_cnt = 0
lost_cnt = 0
laser_lost_cnt = 0
target_f = None
laser_f = None
last_send_xy = None

sm_cap = 0.0
sm_det = 0.0
sm_laser = 0.0
sm_draw = 0.0
sm_show = 0.0
sm_tot = 0.0

time.fps_start()
print("[+] entering UV laser closed-loop tracker")

while not app.need_exit():
    t0 = time.ticks_ms()

    img = cam.read()
    t1 = time.ticks_ms()

    if frame_cnt == 0:
        try:
            fmt = img.format()
        except Exception:
            fmt = "unknown"
        try:
            sample = img.get_pixel(CAM_W // 2, CAM_H // 2)
        except Exception as sample_exc:
            sample = f"get_pixel failed: {sample_exc}"
        print(f"[uv] first frame format={fmt}, center_pixel={sample}")

    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)
    t2 = time.ticks_ms()

    target_center, target_roi = pick_target(objs, target_f)
    laser_spot = None
    laser_roi = None
    sent_mode = "lost"

    if target_center is not None:
        lost_cnt = 0
        target_f = smooth_point(target_f, target_center, TARGET_ALPHA,
                                TARGET_MAX_STEP_PX)

        laser_spot, laser_roi = detect_laser(img, target_roi, laser_f)
        if laser_spot is not None:
            laser_lost_cnt = 0
            laser_f = smooth_point(laser_f, (laser_spot[0], laser_spot[1]),
                                   LASER_ALPHA, LASER_MAX_STEP_PX)

            err_x = ERR_SIGN_X * (target_f[0] - laser_f[0])
            err_y = ERR_SIGN_Y * (target_f[1] - laser_f[1])
            send_x = FRAME_CENTER_X + err_x
            send_y = FRAME_CENTER_Y + err_y
            seq_cnt = send_target(stm32_uart, seq_cnt, send_x, send_y,
                                  lost=False, mode=MODE_LASER)
            sent_mode = "laser"
            last_send_xy = (send_x, send_y)
        else:
            laser_lost_cnt += 1
            if (HOLD_WHEN_LASER_LOST and last_send_xy is not None and
                    laser_lost_cnt < LASER_LOST_CONFIRM):
                seq_cnt = send_target(stm32_uart, seq_cnt, last_send_xy[0],
                                      last_send_xy[1], lost=False,
                                      mode=MODE_HOLD)
                sent_mode = "hold"
            elif COARSE_WHEN_LASER_LOST:
                laser_f = None
                seq_cnt = send_target(stm32_uart, seq_cnt, target_f[0],
                                      target_f[1], lost=False,
                                      mode=MODE_COARSE)
                sent_mode = "coarse"
            else:
                laser_f = None
                last_send_xy = None
                seq_cnt = send_target(stm32_uart, seq_cnt, 0, 0, lost=True)
                sent_mode = "laser_lost"
    else:
        lost_cnt += 1
        if lost_cnt >= LOST_CONFIRM:
            target_f = None
            laser_f = None
            last_send_xy = None
            seq_cnt = send_target(stm32_uart, seq_cnt, 0, 0, lost=True)
        sent_mode = "target_lost"

    t3 = time.ticks_ms()

    if DISPLAY:
        for obj in objs:
            if DRAW_BOX:
                img.draw_rect(obj.x, obj.y, obj.w, obj.h, color=COLOR_BOX, thickness=2)

        if target_f is not None and DRAW_CROSS:
            draw_cross(img, target_f[0], target_f[1], COLOR_TARGET, size=10, thickness=2)

        if laser_roi is not None:
            img.draw_rect(laser_roi[0], laser_roi[1], laser_roi[2], laser_roi[3],
                          color=image.COLOR_BLUE, thickness=1)

        if laser_f is not None:
            img.draw_circle(int(laser_f[0]), int(laser_f[1]), 7,
                            color=COLOR_LASER, thickness=2)
            img.draw_circle(int(laser_f[0]), int(laser_f[1]), 2,
                            color=image.COLOR_WHITE, thickness=-1)

        if target_f is not None and laser_f is not None:
            ex = int(target_f[0] - laser_f[0])
            ey = int(target_f[1] - laser_f[1])
            img.draw_string(10, 10, f"err=({ex},{ey}) mode={sent_mode}",
                            color=COLOR_ERR, scale=1.0)
        else:
            img.draw_string(10, 10, f"mode={sent_mode}",
                            color=COLOR_LOST, scale=1.0)

        fps = time.fps()
        img.draw_string(10, 28, f"FPS:{fps:.1f} objs:{len(objs)}",
                        color=COLOR_TEXT, scale=1.0)

        if SHOW_TIMING:
            y = 46
            img.draw_string(10, y, f"cap:{sm_cap:4.1f} det:{sm_det:4.1f} uv:{sm_laser:4.1f}",
                            color=image.COLOR_GREEN, scale=1.0)
            y += 18
            img.draw_string(10, y, f"draw:{sm_draw:4.1f} show:{sm_show:4.1f} tot:{sm_tot:4.1f}",
                            color=image.COLOR_GREEN, scale=1.0)

    t4 = time.ticks_ms()

    if DISPLAY:
        disp.show(img)
    t5 = time.ticks_ms()

    sm_cap = smooth_ms(sm_cap, time.ticks_diff(t0, t1))
    sm_det = smooth_ms(sm_det, time.ticks_diff(t1, t2))
    sm_laser = smooth_ms(sm_laser, time.ticks_diff(t2, t3))
    sm_draw = smooth_ms(sm_draw, time.ticks_diff(t3, t4))
    sm_show = smooth_ms(sm_show, time.ticks_diff(t4, t5))
    sm_tot = smooth_ms(sm_tot, time.ticks_diff(t0, t5))

    if DRAW_DEBUG and frame_cnt % 30 == 0:
        if target_f is not None and laser_f is not None:
            print("[uv] mode=%s target=(%.1f,%.1f) laser=(%.1f,%.1f) err=(%.1f,%.1f) "
                  "cap=%.1f det=%.1f uv=%.1f tot=%.1f"
                  % (sent_mode, target_f[0], target_f[1], laser_f[0], laser_f[1],
                     target_f[0] - laser_f[0], target_f[1] - laser_f[1],
                     sm_cap, sm_det, sm_laser, sm_tot))
        else:
            print("[uv] mode=%s objs=%d cap=%.1f det=%.1f uv=%.1f tot=%.1f"
                  % (sent_mode, len(objs), sm_cap, sm_det, sm_laser, sm_tot))

    frame_cnt += 1

print("[+] exited")
