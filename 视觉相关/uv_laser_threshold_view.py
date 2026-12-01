# -*- coding: utf-8 -*-
"""
UV laser threshold viewer for MaixCAM2.

Purpose:
  - No YOLO, no OpenCV, no STM32 UART.
  - Show and print UV laser blob candidates for threshold tuning.
  - Camera is forced to RGB888 so LAB find_blobs and get_pixel are meaningful.

Tune these first:
  UV_LAB_THRESHOLDS
  MIN_PIXELS / MIN_AREA / MAX_AREA
  ROI
"""

from maix import camera, display, image, app, time
import math


# ==================== Config ====================
CAM_W = 640
CAM_H = 480
CAM_FPS = 60
CAM_BUFF_NUM = 1

try:
    CAM_FORMAT = image.Format.FMT_RGB888
except Exception:
    CAM_FORMAT = image.Format.FMT_RGB

# Set to [x, y, w, h] to tune only a target-paper area. None means full frame.
ROI = None

# LAB thresholds: [L_MIN, L_MAX, A_MIN, A_MAX, B_MIN, B_MAX].
# Green laser on white paper: negative A, B near 0~positive.
GREEN_LASER_THRESHOLDS = [
    [70, 100, -80, -10, -20, 25],   # green laser main lobe
]

# Blue/purple UV fluorescence preset: B is usually negative.
UV_FLUORESCENT_THRESHOLDS = [
    [45, 100, -45, 45, -90, 5],
    [70, 100, -30, 30, -35, 45],
]

UV_LAB_THRESHOLDS = GREEN_LASER_THRESHOLDS

MIN_PIXELS = 3
MIN_AREA = 3
MAX_AREA = 900
X_STRIDE = 2
Y_STRIDE = 2
MERGE = True

# Sparse brightest-point scan, useful when thresholds are not correct yet.
BRIGHT_SCAN_ENABLE = False
BRIGHT_SCAN_STRIDE = 8

DRAW_ALL_BLOBS = True
PRINT_EVERY = 20

COLOR_BLOB = image.COLOR_GREEN
COLOR_BEST = image.Color.from_rgb(0, 220, 255)
COLOR_BRIGHT = image.COLOR_YELLOW
COLOR_TEXT = image.COLOR_WHITE
COLOR_ROI = image.COLOR_BLUE


# ==================== Helpers ====================
def clamp_roi(roi, img_w, img_h):
    if roi is None:
        return [0, 0, img_w, img_h]
    x, y, w, h = roi
    x0 = max(0, int(x))
    y0 = max(0, int(y))
    x1 = min(img_w, int(x + w))
    y1 = min(img_h, int(y + h))
    return [x0, y0, max(0, x1 - x0), max(0, y1 - y0)]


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


def blob_rect(blob):
    x = int(blob_value(blob, "x", 0))
    y = int(blob_value(blob, "y", 1))
    w = int(blob_value(blob, "w", 2))
    h = int(blob_value(blob, "h", 3))
    pixels = int(blob_value(blob, "pixels", 4, w * h))
    cx = float(blob_value(blob, "cx", 5, x + w * 0.5))
    cy = float(blob_value(blob, "cy", 6, y + h * 0.5))
    return x, y, w, h, pixels, cx, cy


def pixel_rgb(pixel):
    if pixel is None:
        return None

    def unpack(v):
        v = int(v)
        if 0 <= v <= 255:
            return v, v, v
        return (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF

    if isinstance(pixel, int):
        return unpack(pixel)
    if len(pixel) >= 3:
        return int(pixel[0]), int(pixel[1]), int(pixel[2])
    if len(pixel) >= 1:
        return unpack(pixel[0])
    return None


def srgb_to_linear(v):
    v = v / 255.0
    if v <= 0.04045:
        return v / 12.92
    return ((v + 0.055) / 1.055) ** 2.4


def f_lab(t):
    if t > 0.008856:
        return t ** (1.0 / 3.0)
    return 7.787 * t + 16.0 / 116.0


def rgb_to_lab(r, g, b):
    r = srgb_to_linear(r)
    g = srgb_to_linear(g)
    b = srgb_to_linear(b)

    x = r * 0.4124 + g * 0.3576 + b * 0.1805
    y = r * 0.2126 + g * 0.7152 + b * 0.0722
    z = r * 0.0193 + g * 0.1192 + b * 0.9505

    # D65 reference white.
    x /= 0.95047
    y /= 1.00000
    z /= 1.08883

    fx = f_lab(x)
    fy = f_lab(y)
    fz = f_lab(z)
    l = 116.0 * fy - 16.0
    a = 500.0 * (fx - fy)
    bb = 200.0 * (fy - fz)
    return int(l + 0.5), int(a + 0.5), int(bb + 0.5)


def read_rgb_lab(img, x, y):
    try:
        rgb = pixel_rgb(img.get_pixel(int(x), int(y)))
    except Exception:
        return None, None
    if rgb is None:
        return None, None
    return rgb, rgb_to_lab(rgb[0], rgb[1], rgb[2])


def find_brightest_sparse(img, roi):
    if not BRIGHT_SCAN_ENABLE:
        return None
    x0, y0, w, h = roi
    best = None
    best_luma = -1
    for y in range(y0, y0 + h, BRIGHT_SCAN_STRIDE):
        for x in range(x0, x0 + w, BRIGHT_SCAN_STRIDE):
            rgb, lab = read_rgb_lab(img, x, y)
            if rgb is None:
                continue
            r, g, b = rgb
            luma = (r * 30 + g * 59 + b * 11) // 100
            if luma > best_luma:
                best_luma = luma
                best = (x, y, rgb, lab, luma)
    return best


def pick_best_blob(blobs):
    best = None
    best_score = -1
    for blob in blobs:
        x, y, w, h, pixels, cx, cy = blob_rect(blob)
        area = max(1, w * h)
        if area > MAX_AREA:
            continue
        score = pixels
        if score > best_score:
            best_score = score
            best = (x, y, w, h, pixels, cx, cy)
    return best


def draw_cross(img, x, y, color, size=8, thickness=2):
    x = int(x)
    y = int(y)
    img.draw_line(x - size, y, x + size, y, color=color, thickness=thickness)
    img.draw_line(x, y - size, x, y + size, color=color, thickness=thickness)


def smooth_ms(old, new, alpha=0.8):
    return old * alpha + new * (1.0 - alpha) if old > 0 else new


# ==================== Main ====================
cam = camera.Camera(CAM_W, CAM_H, CAM_FORMAT, fps=CAM_FPS, buff_num=CAM_BUFF_NUM)
disp = display.Display()
cam.skip_frames(30)

print("[uv_tune] start")
print(f"[uv_tune] thresholds={UV_LAB_THRESHOLDS}")
print(f"[uv_tune] roi={ROI}")

frame = 0
sm_blob = 0.0
sm_tot = 0.0
time.fps_start()

while not app.need_exit():
    t0 = time.ticks_ms()
    img = cam.read()
    roi = clamp_roi(ROI, img.width(), img.height())

    if frame == 0:
        try:
            fmt = img.format()
        except Exception:
            fmt = "unknown"
        rgb, lab = read_rgb_lab(img, img.width() // 2, img.height() // 2)
        print(f"[uv_tune] frame_format={fmt}, center_rgb={rgb}, center_lab={lab}")

    t1 = time.ticks_ms()
    try:
        blobs = img.find_blobs(
            UV_LAB_THRESHOLDS,
            roi=roi,
            x_stride=X_STRIDE,
            y_stride=Y_STRIDE,
            area_threshold=MIN_AREA,
            pixels_threshold=MIN_PIXELS,
            merge=MERGE,
        )
    except Exception as exc:
        blobs = []
        if frame % PRINT_EVERY == 0:
            print(f"[uv_tune] find_blobs error: {exc}")
    t2 = time.ticks_ms()

    best = pick_best_blob(blobs)
    bright = find_brightest_sparse(img, roi)

    img.draw_rect(roi[0], roi[1], roi[2], roi[3], COLOR_ROI, thickness=1)

    if DRAW_ALL_BLOBS:
        for blob in blobs:
            x, y, w, h, pixels, cx, cy = blob_rect(blob)
            if w * h <= MAX_AREA:
                img.draw_rect(x, y, w, h, COLOR_BLOB, thickness=1)

    best_rgb = best_lab = None
    if best is not None:
        x, y, w, h, pixels, cx, cy = best
        img.draw_rect(x, y, w, h, COLOR_BEST, thickness=2)
        draw_cross(img, cx, cy, COLOR_BEST, size=10, thickness=2)
        best_rgb, best_lab = read_rgb_lab(img, cx, cy)

    if bright is not None:
        bx, by, brgb, blab, luma = bright
        draw_cross(img, bx, by, COLOR_BRIGHT, size=7, thickness=2)
    else:
        bx = by = luma = None
        brgb = blab = None

    fps = time.fps()
    img.draw_string(8, 8, f"blobs:{len(blobs)} fps:{fps:.1f} blob:{sm_blob:.1f}ms",
                    color=COLOR_TEXT, scale=1.0)
    if best is not None:
        img.draw_string(8, 26, f"best rgb:{best_rgb} lab:{best_lab}",
                        color=COLOR_BEST, scale=1.0)
    if bright is not None:
        img.draw_string(8, 44, f"bright rgb:{brgb} lab:{blab} y:{luma}",
                        color=COLOR_BRIGHT, scale=1.0)

    disp.show(img)
    t3 = time.ticks_ms()

    sm_blob = smooth_ms(sm_blob, time.ticks_diff(t1, t2))
    sm_tot = smooth_ms(sm_tot, time.ticks_diff(t0, t3))

    if frame % PRINT_EVERY == 0:
        print(f"[uv_tune] blobs={len(blobs)} best_rgb={best_rgb} best_lab={best_lab} "
              f"bright_rgb={brgb} bright_lab={blab} luma={luma} "
              f"blob_ms={sm_blob:.1f} total_ms={sm_tot:.1f}")

    frame += 1

print("[uv_tune] exit")
