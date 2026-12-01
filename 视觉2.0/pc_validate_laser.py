# -*- coding: utf-8 -*-
"""Offline validator for the local-contrast laser detector in main.py."""

import argparse
from pathlib import Path

import cv2
import numpy as np


GRAY_MIN = 160.0
PURPLE_EXCESS_MIN = 8
RB_DIFF_MAX = 30
CONTRAST_MIN = 10.0
BLUR_SIGMA = 3.0
MIN_AREA = 2
MAX_AREA = 120
MAX_SIZE = 20
ACQUIRE_EXPAND = 0.20
ACQUIRE_MIN_PAD = 20


def clamp_roi(roi, image_width, image_height):
    x, y, width, height = roi
    x0 = max(0, int(x))
    y0 = max(0, int(y))
    x1 = min(image_width, int(x + width))
    y1 = min(image_height, int(y + height))
    return x0, y0, max(0, x1 - x0), max(0, y1 - y0)


def expand_roi(roi, image_width, image_height):
    x, y, width, height = roi
    pad_x = max(ACQUIRE_MIN_PAD, int(width * ACQUIRE_EXPAND))
    pad_y = max(ACQUIRE_MIN_PAD, int(height * ACQUIRE_EXPAND))
    return clamp_roi(
        (x - pad_x, y - pad_y,
         width + 2 * pad_x, height + 2 * pad_y),
        image_width, image_height,
    )


def distance_outside_roi(point, roi):
    point_x, point_y = point
    x, y, width, height = roi
    delta_x = max(x - point_x, 0.0, point_x - (x + width))
    delta_y = max(y - point_y, 0.0, point_y - (y + height))
    return (delta_x * delta_x + delta_y * delta_y) ** 0.5


def detect_laser(image_bgr, target_roi):
    image_height, image_width = image_bgr.shape[:2]
    search_roi = expand_roi(target_roi, image_width, image_height)
    offset_x, offset_y, width, height = search_roi
    crop = image_bgr[offset_y:offset_y + height,
                     offset_x:offset_x + width]

    blue = crop[:, :, 0].astype(np.int16)
    green = crop[:, :, 1].astype(np.int16)
    red = crop[:, :, 2].astype(np.int16)
    gray = (30 * red + 59 * green + 11 * blue).astype(np.float32) / 100.0
    local_gray = cv2.GaussianBlur(gray, (0, 0), BLUR_SIGMA)
    contrast = gray - local_gray
    purple_excess = np.minimum(red, blue) - green
    rb_difference = np.abs(red - blue)

    mask = (
        (gray >= GRAY_MIN) &
        (purple_excess >= PURPLE_EXCESS_MIN) &
        (rb_difference <= RB_DIFF_MAX) &
        (contrast >= CONTRAST_MIN)
    ).astype(np.uint8)

    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    candidates = []

    for label_id in range(1, count):
        box_x, box_y, box_width, box_height, area = stats[label_id]
        if area < MIN_AREA or area > MAX_AREA:
            continue
        if box_width > MAX_SIZE or box_height > MAX_SIZE:
            continue

        component = labels == label_id
        component_y, component_x = np.nonzero(component)
        weights = np.maximum(
            contrast[component] - CONTRAST_MIN + 1.0, 0.1)
        weight_sum = float(np.sum(weights))
        center_x = float(np.sum(component_x * weights) / weight_sum) + offset_x
        center_y = float(np.sum(component_y * weights) / weight_sum) + offset_y

        peak_contrast = float(np.max(contrast[component]))
        peak_gray = float(np.max(gray[component]))
        mean_gray = float(np.mean(gray[component]))
        mean_excess = max(0.0, float(np.mean(purple_excess[component])))

        score = (2.0 * peak_contrast + peak_gray + 0.5 * mean_gray +
                 float(area) + 0.5 * mean_excess)
        outside = distance_outside_roi((center_x, center_y), target_roi)
        if outside <= 0.0:
            score *= 1.5
        else:
            score /= 1.0 + 0.10 * outside

        candidates.append({
            "score": score,
            "center": (center_x, center_y),
            "box": (box_x + offset_x, box_y + offset_y,
                    box_width, box_height),
            "area": int(area),
            "peak_gray": peak_gray,
            "peak_contrast": peak_contrast,
            "mean_excess": mean_excess,
        })

    candidates.sort(key=lambda item: item["score"], reverse=True)
    return (candidates[0] if candidates else None), candidates, search_roi, mask


def load_image(path):
    data = np.fromfile(str(path), dtype=np.uint8)
    image_bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if image_bgr is None:
        raise RuntimeError("Cannot decode image: %s" % path)
    return image_bgr


def save_image(path, image_bgr):
    suffix = path.suffix if path.suffix else ".png"
    ok, encoded = cv2.imencode(suffix, image_bgr)
    if not ok:
        raise RuntimeError("Cannot encode output image: %s" % path)
    encoded.tofile(str(path))


def main():
    script_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "image", nargs="?",
        default=str(script_dir / "20260717103757.jpeg"),
    )
    parser.add_argument(
        "--roi", nargs=4, type=int, metavar=("X", "Y", "W", "H"),
        default=(222, 227, 102, 84),
        help="YOLO target ROI in the input image",
    )
    parser.add_argument(
        "--output", default=str(script_dir / "pc_laser_validation.png"),
    )
    args = parser.parse_args()

    input_path = Path(args.image)
    output_path = Path(args.output)
    image_bgr = load_image(input_path)
    target_roi = tuple(args.roi)
    best, candidates, search_roi, _ = detect_laser(image_bgr, target_roi)

    result = image_bgr.copy()
    search_x, search_y, search_width, search_height = search_roi
    target_x, target_y, target_width, target_height = target_roi
    cv2.rectangle(result, (search_x, search_y),
                  (search_x + search_width, search_y + search_height),
                  (255, 160, 0), 1)
    cv2.rectangle(result, (target_x, target_y),
                  (target_x + target_width, target_y + target_height),
                  (0, 0, 255), 2)

    for index, candidate in enumerate(candidates):
        center_x, center_y = candidate["center"]
        color = (255, 0, 255) if index == 0 else (0, 180, 255)
        cv2.circle(result, (round(center_x), round(center_y)),
                   7 if index == 0 else 3, color, 2)
        cv2.putText(result, "%.1f" % candidate["score"],
                    (round(center_x) + 5, round(center_y) - 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1,
                    cv2.LINE_AA)

    if best is None:
        print("No laser candidate found")
    else:
        print("selected center=(%.2f, %.2f) score=%.2f box=%s" %
              (best["center"][0], best["center"][1],
               best["score"], best["box"]))
    for index, candidate in enumerate(candidates):
        print("candidate[%d] center=(%.2f, %.2f) score=%.2f "
              "area=%d peakGray=%.1f contrast=%.1f excess=%.1f" %
              (index, candidate["center"][0], candidate["center"][1],
               candidate["score"], candidate["area"],
               candidate["peak_gray"], candidate["peak_contrast"],
               candidate["mean_excess"]))

    save_image(output_path, result)
    print("saved:", output_path)


if __name__ == "__main__":
    main()
