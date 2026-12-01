# -*- coding: utf-8 -*-
"""
MaixCAM2 靶面同心圆检测模块 v8 — 内角点定位 + 透视画圆

核心算法 (v8 关键改进: 直接检测【内角点】而非外角点):
  1. 从 YOLO 获取 Kuang bbox → 粗定位靶面区域
  2. OTSU 二值化 → 形态学闭运算
  3. RETR_CCOMP 取最大"孔"(= 黑胶带内缘 / 白色靶心区域边界)
     ※ 外缘受阴影/截断/纸边不齐干扰, 内缘是干净黑白交界, 且直接就是
       画同心圆要用的内框, 省掉"外框→内框换算"(那步假设胶带均匀, 有误差)
  4. approxPolyDP 逼近四边形 → 内框四角 (支持旋转/倾斜)
  5. 透视变换 → 在标准正视图上画同心圆 → 逆映射回原图
  6. 回退: 内轮廓失败 → 用 YOLO bbox 轴对齐 + 换算内框

适合 MaixCAM2 (OpenCV + MaixPy 混合使用)
"""

import math
import numpy as np
import cv2

try:
    from maix import image, time
    HAS_MAIX = True
except ImportError:
    HAS_MAIX = False


# ============================================================
# 靶面物理参数 (cm)
# ============================================================
A4_W_CM = 21.0
A4_H_CM = 29.7
TAPE_CM = 1.8                          # 黑胶带宽
INNER_W_CM = A4_W_CM - 2 * TAPE_CM     # 17.4
INNER_H_CM = A4_H_CM - 2 * TAPE_CM     # 26.1
CIRCLE_RADII_CM = [2.0, 4.0, 6.0, 8.0, 10.0]
CENTER_DOT_R_CM = 0.05

# 透视矫正输出参数 (px/cm)
PX_PER_CM = 20
WARP_W = int(INNER_W_CM * PX_PER_CM)   # 348
WARP_H = int(INNER_H_CM * PX_PER_CM)   # 522

# ============================================================
# 红色 LAB 阈值 (需现场校准!)
# ============================================================
RED_THRESHOLDS = [
    [25, 100,  15, 127,    0, 127],
    [25, 100,  15, 127, -128,  -5],
]

# ============================================================
# 四角排序
# ============================================================
def order_points(pts):
    """排序 [TL, TR, BR, BL]"""
    rect = np.zeros((4, 2), dtype=np.float32)
    s = pts.sum(axis=1)
    rect[0] = pts[np.argmin(s)]   # TL: x+y 最小
    rect[2] = pts[np.argmax(s)]   # BR: x+y 最大
    d = np.diff(pts, axis=1)
    rect[1] = pts[np.argmin(d)]   # TR: x-y 最小
    rect[3] = pts[np.argmax(d)]   # BL: x-y 最大
    return rect


# ============================================================
# 核心: 精确【内框】四角检测 (v8: 直接检测内缘)
# ============================================================
def find_black_frame_corners(img_bgr, yolo_bbox, max_margin=0.35):
    """
    在 YOLO bbox 邻域内检测黑胶带【内缘】四角 (支持旋转/倾斜).

    v8 算法 (相比 v7 的外角点 + 换算, 这里直接拿内角点当内框):
      1. 以 bbox 为中心, 取 margin 倍 ROI
      2. OTSU 二值化 (首选) / 自适应阈值 (备选)
      3. 形态学闭运算
      4. RETR_CCOMP 取轮廓层级: 外轮廓 = 胶带外缘, "孔" = 胶带内缘
      5. 取最大孔 → approxPolyDP 逼近四边形 → 内框四角
      6. 验证: 内框在 ROI 内、面积合理、离 YOLO 中心不过远

    Args:
        img_bgr:   numpy BGR 图像 (cv2)
        yolo_bbox: (x1,y1,x2,y2) YOLO 检测的 Kuang bbox
        max_margin: 最大 ROI 扩展系数

    Returns:
        corners: np.float32(4,2) [TL,TR,BR,BL] 内框四角
                 (失败则返回 YOLO bbox 换算的内框角点)
        is_precise: bool 是否成功检测到内缘四角
    """
    h, w = img_bgr.shape[:2]
    kx1, ky1, kx2, ky2 = map(int, yolo_bbox)
    yolo_cx = (kx1 + kx2) / 2
    yolo_cy = (ky1 + ky2) / 2
    yolo_kw = kx2 - kx1
    yolo_kh = ky2 - ky1

    # 灰度图 + 高斯模糊
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)

    # 多级 margin 尝试 (第一次 margin=0.30 通常就成功, 后面只在失败时兜底)
    for margin in [0.25, 0.35, 0.20, 0.50]:
        kw, kh = yolo_kw, yolo_kh
        rx1 = max(0, int(kx1 - kw * margin))
        ry1 = max(0, int(ky1 - kh * margin))
        rx2 = min(w, int(kx2 + kw * margin))
        ry2 = min(h, int(ky2 + kh * margin))
        roi = blur[ry1:ry2, rx1:rx2]
        if roi.shape[0] < 10 or roi.shape[1] < 10:
            continue
        full_area = roi.shape[0] * roi.shape[1]

        # OTSU (首选) + ADAPT (备选)
        for method, ks in [('OTSU', 5), ('OTSU', 7),
                           ('ADAPT', 5), ('ADAPT', 7)]:
            if method == 'OTSU':
                _, binary = cv2.threshold(roi, 0, 255,
                                          cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
            else:
                binary = cv2.adaptiveThreshold(
                    roi, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                    cv2.THRESH_BINARY_INV, 31, 5)

            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (ks, ks))
            closed = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel, iterations=2)

            # v8 关键: 用 RETR_CCOMP 拿层级, 找"孔"(内缘)
            contours, hierarchy = cv2.findContours(
                closed, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
            if not contours or hierarchy is None:
                continue
            hierarchy = hierarchy[0]
            outer = [contours[i] for i in range(len(contours)) if hierarchy[i][3] == -1]
            holes = [contours[i] for i in range(len(contours)) if hierarchy[i][3] != -1]
            if not outer:
                continue
            outer = sorted(outer, key=cv2.contourArea, reverse=True)
            outer0 = outer[0]

            # 候选内轮廓: 最大的若干个孔 (面积需达外轮廓 10% 以上)
            cand = [hh for hh in holes
                    if cv2.contourArea(hh) > 0.10 * cv2.contourArea(outer0)]
            cand = sorted(cand, key=cv2.contourArea, reverse=True)

            for cnt in cand[:5]:
                peri = cv2.arcLength(cnt, True)
                if peri < 10:
                    continue
                for af in [0.02, 0.03, 0.05, 0.08, 0.10, 0.12, 0.15]:
                    approx = cv2.approxPolyDP(cnt, af * peri, True)
                    if len(approx) == 4 and cv2.isContourConvex(approx):
                        corners_local = approx.reshape(4, 2).astype(np.float32)
                        corners_local = order_points(corners_local)

                        # 验证1: 四点不重叠
                        pts_set = set(tuple(p) for p in
                                      corners_local.round().astype(int))
                        if len(pts_set) < 4:
                            continue

                        # 验证2: 各边足够长 (内框不应太小)
                        edges = [np.linalg.norm(
                                    corners_local[i] - corners_local[(i + 1) % 4])
                                 for i in range(4)]
                        min_edge = (roi.shape[0] + roi.shape[1]) * 0.05
                        if any(e < min_edge for e in edges):
                            continue

                        # 验证3: 面积占 ROI 合理 (内框应是大孔)
                        ar = cv2.contourArea(cnt) / full_area
                        if ar < 0.10 or ar > 0.90:
                            continue

                        corners_global = corners_local + np.float32([rx1, ry1])

                        # 验证4: 内框中心离 YOLO 中心不过远
                        cx_m = np.mean(corners_global[:, 0])
                        cy_m = np.mean(corners_global[:, 1])
                        if (abs(cx_m - yolo_cx) > yolo_kw * 0.6 or
                            abs(cy_m - yolo_cy) > yolo_kh * 0.6):
                            continue

                        return corners_global, True

    # 失败 → 用 YOLO bbox 换算内框 (轴对齐) 作为保底
    rw = INNER_W_CM / A4_W_CM
    rh = INNER_H_CM / A4_H_CM
    ix1 = kx1 + yolo_kw * (1 - rw) / 2
    iy1 = ky1 + yolo_kh * (1 - rh) / 2
    ix2 = kx2 - yolo_kw * (1 - rw) / 2
    iy2 = ky2 - yolo_kh * (1 - rh) / 2
    return np.float32([[ix1, iy1], [ix2, iy1],
                       [ix2, iy2], [ix1, iy2]]), False


# ============================================================
# 外框 → 内框 (v7 遗留, 仅在 analyze_target 需要外框显示时用)
# ============================================================
def outer_to_inner_corners(outer_corners):
    """从外框四角计算内框四角 (扣除黑胶带宽度)"""
    tl, tr, br, bl = outer_corners
    top_vec = tr - tl
    left_vec = bl - tl
    bot_vec = br - bl
    right_vec = tr - br
    rw = INNER_W_CM / A4_W_CM  # 0.8286
    rh = INNER_H_CM / A4_H_CM  # 0.8788

    inner = np.zeros((4, 2), dtype=np.float32)
    inner[0] = tl + top_vec * (1 - rw) / 2 + left_vec * (1 - rh) / 2
    inner[1] = tr - top_vec * (1 - rw) / 2 + right_vec * (1 - rh) / 2
    inner[2] = br - bot_vec * (1 - rw) / 2 - right_vec * (1 - rh) / 2
    inner[3] = bl + bot_vec * (1 - rw) / 2 - left_vec * (1 - rh) / 2
    return inner


# ============================================================
# 完整分析: 输入原图 → 输出圆的像素坐标
# ============================================================
def analyze_target(img_bgr, yolo_bbox):
    """
    靶面完整分析.

    Args:
        img_bgr:   numpy.ndarray (BGR)
        yolo_bbox: (x1,y1,x2,y2) YOLO Kuang bbox

    Returns:
        result dict:
          success: bool
          frame_corners: (4,2) 内框四角 (像素) [v8: 直接检测内缘]
          inner_corners: (4,2) 内框四角 (像素) [同上, 画圆依据]
          center_px: (cx,cy) 靶心像素坐标
          circles_px: [{r_cm,r_px,center_warp,line_points,angle_deg}, ...]
          is_precise: bool
          timing_ms: {...}
    """
    import time as _time
    t0 = _time.time()
    timing = {}

    h, w = img_bgr.shape[:2]

    # --- 1. 内缘四角 (v8: 直接检测内框, 无需外框换算) ---
    t1 = _time.time()
    inner_corners, is_precise = find_black_frame_corners(img_bgr, yolo_bbox)
    timing['corner_detect'] = (_time.time() - t1) * 1000

    # frame_corners 即内框 (向后兼容字段名)
    frame_corners = inner_corners
    timing['inner_calc'] = 0.0

    # --- 2. 中心 ---
    cx = int(np.mean(inner_corners[:, 0]))
    cy = int(np.mean(inner_corners[:, 1]))
    center_px = (cx, cy)

    # --- 4. 透视矫正 → 在标准正视图上生成同心圆 → 逆映射回原图 ---
    # 自动判断 A4 横竖方向: 量内框上边(TL→TR)和左边(TL→BL)的长度,
    # 上边>左边 = 横版(长边水平), 上边<左边 = 竖版(长边垂直).
    # WARP 宽必须对应上边物理尺寸, 高对应左边, 否则圆会被压扁.
    t3 = _time.time()
    tl, tr, br, bl = inner_corners
    top_len = np.linalg.norm(tr - tl)     # 上边像素长
    left_len = np.linalg.norm(bl - tl)    # 左边像素长
    if top_len > left_len:
        # 横版: 上边=26.1cm(长), 左边=17.4cm(短)
        warp_w, warp_h = int(INNER_H_CM * PX_PER_CM), int(INNER_W_CM * PX_PER_CM)
    else:
        # 竖版: 上边=17.4cm(短), 左边=26.1cm(长)
        warp_w, warp_h = WARP_W, WARP_H
    dst_pts = np.float32([[0, 0], [warp_w - 1, 0],
                          [warp_w - 1, warp_h - 1], [0, warp_h - 1]])
    M_inv = cv2.getPerspectiveTransform(dst_pts, inner_corners)
    wcx, wcy = warp_w // 2, warp_h // 2

    # 生成同心圆点 — 性能优化: 固定48点/圈, 5圈合并成1次 perspectiveTransform
    # (实机实测: 旧版1257点×5次调用=52ms, 新版240点×1次调用≈10ms)
    N_PTS_PER_CIRCLE = 48
    angles = np.linspace(0, 2 * np.pi, N_PTS_PER_CIRCLE, endpoint=False)
    cos_a = np.cos(angles)
    sin_a = np.sin(angles)

    all_pts_w = []     # 所有圆的点拼成一个大数组, 一次性变换
    circle_ranges = []  # 记录每个圆在大数组中的起止索引
    idx = 0
    for r_cm in CIRCLE_RADII_CM:
        r_px = int(r_cm * PX_PER_CM)
        pts_w = np.float32(np.column_stack([wcx + r_px * cos_a,
                                             wcy + r_px * sin_a]))
        all_pts_w.append(pts_w)
        circle_ranges.append((idx, idx + N_PTS_PER_CIRCLE))
        idx += N_PTS_PER_CIRCLE

    # 合并: 240 个点, 1 次 perspectiveTransform (而非 5 次)
    all_pts_w = np.vstack(all_pts_w).reshape(-1, 1, 2)
    all_pts_orig = cv2.perspectiveTransform(all_pts_w, M_inv)
    all_pts_orig = all_pts_orig.reshape(-1, 2).astype(np.int32)

    circles_px = []
    for i, r_cm in enumerate(CIRCLE_RADII_CM):
        s, e = circle_ranges[i]
        circles_px.append({
            'r_cm': r_cm,
            'r_px': int(r_cm * PX_PER_CM),
            'center_warp': (wcx, wcy),
            'line_points': all_pts_orig[s:e],  # 原始图像上的线段点
            'angle_deg': 0.0,
        })

    timing['warp_circles'] = (_time.time() - t3) * 1000
    timing['total'] = (_time.time() - t0) * 1000

    return {
        'success': True,
        'frame_corners': frame_corners,
        'inner_corners': inner_corners,
        'center_px': center_px,
        'circles_px': circles_px,
        'is_precise': is_precise,
        'timing_ms': {k: round(v, 1) for k, v in timing.items()},
    }


# ============================================================
# 轨迹生成
# ============================================================
def generate_traces(circles_cm, num_points=36):
    """
    为每个圆生成激光追踪轨迹点 (厘米坐标).

    Returns:
        traces: {r_cm: [(x_cm,y_cm),...], ...}
    """
    traces = {}
    for circle in circles_cm:
        r_cm = circle['r_cm']
        cx = circle.get('cx_cm', 0.0)
        cy = circle.get('cy_cm', 0.0)
        waypoints = []
        for i in range(num_points):
            angle = 2 * math.pi * i / num_points
            waypoints.append((
                round(cx + r_cm * math.cos(angle), 3),
                round(cy + r_cm * math.sin(angle), 3),
            ))
        waypoints.append(waypoints[0])
        traces[r_cm] = waypoints
    return traces


# ============================================================
# main_cv.py 集成接口 (v8 新增)
# ============================================================
# 每圈激光打点采样数 (从 v8 的 ~400 点降采样, 平衡平滑度与发送量)
# 48 点/圈: 5 圈共 240 点, 2 点/帧时 120 帧 (~1s @120fps) 打完
TRACE_POINTS_PER_CIRCLE = 48

# ROI 外扩系数: 覆盖 find_black_frame_corners 内部最大 margin (0.50) +
# 余量, 保证裁剪后的小图里黑框完整, 内部多级 margin 不会越界.
ROI_MARGIN = 0.55


def _maix_to_numpy(img):
    """
    统一图像格式: 接受 maix.image.Image 或 numpy.ndarray, 返回 numpy BGR.

    实机 (MaixCAM2): img 是 maix.image.Image → image.image2cv 转 BGR
    PC 端:           img 是 numpy.ndarray → 原样返回
    """
    # 鸭子类型: numpy 有 shape/dtype
    if hasattr(img, 'dtype') and hasattr(img, 'shape'):
        return img
    # maix.image.Image → numpy BGR (copy=True 保证后续持有安全)
    if HAS_MAIX:
        return image.image2cv(img, ensure_bgr=True, copy=True)
    raise TypeError("不支持的图像类型: %s (需要 numpy.ndarray 或 maix.image.Image)" % type(img))


def analyze_target_full(img, roi, use_opencv=True):
    """
    main_cv.py 的 CV 分析入口 (兼容旧接口名).

    性能优化 (v8.1): ROI 级裁剪转换.
      不再把整张 640×480 图转 numpy (拷贝 0.9MB), 而是先在 maix.image
      上裁出黑框周围的小区域 (YOLO bbox + 55% margin), 只转这个小区域.
      拷贝量降低 ~85%, 实机 image2cv 耗时从 ~30ms 降到 ~5ms.

    与 analyze_target 的区别:
      - img 接受 maix.image.Image (实机) 或 numpy BGR (PC)
      - roi 接受 [x, y, w, h] (YOLO 原始格式), 内部转成 bbox
      - 只转换/处理 ROI 小图, 结果坐标映射回全图
      - 额外生成 traces: 每圈 TRACE_POINTS_PER_CIRCLE 个相对靶心的像素偏移

    Args:
        img:        maix.image.Image 或 numpy.ndarray(BGR)
        roi:        [x, y, w, h] YOLO 检测的 Kuang 矩形
        use_opencv: 占位参数 (兼容旧接口, 恒用 OpenCV)

    Returns:
        result dict (含 success / frame_corners / inner_corners / center_px /
                     circles_px / traces / is_precise / timing_ms)
    """
    import time as _time
    t_conv0 = _time.time()

    x, y, w, h = int(roi[0]), int(roi[1]), int(roi[2]), int(roi[3])

    # --- ROI 级裁剪: 在 maix/numpy 上裁小区域, 只转换/处理这部分 ---
    mx = int(w * ROI_MARGIN)
    my = int(h * ROI_MARGIN)
    # 全图尺寸 (numpy 用 shape, maix.image 用 width()/height())
    if hasattr(img, 'dtype') and hasattr(img, 'shape'):
        full_h, full_w = img.shape[:2]
    else:
        full_w, full_h = img.width(), img.height()

    cx1 = max(0, x - mx)
    cy1 = max(0, y - my)
    cx2 = min(full_w, x + w + mx)
    cy2 = min(full_h, y + h + my)
    crop_w = cx2 - cx1
    crop_h = cy2 - cy1

    # 裁剪 (maix.image.Image.crop 返回新图; numpy 直接切片)
    if hasattr(img, 'dtype') and hasattr(img, 'shape'):
        crop_np = img[cy1:cy2, cx1:cx2]
    elif HAS_MAIX:
        crop_maix = img.crop(cx1, cy1, crop_w, crop_h)
        crop_np = image.image2cv(crop_maix, ensure_bgr=True, copy=True)
    else:
        raise TypeError("不支持的图像类型")

    # ROI 在裁剪图中的局部坐标 (供 analyze_target 用)
    local_bbox = (x - cx1, y - cy1, x + w - cx1, y + h - cy1)

    t_conv1 = _time.time()
    result = analyze_target(crop_np, local_bbox)

    # --- 坐标映射回全图: 所有像素坐标 + (cx1, cy1) ---
    ox, oy = float(cx1), float(cy1)
    if result['success']:
        result['frame_corners'] = result['frame_corners'] + np.float32([ox, oy])
        result['inner_corners'] = result['inner_corners'] + np.float32([ox, oy])
        ccx, ccy = result['center_px']
        result['center_px'] = (ccx + cx1, ccy + cy1)
        for circle in result['circles_px']:
            circle['line_points'] = circle['line_points'] + np.int32([cx1, cy1])

    # 补记图像转换耗时
    conv_ms = (t_conv1 - t_conv0) * 1000
    result['timing_ms']['img_convert'] = round(conv_ms, 1)
    result['timing_ms']['total'] = round(result['timing_ms']['total'] + conv_ms, 1)

    # --- 生成 traces: 每圈采样 N 个相对靶心的像素偏移, 供 STM32 打圆 ---
    traces = {}
    if result['success']:
        ccx, ccy = result['center_px']
        for circle in result['circles_px']:
            r_cm = circle['r_cm']
            pts = circle['line_points']      # 全图像素 (n,2) int32
            n = len(pts)
            if n == 0:
                traces[r_cm] = []
                continue
            # 等角度降采样到 TRACE_POINTS_PER_CIRCLE 个点
            idxs = np.linspace(0, n, TRACE_POINTS_PER_CIRCLE, endpoint=False).astype(int)
            idxs = np.clip(idxs, 0, n - 1)
            sampled = pts[idxs]
            # 转成相对靶心的带符号偏移 (供 int16 串口发送)
            offsets = [(int(p[0] - ccx), int(p[1] - ccy)) for p in sampled]
            traces[r_cm] = offsets
    result['traces'] = traces
    return result


def draw_detection_result(img_maix, result):
    """
    在 maix.image.Image 上绘制 v8 检测结果 (调试显示用).

    绘制内容:
      - 绿色实心圆 + 连线: 内框四角
      - 绿色文字: 四角坐标 TL/TR/BR/BL
      - 黄色十字 + 文字: 靶心坐标 C(x,y)
      - 5 色多边形连线: 同心圆 (透视矫正后)
      - 彩色小圆点: 每个圆的采样轨迹点 (waypoints)
      - 彩色文字标签: R=2/4/6/8/10cm
      - 左上角信息栏: 检测方式、倾斜角、耗时

    Args:
        img_maix: maix.image.Image (将被原地绘制)
        result:   analyze_target_full / analyze_target 的返回值
    """
    if not result or not result.get('success'):
        return

    # 颜色: MaixPy C 层需要 image.Color 对象, 不能用裸 tuple
    if HAS_MAIX:
        GREEN  = image.COLOR_GREEN
        YELLOW = image.COLOR_YELLOW
        WHITE  = image.COLOR_WHITE
        RED    = image.COLOR_RED
        # 自定义色: 橙 / 紫 / 青 (MaixPy 没有预定义, 用 from_rgb 创建)
        ORANGE = image.Color.from_rgb(255, 150, 0)
        PURPLE = image.Color.from_rgb(200, 0, 200)
        CYAN2  = image.Color.from_rgb(0, 180, 180)
        GREEN2 = image.Color.from_rgb(0, 200, 100)
    else:
        GREEN  = (0, 255, 0)
        YELLOW = (0, 255, 255)
        WHITE  = (255, 255, 255)
        RED    = (255, 0, 0)
        ORANGE = (0, 150, 255)
        PURPLE = (200, 0, 200)
        CYAN2  = (0, 180, 180)
        GREEN2 = (0, 200, 100)

    circle_colors = [RED, GREEN2, ORANGE, PURPLE, CYAN2]
    circle_labels = ["R=2cm", "R=4cm", "R=6cm", "R=8cm", "R=10cm"]

    fc = result['frame_corners'].astype(int)
    ccx, ccy = result['center_px']
    ccx, ccy = int(ccx), int(ccy)

    # ====== 1. 内框四角 (绿色实心圆 + 连线) ======
    corner_names = ["TL", "TR", "BR", "BL"]
    for i in range(4):
        x1, y1 = int(fc[i][0]), int(fc[i][1])
        x2, y2 = int(fc[(i + 1) % 4][0]), int(fc[(i + 1) % 4][1])

        # 连线
        img_maix.draw_line(x1, y1, x2, y2, color=GREEN, thickness=2)
        # 角点 (实心圆)
        img_maix.draw_circle(x1, y1, 6, color=GREEN, thickness=-1)
        img_maix.draw_circle(x1, y1, 10, color=WHITE, thickness=2)

        # 角点坐标文字 (偏移到角点外侧)
        label = "%s(%d,%d)" % (corner_names[i], x1, y1)
        # 根据角点位置决定文字偏移方向
        dx = 12 if i in (0, 3) else -12  # TL/BL 右边, TR/BR 左边
        dy = -8 if i in (0, 1) else 12   # TL/TR 上方, BL/BR 下方
        img_maix.draw_string(x1 + dx, y1 + dy, label, color=GREEN, scale=0.6)

    # ====== 2. 靶心 (黄色十字 + 文字) ======
    cross_sz = 12
    img_maix.draw_line(ccx - cross_sz, ccy, ccx + cross_sz, ccy, color=YELLOW, thickness=2)
    img_maix.draw_line(ccx, ccy - cross_sz, ccx, ccy + cross_sz, color=YELLOW, thickness=2)
    img_maix.draw_circle(ccx, ccy, 4, color=YELLOW, thickness=-1)
    img_maix.draw_string(ccx + 16, ccy - 6, "C(%d,%d)" % (ccx, ccy),
                         color=YELLOW, scale=0.7)

    # ====== 3. 同心圆 + 轨迹点 + 标签 ======
    for ci, circle in enumerate(result['circles_px']):
        col = circle_colors[ci % len(circle_colors)]
        pts = circle['line_points']  # (N,2) int32

        # 3a) 画圆 (多边形连线)
        for j in range(len(pts) - 1):
            img_maix.draw_line(int(pts[j][0]), int(pts[j][1]),
                               int(pts[j + 1][0]), int(pts[j + 1][1]),
                               color=col, thickness=2)
        img_maix.draw_line(int(pts[-1][0]), int(pts[-1][1]),
                           int(pts[0][0]), int(pts[0][1]),
                           color=col, thickness=2)

        # 3b) 轨迹采样点 (小圆点, 每8个点画一个)
        for j in range(0, len(pts), 8):
            img_maix.draw_circle(int(pts[j][0]), int(pts[j][1]),
                                2, color=col, thickness=-1)

        # 3c) 圆半径标签 (画在圆上半部分)
        label_j = len(pts) // 6
        lx, ly = int(pts[label_j][0]), int(pts[label_j][1])
        img_maix.draw_string(lx + 4, ly - 8, circle_labels[ci],
                             color=col, scale=0.6)

    # ====== 4. 左上角信息栏 ======
    info_y = 10
    # 检测方式
    method = "Precise inner-corners" if result.get('is_precise') else "YOLO bbox fallback"
    img_maix.draw_string(10, info_y, method, color=WHITE, scale=0.7)
    info_y += 16

    # 倾斜角
    fc2 = result['frame_corners']
    angle = math.atan2(fc2[1][1] - fc2[0][1], fc2[1][0] - fc2[0][0]) * 180 / math.pi
    if abs(angle) > 0.5:
        img_maix.draw_string(10, info_y, "Tilt: %.1f deg" % angle, color=WHITE, scale=0.6)
        info_y += 14

    # 耗时
    t = result.get('timing_ms', {}).get('total', 0)
    img_maix.draw_string(10, info_y, "CV time: %.0f ms" % t, color=WHITE, scale=0.6)
    info_y += 14

    # 内框尺寸
    edges = [math.hypot(fc2[i][0] - fc2[(i+1)%4][0], fc2[i][1] - fc2[(i+1)%4][1])
             for i in range(4)]
    w_px = int((edges[0] + edges[2]) / 2)
    h_px = int((edges[1] + edges[3]) / 2)
    img_maix.draw_string(10, info_y, "Inner: %dx%d px" % (w_px, h_px),
                         color=WHITE, scale=0.6)

    # ====== 5. 轨迹预览 (黄色虚线), 仅显示第一个圆的前几个点, 避免画面太乱 ======
    traces = result.get('traces', {})
    shown = False
    for r_cm in sorted(traces.keys()):
        waypoints = traces[r_cm]
        if not waypoints:
            continue
        for idx, (dx, dy) in enumerate(waypoints[:12]):  # 只画前12个点
            wx = int(ccx + dx)
            wy = int(ccy + dy)
            if not shown and idx == 0:
                img_maix.draw_circle(wx, wy, 3, color=YELLOW, thickness=-1)
            shown = True
        break  # 只显示最内圈


# ============================================================
# PC 端验证入口
# ============================================================
if __name__ == "__main__":
    import cv2
    import numpy as np
    import os, sys, glob, re, random

    print("=" * 60)
    print("[TEST] target_circle_detector v3 - 精确四角 + 透视画圆")
    print("=" * 60)

    # 加载模型做 YOLO 检测
    ULTRA_PATH = r"E:\deeplearning\ultralytics-8.3.163"
    sys.path.insert(0, ULTRA_PATH)
    os.chdir(ULTRA_PATH)
    from ultralytics import YOLO
    os.chdir(r"E:\ZCODE\maixcam2视觉")

    model = YOLO(os.path.join(ULTRA_PATH,
                r"runs\detect\train3\weights\best.pt"))

    # 加载 GT
    gt_map = {}
    for xf in glob.glob("视觉素材/xml/*.xml"):
        with open(xf, 'r', encoding='utf-8') as f:
            xml_c = f.read()
        fn = re.search(r"<filename>(.+?)</filename>", xml_c)
        bk = re.search(r"<name>Kuang</name>.*?<bndbox>.*?<xmin>(\d+)</xmin>.*?"
                       r"<ymin>(\d+)</ymin>.*?<xmax>(\d+)</xmax>.*?"
                       r"<ymax>(\d+)</ymax>.*?</bndbox>", xml_c, re.DOTALL)
        if fn and bk:
            gt_map[fn.group(1)] = (int(bk.group(1)), int(bk.group(2)),
                                   int(bk.group(3)), int(bk.group(4)))

    print(f"已加载 {len(gt_map)} 个GT标注\n")

    all_imgs = sorted(glob.glob("视觉素材/images/*.jpg"))
    random.seed(42)
    test_imgs = random.sample(all_imgs, min(12, len(all_imgs)))

    ok = 0
    precise = 0
    for img_path in test_imgs:
        fname = os.path.basename(img_path)
        img = cv2.imdecode(np.fromfile(img_path, dtype=np.uint8),
                           cv2.IMREAD_COLOR)
        if img is None:
            continue

        # YOLO 检测
        results = model(img_path, conf=0.3, iou=0.45, verbose=False)
        boxes = results[0].boxes
        if boxes is None or len(boxes) == 0:
            print(f"  {fname}: YOLO未检测到目标")
            continue

        cls_ids = boxes.cls.cpu().numpy()
        confs = boxes.conf.cpu().numpy()
        xyxy = boxes.xyxy.cpu().numpy()
        kuang = [(confs[i], xyxy[i]) for i in range(len(cls_ids)) if cls_ids[i] == 0]
        if not kuang:
            continue
        kuang.sort(key=lambda x: x[0], reverse=True)
        _, bbox = kuang[0]
        kx1, ky1, kx2, ky2 = map(int, bbox)

        # 分析
        result = analyze_target(img, (kx1, ky1, kx2, ky2))

        if result['success']:
            ok += 1
            if result['is_precise']:
                precise += 1
            angle = 0
            co = result['frame_corners']
            if result['is_precise']:
                angle = np.arctan2(co[1][1] - co[0][1],
                                  co[1][0] - co[0][0]) * 180 / np.pi
            print(f"  {'✓' if result['is_precise'] else '△'} {fname}: "
                  f"angle={angle:.1f}° "
                  f"TL=({co[0][0]:.0f},{co[0][1]:.0f}) "
                  f"TR=({co[1][0]:.0f},{co[1][1]:.0f}) "
                  f"BR=({co[2][0]:.0f},{co[2][1]:.0f}) "
                  f"BL=({co[3][0]:.0f},{co[3][1]:.0f}) "
                  f"t={result['timing_ms']['total']:.0f}ms")

    print(f"\n[DONE] {ok}/{len(test_imgs)} 成功, "
          f"{precise}/{ok} 精确四角检测")
