# MaixCAM2 视觉项目 (2025 电赛 E 题自瞄)

## 项目概述
- 设备: MaixCAM2 (Sipeed)
- 系统: MaixPy (MicroPython + OpenCV)
- 目标: YOLO 检测靶面 + CV 提取同心圆 → 控制云台激光打圆
- 场景: 小车绕 1m×1m 方框行走, 云台实时跟踪 A4 靶面, 激光画同心圆

## 关键文件
- `main_cv.py` — **实机主程序**: YOLO + CV 状态机 + 周期重扫 + UART 通信
- `target_circle_detector.py` — **CV 核心模块 v8.2**: 内角点检测 + 透视画圆 + ROI级转换

## 运行模式

模式由 **STM32 通过 UART4 下发 0xC0 命令**切换（按键 PA0 循环，OLED 显示）：

| 字节 | 含义 |
|------|------|
| `0xC0 0x00` | SEARCH — 寻找目标, 找到后发送靶心 |
| `0xC0 0x01` | CENTER — 持续发送靶心坐标 |
| `0xC0 0x02` | CIRCLE6 — 周期重扫 CV + 发送半径6cm圆航点 |

## 技术决策
1. **检测内角点而非外角点** (v8 核心)
   - 黑胶带是"环", 用 RETR_CCOMP 取内轮廓(孔)
   - 内缘 = 干净黑白交界, 外缘受阴影/截断干扰
   - 内角点精确率 97.7% vs 外角点 67%
2. **ROI 级裁剪转换** (v8.1 性能优化)
   - 先 maix.image.crop() 小区域再 image2cv(), 拷贝量降 85%
   - 只在 CV 触发时转换, 不影响每帧 YOLO
3. **周期重扫** (v8.2 走车场景)
   - 每 15 帧 (~250ms) 重跑 CV 更新透视, trace_idx 不重置
   - 解决小车走动时视角变化导致圆变形
4. **warp 批量化** (v8.1 性能优化)
   - 5 圈 240 点合并成 1 次 perspectiveTransform 调用
5. **横竖方向自适应**
   - 量内框上边/左边长度, 自动选 WARP 尺寸 (横版/竖版)

## 图像格式转换 (关键 API)
- maix.image.Image → numpy: `image.image2cv(img, ensure_bgr=True, copy=True)`
- numpy → maix.image.Image: `image.cv2image(arr, bgr=True, copy=True)`
- maix.image 裁剪: `img.crop(x, y, w, h)` 返回新 Image

## UART 协议

### 靶心帧 (9字节)
```
[0xAA, XH, XL, YH, YL, SEQ, FLAGS, CSUM, 0x55]
FLAGS: bit0=目标丢失
```

### 圆圈航点帧 (10字节)
```
[0xBB, CIRCLE_ID, WP_H, WP_L, XH, XL, YH, YL, CSUM, 0x55]
CIRCLE_ID: 0-4 (2/4/6/8/10cm), WP: 采样点序号
```

### STM32 命令帧 (7字节) — MaixCAM2 接收
```
[0xC0, MODE, 0x00, 0x00, 0x00, CSUM, 0x55]
MODE: 0=SEARCH, 1=CENTER, 2=CIRCLE6
```

## 核心性能数据 (实机 MaixCAM2)
- YOLO 检测: ~3.5ms/帧
- CV 首次扫描: ~22ms
- CV 重扫: ~13ms
- 正常帧: 60fps, 重扫帧: ~45fps, 平均 ~55fps

## 现场部署步骤
1. 确认 YOLO 模型 `best.mud` 已部署到 `/root/models/`
2. 将 `target_circle_detector.py` 和 `main_cv.py` 上传到 MaixCAM2 根目录
3. MaixCAM2 开机自动运行 `main_cv.py`
4. 确认 UART4 连线 (A21-TX→PC11, A22-RX←PC10, 460800 baud)
5. 通过 STM32 按键 PA0 切换瞄准模式 (OLED 显示当前模式)
6. 调整 `RESCAN_INTERVAL` 适应车速 (车快→减小，车慢→增大)
