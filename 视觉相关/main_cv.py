# -*- coding: utf-8 -*-
"""
MaixCAM2 综合脚本: YOLO 目标检测 + CV 圆圈检测 + 激光追踪 (2025 电赛 E 题)

功能流程:
  1. YOLO 实时检测靶面 ("Kuang") → 获取 ROI
  2. 触发条件满足时 → 运行 CV 圆圈检测 (仅一次, 非每帧)
  3. 提取靶心 + 5 个同心圆 (2/4/6/8/10 cm) 的精确位置
  4. 生成激光打圆轨迹 → 通过 UART4 或 Wi-Fi UDP 网关发送给 STM32

运行模式 (STM32 按键通过 UART4 下发 0xC0 命令切换):
  - SEARCH  : 丢失/寻找目标, 找到后发送靶心
  - CENTER  : 持续发送靶心坐标
  - CIRCLE6 : 周期重扫 CV, 按设定时长发送半径6cm圆航点

UART 协议 (扩展版):
  普通目标跟踪帧 (9字节, 与原协议兼容):
    [0xAA, X_H, X_L, Y_H, Y_L, SEQ, FLAGS, CSUM, 0x55]

  圆圈追踪帧 (10字节):
    [0xBB, CIRCLE_ID, WAYPOINT_H, WAYPOINT_L, X_H, X_L, Y_H, Y_L, CSUM, 0x55]
    - CIRCLE_ID: 0-4 对应 r=2/4/6/8/10 cm
    - WAYPOINT: 当前采样点序号 (0-359, 360=一圈结束)
    - (X,Y): 采样点相对于靶心的像素坐标 (有符号, 16 位)

触发方式:
  - 硬件按键 (GPIO): 如按下 A23 按键触发扫描
  - 自动触发: YOLO 连续 N 帧检测到目标后自动触发一次分析
"""

from maix import camera, display, image, nn, app, time, uart, pinmap, sys, err
from struct import pack
import math
import gc
import numpy as np
import socket

try:
    from maix import network
except Exception:
    network = None

# 尝试导入圆圈检测模块 (PC 端无 maix 时该导入会失败, 但不影响 PC 测试)
HAS_CV_MODULE = True
CIRCLE_RADII_CM = [2.0, 4.0, 6.0, 8.0, 10.0]  # 默认值

try:
    from target_circle_detector import (
        analyze_target_full,
        draw_detection_result,
        CIRCLE_RADII_CM as _CIRCLE_RADII_CM,
    )
    CIRCLE_RADII_CM = _CIRCLE_RADII_CM
    HAS_CV_MODULE = True
    print("[+] CV circle detector module loaded (v8 inner-corners)")
except ImportError as e:
    print(f"[!] CV circle detector module NOT loaded: {e}")
    print("[!] 请将 target_circle_detector.py 放在同目录下 (仅在 MaixCAM2 上需要)")
except Exception as e:
    print(f"[!] CV module import warning (may be on PC for testing): {e}")

# ==================== 运行配置 ====================
MODE_SEARCH = 0
MODE_CENTER = 1
MODE_CIRCLE6 = 2
MODE_NAMES = {
    MODE_SEARCH: "SEARCH",
    MODE_CENTER: "CENTER",
    MODE_CIRCLE6: "CIRCLE6",
}
current_mode = MODE_CENTER
circle_duration_ms = 20000   # STM32 0xC0 可下发修改; 默认20s画1圈

# ---- YOLO 配置 ----
MODEL_PATH = "/root/models/best.mud"
CONF_TH = 0.5
IOU_TH  = 0.45
LOST_CONFIRM = 3

# ---- 显示 ----
DISPLAY = True            # 调试阶段打开显示
DRAW_BOX   = True
DRAW_CROSS = True
DRAW_COORD = True
SHOW_TIMING = True
DRAW_DEBUG  = True

# ---- 摄像头 ----
CAM_FPS = 120
CAM_BUFF_NUM = 1

# ---- STM32 通信链路 ----
# "udp": MaixCAM2 Wi-Fi UDP -> ESP32-S3 -> STM32 UART4
# "uart": MaixCAM2 UART4 直连 STM32 UART4
LINK_MODE = "udp"

# UDP 网关参数: ESP32-S3 开 AP，MaixCAM2 作为 STA 连接
WIFI_CONNECT_IN_SCRIPT = True
WIFI_SSID = "Robot_Link"
WIFI_PASSWORD = "12345678"
WIFI_CONNECT_TIMEOUT_S = 15
ESP32_UDP_IP = "192.168.4.1"
ESP32_WIFI_GATEWAY = "192.168.4.1"
ESP32_WIFI_IP_PREFIX = "192.168.4."
ESP32_UDP_PORT = 5005
MAIX_UDP_PORT = 5006
UDP_HELLO_PERIOD_MS = 500

# UART 直连参数
UART_BAUDRATE = 460800
UART_DEVICE = "/dev/ttyS4" if sys.device_id() == "maixcam2" else "/dev/ttyS0"

# ---- CV 分析触发 ----
AUTO_SCAN_DELAY = 30      # YOLO 检测到目标后, 延迟 N 帧再触发 CV 分析
                           # (等待云台稳定, 画面清晰)

# ---- 周期重扫 (小车走动时视角变化, 需要定期更新透视) ----
# 每 RESCAN_INTERVAL 帧重新跑一次 CV (22ms), 更新内框四角 + 重算圆点偏移
# trace_idx 不重置 (圆画到哪继续画), 只更新坐标 → 无缝衔接
RESCAN_INTERVAL = 15       # 15 帧 ≈ 250ms @60fps, 走车场景够用

# ---- 激光追踪 ----
TRACE_CIRCLE_ORDER = [6]  # E题发挥(3): 只画半径6cm红色圆


# ---- 颜色 ----
COLOR_BOX     = image.COLOR_RED
COLOR_CROSS   = image.COLOR_YELLOW
COLOR_TEXT    = image.COLOR_WHITE
COLOR_FPS     = image.COLOR_GREEN
COLOR_TIME    = image.COLOR_BLUE


# ==================== 初始化 ====================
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
print(f"[+] start (display={'ON' if DISPLAY else 'OFF'}, mode={MODE_NAMES[current_mode]})")


# ---- STM32 通信链路 ----
class UdpVisionLink:
    """让 UDP socket 提供 write/read/available 接口，兼容原串口调用点."""

    def __init__(self, remote_ip, remote_port, local_port):
        self.remote = (remote_ip, remote_port)
        self.local_port = local_port
        self.rx_buf = bytearray()
        self.last_hello_ms = 0
        self.last_error_ms = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        except Exception:
            pass
        self.sock.bind(("0.0.0.0", local_port))
        try:
            self.sock.setblocking(False)
        except Exception:
            self.sock.settimeout(0)
        self._send_hello()
        print(f"[+] UDP link ready: local=0.0.0.0:{local_port} -> "
              f"{remote_ip}:{remote_port}")

    def _send_hello(self):
        try:
            self.sock.sendto(b"\xE0MAIX", self.remote)
            self.last_hello_ms = time.ticks_ms()
        except Exception as e:
            now = time.ticks_ms()
            if time.ticks_diff(self.last_error_ms, now) > 2000:
                self.last_error_ms = now
                print(f"[!] UDP hello failed: {e}")

    def _service(self):
        now = time.ticks_ms()
        if time.ticks_diff(self.last_hello_ms, now) >= UDP_HELLO_PERIOD_MS:
            self._send_hello()

        for _ in range(4):
            try:
                data, _ = self.sock.recvfrom(128)
            except Exception:
                break
            if data:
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
        try:
            return self.sock.sendto(data, self.remote)
        except Exception as e:
            print(f"[!] UDP send failed: {e}")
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


def wifi_is_esp32_link(wlan):
    ip = wifi_text(wlan.get_ip()) if wlan.is_connected() else ""
    ssid = read_wifi_ssid(wlan)
    gateway = read_wifi_gateway(wlan)
    print(f"[i] Wi-Fi current: ssid={ssid or '<unknown>'} "
          f"ip={ip or '<none>'} gw={gateway or '<none>'}")
    ip_ok = ip.startswith(ESP32_WIFI_IP_PREFIX)
    gateway_ok = gateway == ESP32_WIFI_GATEWAY
    ssid_ok = (ssid == WIFI_SSID) or (not ssid and ip_ok and gateway_ok)
    return ssid_ok and ip_ok and gateway_ok


def ensure_wifi_connected():
    if not WIFI_CONNECT_IN_SCRIPT:
        print("[i] Wi-Fi auto connect disabled; use current network settings")
        return True
    if network is None:
        print("[!] maix.network unavailable; please connect MaixCAM2 to "
              f"{WIFI_SSID} manually")
        return False

    try:
        wlan = network.wifi.Wifi()
        if wlan.is_connected():
            if wifi_is_esp32_link(wlan):
                print(f"[+] Wi-Fi already on ESP32-S3 AP: "
                      f"ip={wifi_text(wlan.get_ip())}")
                return True
            print(f"[i] switching Wi-Fi to {WIFI_SSID}")
            try:
                wlan.disconnect()
            except Exception:
                pass

        print(f"[+] connecting Wi-Fi SSID={WIFI_SSID} ...")
        wlan.connect(WIFI_SSID, WIFI_PASSWORD, wait=True,
                     timeout=WIFI_CONNECT_TIMEOUT_S)
        if wlan.is_connected() and wifi_is_esp32_link(wlan):
            print(f"[+] Wi-Fi connected to {WIFI_SSID}: "
                  f"ip={wifi_text(wlan.get_ip())}")
            return True
        print("[!] Wi-Fi connect finished, but not on ESP32-S3 network")
    except Exception as e:
        print(f"[!] Wi-Fi connect failed: {e}")
    return False


def init_vision_link():
    if LINK_MODE == "udp":
        ensure_wifi_connected()
        try:
            return UdpVisionLink(ESP32_UDP_IP, ESP32_UDP_PORT, MAIX_UDP_PORT)
        except Exception as e:
            print(f"[!] UDP link init failed: {e}")
            return None

    if sys.device_id() == "maixcam2":
        pin_func = {"A21": "UART4_TX", "A22": "UART4_RX"}
        for pin, func in pin_func.items():
            err.check_raise(pinmap.set_pin_function(pin, func),
                            f"Failed set pin {pin} to {func}")
    try:
        ser = uart.UART(UART_DEVICE, UART_BAUDRATE)
        print(f"[+] UART link ready: {UART_DEVICE} @ {UART_BAUDRATE}")
        return ser
    except Exception as e:
        print(f"[!] UART init failed: {e}")
        return None


stm32_link = init_vision_link()


# ==================== STM32 命令接收 ====================
cmd_rx_buf = bytearray()


def apply_mode_command(mode, param_100ms):
    """应用 STM32 下发的模式命令."""
    global current_mode, circle_duration_ms, auto_scan_triggered

    if mode not in MODE_NAMES:
        print(f"[CMD] invalid mode: {mode}")
        return

    current_mode = mode
    if mode == MODE_CIRCLE6 and param_100ms > 0:
        circle_duration_ms = int(param_100ms) * 100

    scanner.reset()
    auto_scan_triggered = False
    print(f"[CMD] mode={MODE_NAMES[current_mode]} circle_duration={circle_duration_ms}ms")


def poll_stm32_command(ser):
    """
    解析 STM32 -> MaixCAM2 模式命令:
      [0xC0, MODE, SEQ, PARAM_H, PARAM_L, CSUM, 0x55]
      CSUM = MODE ^ SEQ ^ PARAM_H ^ PARAM_L
    """
    if ser is None:
        return

    try:
        if hasattr(ser, "available"):
            n = ser.available()
            if not n or n <= 0:
                return
            data = ser.read(n)
        else:
            data = ser.read()
    except Exception:
        return

    if not data:
        return
    if isinstance(data, int):
        data = bytes([data])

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
        p_h = cmd_rx_buf[3]
        p_l = cmd_rx_buf[4]
        csum = mode ^ seq ^ p_h ^ p_l
        if csum == cmd_rx_buf[5]:
            param = (p_h << 8) | p_l
            apply_mode_command(mode, param)
        del cmd_rx_buf[:7]


# ==================== STM32 通信函数 ====================
def send_target(ser, seq_ref, cx, cy, lost):
    """发送目标坐标 (9字节, 原有协议)"""
    if ser is None:
        return seq_ref
    flags = 0x01 if lost else 0x00
    if lost:
        x_val, y_val = 0xFFFF, 0xFFFF
    else:
        x_val = int(cx) & 0xFFFF
        y_val = int(cy) & 0xFFFF
    x_h, x_l = (x_val >> 8) & 0xFF, x_val & 0xFF
    y_h, y_l = (y_val >> 8) & 0xFF, y_val & 0xFF
    seq = seq_ref & 0xFF
    csum = x_h ^ x_l ^ y_h ^ y_l ^ seq ^ flags
    pkt = pack("<9B", 0xAA, x_h, x_l, y_h, y_l, seq, flags, csum, 0x55)
    ser.write(pkt)
    return (seq_ref + 1) & 0xFFFF


def send_circle_waypoint(ser, circle_id, waypoint_idx, x_px, y_px):
    """
    发送圆圈追踪坐标 (10字节扩展协议)

    Args:
        ser:           UART 对象
        circle_id:     圆圈编号 0-4 (对应 2/4/6/8/10 cm)
        waypoint_idx:  采样点序号
        x_px, y_px:    航点绝对像素坐标
    """
    if ser is None:
        return
    # 绝对像素坐标 → 16 位大端格式
    x_val = int(x_px) & 0xFFFF
    y_val = int(y_px) & 0xFFFF
    w_h, w_l = (waypoint_idx >> 8) & 0xFF, waypoint_idx & 0xFF
    x_h, x_l = (x_val >> 8) & 0xFF, x_val & 0xFF
    y_h, y_l = (y_val >> 8) & 0xFF, y_val & 0xFF
    csum = circle_id ^ w_h ^ w_l ^ x_h ^ x_l ^ y_h ^ y_l
    pkt = pack("<10B", 0xBB, circle_id, w_h, w_l, x_h, x_l, y_h, y_l, csum, 0x55)
    ser.write(pkt)


# ==================== 辅助函数 ====================
def smooth(old, new, alpha=0.8):
    """指数平滑"""
    return old * alpha + new * (1 - alpha) if old > 0 else new


# ==================== CV 圆圈检测执行器 ====================
class TargetScanner:
    """
    管理 CV 圆圈检测的状态机 (v8.2 周期重扫版).

    架构: 小车走动时视角变化, "CV 一次"的 scale+translate 会失准.
          改为周期重扫: 每 RESCAN_INTERVAL 帧重新跑 CV (22ms),
          更新内框四角 → 重算圆点偏移 (相对最新靶心).
          trace_idx 不重置 → 圆画到哪继续画, 无缝衔接.

    状态:
      IDLE     - 等待触发
      SCANNING - 正在执行 CV 分析
      DONE     - 分析完成, 持有结果
      TRACING  - 每帧发送追踪点; 到时间自动重扫更新坐标
    """

    STATE_IDLE = 0
    STATE_SCANNING = 1
    STATE_DONE = 2
    STATE_TRACING = 3

    def __init__(self):
        self.state = self.STATE_IDLE
        self.result = None
        self.trace_queue = []          # [(circle_id, wp_idx, dx, dy), ...]
        self.trace_idx = 0             # 当前发送进度 (重扫时不重置)
        self.trace_t0 = 0
        self.last_wp_ms = 0
        self.waypoint_period_ms = 100

        # 最新 CV 结果 (每次重扫更新)
        self.ref_center = (0, 0)       # 最新靶心 (px)
        self.last_scan_frame = 0       # 上次 CV 扫描的帧号

        # 触发
        self.trigger_requested = False

    def request_scan(self):
        if self.state == self.STATE_IDLE:
            self.trigger_requested = True

    def execute_scan(self, img, roi, frame_cnt=0):
        """执行 CV 分析 (首次或重扫), 记录基准模板."""
        self.state = self.STATE_SCANNING

        self.result = analyze_target_full(img, roi, use_opencv=True)

        if self.result and self.result.get('success'):
            self.ref_center = self.result['center_px']
            self.last_scan_frame = frame_cnt

        self.state = self.STATE_DONE
        return self.result

    def prepare_trace(self, duration_ms=20000):
        """准备追踪队列 (所有偏移以 ref_center 为原点)."""
        if self.result is None or not self.result.get('success'):
            return False

        self.trace_queue = []
        traces = self.result.get('traces', {})

        for r_cm in TRACE_CIRCLE_ORDER:
            waypoints = traces.get(r_cm, [])
            if not waypoints:
                continue
            circle_id = CIRCLE_RADII_CM.index(r_cm)
            for idx, (dx, dy) in enumerate(waypoints):
                self.trace_queue.append((circle_id, idx, int(dx), int(dy)))

        self.trace_idx = 0
        self.trace_t0 = time.ticks_ms()
        total = max(1, len(self.trace_queue))
        self.waypoint_period_ms = max(20, int(duration_ms / total))
        self.last_wp_ms = self.trace_t0 - self.waypoint_period_ms
        self.state = self.STATE_TRACING
        return True

    def rescan(self, img, roi, frame_cnt):
        """
        周期重扫: 重新跑 CV, 更新圆点偏移, 但不重置 trace_idx.

        核心: trace_idx 保持不变 (圆画到哪继续画),
              只更新 trace_queue 里的坐标 (用新视角的 homography 重算).
        """
        old_idx = self.trace_idx
        old_queue_len = len(self.trace_queue)

        result = self.execute_scan(img, roi, frame_cnt)
        if not result or not result.get('success'):
            # 重扫失败 → 保持旧队列继续用 (旧的 scale+translate 兜底)
            self.state = self.STATE_TRACING
            return False

        # 成功 → 更新队列坐标, 保持 trace_idx
        self.prepare_trace(circle_duration_ms)
        # 恢复进度 (prepare_trace 把 idx 清零了, 这里拉回来)
        self.trace_idx = min(old_idx, len(self.trace_queue))
        self.last_scan_frame = frame_cnt
        self.state = self.STATE_TRACING
        return True

    def should_rescan(self, frame_cnt):
        """是否到了该重扫的时机 (在 TRACING 状态下)."""
        return (frame_cnt - self.last_scan_frame) >= RESCAN_INTERVAL

    def send_next_waypoint(self, ser, current_kuang_roi):
        """
        发送下一批追踪点.

        坐标修正: 用当前 YOLO bbox 中心作为靶心,
                  相对偏移用最新 CV 的 homography (存在 trace_queue 里).
                  重扫之间的帧用 scale+translate 近似 (YOLO 中心 + 偏移×缩放),
                  重扫时用精确 homography 校正.
        """
        if self.state != self.STATE_TRACING:
            return 0, False, 0
        if current_kuang_roi is None:
            return 0, False, 0

        now_ms = time.ticks_ms()
        if time.ticks_diff(self.last_wp_ms, now_ms) < self.waypoint_period_ms:
            total = len(self.trace_queue)
            progress = int(100 * self.trace_idx / total) if total > 0 else 100
            return 0, False, progress

        # 当前帧的靶心 (YOLO bbox 中心)
        cx_roi, cy_roi, cw, ch = current_kuang_roi
        cur_cx = int(cx_roi + cw / 2)
        cur_cy = int(cy_roi + ch / 2)

        # scale: 当前 bbox / 最新 CV 时的 bbox (近似缩放)
        if self.result and self.result.get('success'):
            # 用最新 CV 结果的 frame_corners 尺寸做 scale 参考
            fc = self.result['frame_corners']
            ref_w = np.linalg.norm(fc[1] - fc[0])  # 上边长
            ref_h = np.linalg.norm(fc[3] - fc[0])  # 左边长
            sx = cw / max(ref_w, 1)
            sy = ch / max(ref_h, 1)
        else:
            sx = sy = 1.0

        sent = 0
        if self.trace_idx < len(self.trace_queue):
            circle_id, wp_idx, dx, dy = self.trace_queue[self.trace_idx]

            # 实时修正: 相对偏移 × 当前缩放 + 当前靶心
            cur_x = int(cur_cx + dx * sx)
            cur_y = int(cur_cy + dy * sy)

            send_circle_waypoint(ser, circle_id, wp_idx, cur_x, cur_y)
            self.trace_idx += 1
            sent += 1
            self.last_wp_ms = now_ms

        total = len(self.trace_queue)
        progress = int(100 * self.trace_idx / total) if total > 0 else 100
        is_complete = self.trace_idx >= total

        if is_complete:
            self.state = self.STATE_IDLE

        return sent, is_complete, progress

    def reset(self):
        self.state = self.STATE_IDLE
        self.result = None
        self.trace_queue = []
        self.trace_idx = 0
        self.ref_center = (0, 0)
        self.last_scan_frame = 0
        self.last_wp_ms = 0
        self.waypoint_period_ms = 100
        self.trigger_requested = False


# ==================== 主循环 ====================
scanner = TargetScanner()

# 自动触发: 连续检测到目标 N 帧后触发
auto_scan_counter = 0
auto_scan_triggered = False

# 耗时统计
sm_cap = sm_det = sm_draw = sm_show = sm_tot = 0.0
frame_cnt = 0
seq_cnt = 0
DEBUG_EVERY = 30

# 丢失确认
lost_cnt = 0
last_center = None

# FPS
time.fps_start()

print(f"[+] entering main loop...")
print(f"[mode] {MODE_NAMES[current_mode]}")
print(f"[CV] module={'loaded' if HAS_CV_MODULE else 'MISSING'}")

while not app.need_exit():
    t0 = time.ticks_ms()

    # ================================================================
    # 1. 采集
    # ================================================================
    img = cam.read()
    t1 = time.ticks_ms()

    # STM32 按键模式命令
    poll_stm32_command(stm32_link)

    # ================================================================
    # 2. YOLO 检测
    # ================================================================
    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)
    t2 = time.ticks_ms()

    # ================================================================
    # 3. 目标选择 + 绘制 + 触发 CV 分析
    # ================================================================
    best_area = 0
    kuang_center = None
    kuang_roi = None  # 最佳目标的 ROI (用于 CV 分析)

    for obj in objs:
        cx = obj.x + obj.w // 2
        cy = obj.y + obj.h // 2
        area = obj.w * obj.h
        if area > best_area:
            best_area = area
            kuang_center = (cx, cy)
            kuang_roi = [obj.x, obj.y, obj.w, obj.h]

        if DISPLAY and DRAW_BOX:
            img.draw_rect(obj.x, obj.y, obj.w, obj.h,
                         color=COLOR_BOX, thickness=2)
            img.draw_string(obj.x, obj.y - 15, f"Kuang:{obj.score:.2f}",
                          color=COLOR_BOX, scale=1.2)
        if DISPLAY and DRAW_CROSS:
            img.draw_line(cx - 10, cy, cx + 10, cy,
                         color=COLOR_CROSS, thickness=2)
            img.draw_line(cx, cy - 10, cx, cy + 10,
                         color=COLOR_CROSS, thickness=2)

    # 更新自动触发计数器
    if kuang_center:
        auto_scan_counter += 1
    else:
        auto_scan_counter = 0

    # CV 圆圈检测触发逻辑 (仅 CIRCLE6 模式)
    if current_mode == MODE_CIRCLE6 and HAS_CV_MODULE:
        if scanner.state == scanner.STATE_IDLE:
            # 手动触发 (通过 trigger_requested) 或 自动触发
            should_scan = scanner.trigger_requested
            if not should_scan and AUTO_SCAN_DELAY > 0:
                should_scan = (auto_scan_counter >= AUTO_SCAN_DELAY
                              and not auto_scan_triggered)

            if should_scan and kuang_roi is not None:
                scanner.trigger_requested = False
                auto_scan_triggered = True
                print(f"[CV] === Starting circle analysis (frame={frame_cnt}) ===")
                result = scanner.execute_scan(img, kuang_roi, frame_cnt)
                print(f"[CV] Analysis done: success={result['success']}, "
                      f"circles_found={len(result['circles_px'])}, "
                      f"timing={result['timing_ms']}")

                if result['success']:
                    scanner.prepare_trace(circle_duration_ms)
                    print(f"[CV] Trace prepared: {len(scanner.trace_queue)} waypoints "
                          f"duration={circle_duration_ms}ms "
                          f"period={scanner.waypoint_period_ms}ms")

        elif scanner.state == scanner.STATE_TRACING:
            # 周期重扫: 视角变化后更新圆点坐标 (trace_idx 不重置, 无缝衔接)
            if scanner.should_rescan(frame_cnt) and kuang_roi is not None:
                print(f"[CV] === Rescan (frame={frame_cnt}, "
                      f"trace={scanner.trace_idx}/{len(scanner.trace_queue)}) ===")
                ok = scanner.rescan(img, kuang_roi, frame_cnt)
                print(f"[CV] Rescan {'OK' if ok else 'FAIL (keep old)'}, "
                      f"timing={scanner.result['timing_ms'] if scanner.result else 'N/A'}")

            # 发送追踪点 (用最新 CV 的 homography + 当前 YOLO 中心做修正)
            sent, complete, progress = scanner.send_next_waypoint(
                stm32_link, kuang_roi)

            # --- 屏幕绘制 (实时坐标, 匹配实际发送值) ---
            if DISPLAY and scanner.result and kuang_roi:
                cx_r, cy_r, cw, ch = kuang_roi
                cur_cx = int(cx_r + cw / 2)
                cur_cy = int(cy_r + ch / 2)
                # 用最新 CV 的 frame_corners 做缩放参考
                fc = scanner.result['frame_corners']
                ref_w = np.linalg.norm(fc[1] - fc[0])
                ref_h = np.linalg.norm(fc[3] - fc[0])
                sx = cw / max(ref_w, 1)
                sy = ch / max(ref_h, 1)

                trace_colors = [
                    image.COLOR_RED,
                    image.Color.from_rgb(0, 200, 100),
                    image.Color.from_rgb(255, 150, 0),
                    image.Color.from_rgb(200, 0, 200),
                    image.Color.from_rgb(0, 180, 180),
                ]
                show_start = max(0, scanner.trace_idx - 40)
                for i in range(show_start, scanner.trace_idx):
                    cid, _, ref_dx, ref_dy = scanner.trace_queue[i]
                    col = trace_colors[cid % len(trace_colors)]
                    img.draw_circle(int(cur_cx + ref_dx * sx),
                                    int(cur_cy + ref_dy * sy),
                                    2, color=col, thickness=-1)

                if scanner.trace_idx < len(scanner.trace_queue):
                    cid, _, ref_dx, ref_dy = scanner.trace_queue[scanner.trace_idx]
                    col = trace_colors[cid % len(trace_colors)]
                    px = int(cur_cx + ref_dx * sx)
                    py = int(cur_cy + ref_dy * sy)
                    img.draw_circle(px, py, 5, color=col, thickness=2)
                    img.draw_circle(px, py, 1, color=image.COLOR_WHITE, thickness=-1)

            if complete:
                print(f"[TRACE] All circles traced!")
                scanner.state = scanner.STATE_IDLE

    # 绘制 CV 检测结果
    if DISPLAY and scanner.state == scanner.STATE_DONE:
        if scanner.result is not None:
            draw_detection_result(img, scanner.result)

    # 显示调试信息
    if DISPLAY and DRAW_COORD:
        if kuang_center:
            cx, cy = kuang_center
            img.draw_string(10, 10, f"center: ({cx}, {cy})",
                          color=COLOR_TEXT, scale=1.2)
        else:
            img.draw_string(10, 10, "no target",
                          color=image.COLOR_RED, scale=1.2)

        # CV 状态提示 (用 if-elif 避免 dict f-string 立即求值导致 None.key)
        if HAS_CV_MODULE:
            if scanner.state == TargetScanner.STATE_IDLE:
                status = f"{MODE_NAMES[current_mode]} stable={auto_scan_counter}/{AUTO_SCAN_DELAY}"
            elif scanner.state == TargetScanner.STATE_SCANNING:
                status = "CV: scanning..."
            elif scanner.state == TargetScanner.STATE_DONE:
                n = len(scanner.result.get('circles_px', [])) if scanner.result else 0
                status = f"CV: done ({n} circles)"
            elif scanner.state == TargetScanner.STATE_TRACING:
                total = len(scanner.trace_queue) if scanner.trace_queue else 1
                since = frame_cnt - scanner.last_scan_frame
                status = f"CIR6 {scanner.trace_idx}/{total} next={scanner.waypoint_period_ms}ms"
            else:
                status = "CV: ??"
            img.draw_string(10, 30, status, color=COLOR_TEXT, scale=1.0)

    t3 = time.ticks_ms()

    # ================================================================
    # 耗时计算
    # ================================================================
    cap_ms  = time.ticks_diff(t0, t1)
    det_ms  = time.ticks_diff(t1, t2)
    draw_ms = time.ticks_diff(t2, t3)

    sm_cap  = smooth(sm_cap, cap_ms)
    sm_det  = smooth(sm_det, det_ms)
    sm_draw = smooth(sm_draw, draw_ms)

    fps = time.fps()
    if DISPLAY:
        img.draw_string(10, 50, f"FPS: {fps:.1f} objs: {len(objs)}",
                       color=COLOR_FPS, scale=1.2)

        if SHOW_TIMING:
            y = 75
            img.draw_string(10, y, f"cap:  {sm_cap:5.1f} ms", color=COLOR_TIME, scale=1.0); y += 18
            img.draw_string(10, y, f"det:  {sm_det:5.1f} ms", color=COLOR_TIME, scale=1.0); y += 18
            img.draw_string(10, y, f"draw: {sm_draw:5.1f} ms", color=COLOR_TIME, scale=1.0); y += 18
            if scanner.result and scanner.result.get('timing_ms'):
                cv_t = scanner.result['timing_ms'].get('total', 0)
                img.draw_string(10, y, f"CV:   {cv_t:5.1f} ms (last)",
                              color=image.COLOR_YELLOW, scale=1.0)

    # ================================================================
    # 4. 显示
    # ================================================================
    if DISPLAY:
        disp.show(img)
    t4 = time.ticks_ms()

    sm_show = smooth(sm_show, time.ticks_diff(t3, t4))
    sm_tot  = smooth(sm_tot, time.ticks_diff(t0, t4))

    # ================================================================
    # 5. 发送目标坐标 (普通跟踪模式, 不影响追踪模式)
    # ================================================================
    if scanner.state != scanner.STATE_TRACING:
        if kuang_center:
            lost_cnt = 0
            last_center = kuang_center
            seq_cnt = send_target(stm32_link, seq_cnt,
                                 kuang_center[0], kuang_center[1], lost=False)
        else:
            lost_cnt += 1
            if lost_cnt < LOST_CONFIRM and last_center:
                seq_cnt = send_target(stm32_link, seq_cnt,
                                     last_center[0], last_center[1], lost=False)
            else:
                seq_cnt = send_target(stm32_link, seq_cnt, 0, 0, lost=True)

    # ================================================================
    # 6. 串口日志
    # ================================================================
    if DRAW_DEBUG and frame_cnt % DEBUG_EVERY == 0:
        print(f"[time] cap={sm_cap:.1f} det={sm_det:.1f} draw={sm_draw:.1f} "
              f"show={sm_show:.1f} tot={sm_tot:.1f}ms  fps={1000/sm_tot:.1f}")

    frame_cnt += 1

    # 内存回收 (MaixCAM2 内存有限)
    if frame_cnt % 300 == 0:
        gc.collect()

print("[+] exited")
