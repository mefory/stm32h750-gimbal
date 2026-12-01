#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
trace_dump.py — STM32 视觉伺服 trace 数据接收 + 解析 + 诊断分析

用法:
    python trace_dump.py --port COM5           # 接收并分析 (Windows)
    python trace_dump.py --port /dev/ttyUSB0   # Linux/Mac
    python trace_dump.py --host 192.168.4.1     # 通过 ESP32-S3 TCP 桥
    python trace_dump.py --file trace.bin      # 从已保存的二进制文件分析
    python trace_dump.py --port COM5 --no-plot # 只存 CSV, 不画图

流程:
    1. 通过串口发送 "TRACE DUMP\\n" 命令给 STM32
    2. 接收二进制流: [SYNC 8B][HEADER 24B][records N×32B][CRC 4B]
    3. 解析记录, 存 CSV
    4. 自动生成诊断图表 (针对"追不上"和"晃动"两个痛点):
       - 帧率稳定性 / 视觉延迟
       - 误差收敛曲线 (追不上: 恒偏; 晃动: 振荡)
       - 振荡分析 (过零频率/幅度)
       - 速度响应散点
       - 丢失率时间线

依赖: pip install pyserial matplotlib numpy pandas
"""

import argparse
import socket
import struct
import sys
import time
from pathlib import Path

import numpy as np

# ==================== 协议常量 (与 trace_logger.h 一致) ====================
SYNC_PATTERN = bytes([0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A])
TRACE_MAGIC = 0x54524143  # 'TRAC'
HEADER_FMT = "<IHHIIII"   # magic(u32) ver(u16) rec_size(u16) rate(u32) count(u32) start_tick(u32) reserved(u32)
HEADER_SIZE = struct.calcsize(HEADER_FMT)  # 24
RECORD_FMT_V1 = "<IIHHhhHHBBBBB7s"
RECORD_FMT_V2 = "<IIHHhhHHBBBBBBB5s"
RECORD_SIZE = struct.calcsize(RECORD_FMT_V2)  # 32

AIM_MODES = {0: "SEARCH", 1: "CENTER", 2: "CIRCLE6"}
TRACK_MODES = {0: "IDLE", 1: "TARGET", 2: "CIRCLE"}
VISION_MODES = {0: "laser", 1: "hold", 2: "coarse", 3: "reserved"}
VS_CENTER_X = 320
VS_CENTER_Y = 240
A4_SCALE_ENCODE_MIN = 0.04
A4_SCALE_ENCODE_MAX = 0.65
A4_SCALE_CODE_MAX = 31


def decode_a4_scale(code):
    if code <= 0:
        return 0.0
    code = min(A4_SCALE_CODE_MAX, int(code))
    ratio = (code - 1) / (A4_SCALE_CODE_MAX - 1)
    return A4_SCALE_ENCODE_MIN + ratio * (
        A4_SCALE_ENCODE_MAX - A4_SCALE_ENCODE_MIN)


# ==================== 串口 / TCP 接收 ====================
class TcpTraceStream:
    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=5)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
        self.sock.settimeout(2)

    def read(self, size):
        try:
            return self.sock.recv(size)
        except socket.timeout:
            return b""

    def write(self, data):
        self.sock.sendall(data)
        return len(data)

    def close(self):
        self.sock.close()


def open_trace_stream(port=None, baud=115200, host=None, tcp_port=23):
    if host:
        print(f"[*] 连接 ESP32-S3 TCP 调试桥 {host}:{tcp_port}...")
        return TcpTraceStream(host, tcp_port)

    try:
        import serial
    except ImportError:
        print("[ERROR] 需要 pyserial: pip install pyserial")
        sys.exit(1)
    print(f"[*] 打开串口 {port} @ {baud}...")
    return serial.Serial(port, baud, timeout=1)


def receive_trace(port=None, baud=115200, timeout=60,
                  host=None, tcp_port=23):
    """通过串口或 ESP32-S3 TCP 桥请求并接收完整 Trace."""
    stream = open_trace_stream(port, baud, host, tcp_port)

    # 发送命令
    stream.write(b"TRACE DUMP\n")
    print("[*] 已发送 TRACE DUMP 命令, 等待数据...")

    # 接收直到拿到 SYNC + HEADER
    buf = bytearray()
    sync_found = False
    t_start = time.time()

    while time.time() - t_start < timeout:
        chunk = stream.read(4096)
        if chunk:
            buf.extend(chunk)
            if not sync_found:
                idx = buf.find(SYNC_PATTERN)
                if idx >= 0:
                    # 丢弃 SYNC 之前的文本提示
                    buf = buf[idx + len(SYNC_PATTERN):]
                    sync_found = True
                    print(f"[+] 同步帧头已锁定 (丢弃前缀 {idx} 字节)")
                    t_start = time.time()  # 重置超时计时
            else:
                # 已同步, 等 HEADER
                if len(buf) >= HEADER_SIZE:
                    break

    if not sync_found:
        print("[ERROR] 超时未找到同步帧头. 检查串口连接和 STM32 是否响应.")
        stream.close()
        sys.exit(1)

    # 解析 HEADER
    header = parse_header(buf[:HEADER_SIZE])
    buf = buf[HEADER_SIZE:]
    record_size = header["rec_size"] or RECORD_SIZE
    total_record_bytes = header["count"] * record_size
    print(f"[+] 文件头: rate={header['rate']}Hz count={header['count']} "
          f"rec_size={header['rec_size']}")

    # 接收所有记录 + 4B CRC
    need = total_record_bytes + 4
    print(f"[*] 接收 {header['count']} 条记录 ({total_record_bytes} 字节)...")
    progress_t = time.time()
    while len(buf) < need and time.time() - t_start < timeout:
        chunk = stream.read(min(8192, need - len(buf)))
        if chunk:
            buf.extend(chunk)
            t_start = time.time()
            # 进度
            if time.time() - progress_t > 1.0:
                pct = 100 * len(buf) / need
                print(f"    ... {len(buf)}/{need} ({pct:.0f}%)")
                progress_t = time.time()
        else:
            # 短暂无数据, 继续等
            continue

    stream.close()

    if len(buf) < need:
        print(f"[ERROR] 数据不完整: 收到 {len(buf)}/{need} 字节")
        # 尽量解析已有的
        record_bytes = buf[:len(buf) // record_size * record_size]
    else:
        record_bytes = buf[:total_record_bytes]

    return header, record_bytes


def parse_header(data):
    fields = struct.unpack(HEADER_FMT, data)
    return {
        "magic": fields[0], "version": fields[1], "rec_size": fields[2],
        "rate": fields[3], "count": fields[4], "start_tick": fields[5],
    }


def parse_records(data, header):
    """解析二进制记录流为 numpy 结构化数组."""
    rec_size = header.get("rec_size", RECORD_SIZE) or RECORD_SIZE
    version = header.get("version", 1)
    n = len(data) // rec_size
    records = []
    previous_tick = None
    for i in range(n):
        off = i * rec_size
        rec = data[off:off + rec_size]
        if version >= 2:
            (tick, frame_tick, vx, vy, ex, ey, pan_dly, tilt_dly,
             pan_dir, tilt_dir, flags, aim, track, vision_seq,
             vision_flags, _pad) = struct.unpack(RECORD_FMT_V2, rec[:RECORD_SIZE])
            if _pad == b"\xFF" * 5:
                oled_online = -1
                oled_errors = -1
            else:
                oled_online = _pad[0]
                oled_errors = int.from_bytes(_pad[1:5], "little")
        else:
            (tick, frame_tick, vx, vy, ex, ey, pan_dly, tilt_dly,
             pan_dir, tilt_dir, flags, aim, track, _pad) = struct.unpack(
                RECORD_FMT_V1, rec[:RECORD_SIZE])
            vision_seq = 0
            vision_flags = 0
            oled_online = -1
            oled_errors = -1

        valid = (pan_dir <= 1 and tilt_dir <= 1 and
                 (flags & ~0x0F) == 0 and aim <= 2 and track <= 2 and
                 ((vision_flags >> 1) & 0x03) <= 2 and
                 (frame_tick == 0 or frame_tick <= tick) and
                 (previous_tick is None or
                  (tick >= previous_tick and tick - previous_tick <= 1000)))
        if not valid:
            print(f"[WARN] Trace record {i} 损坏，停止解析后续错位数据")
            break
        previous_tick = tick
        records.append((tick, frame_tick, vx, vy, ex, ey, pan_dly, tilt_dly,
                        pan_dir, tilt_dir, flags, aim, track,
                        vision_seq, vision_flags, oled_online, oled_errors))

    dtype = [
        ("tick", "u4"), ("frame_tick", "u4"),
        ("vx", "u2"), ("vy", "u2"),
        ("ex", "i2"), ("ey", "i2"),
        ("pan_dly", "u2"), ("tilt_dly", "u2"),
        ("pan_dir", "u1"), ("tilt_dir", "u1"),
        ("flags", "u1"), ("aim", "u1"), ("track", "u1"),
        ("vision_seq", "u1"), ("vision_flags", "u1"),
        ("oled_online", "i2"), ("oled_errors", "i8"),
    ]
    return np.array(records, dtype=dtype)


# ==================== 分析 ====================
def analyze(records, header, out_dir):
    """生成 CSV 和诊断报告."""
    import csv

    n = len(records)
    print(f"\n{'='*60}")
    print(f"  Trace 分析报告  ({n} 条记录, {header['rate']}Hz)")
    print(f"{'='*60}")

    tick = records["tick"].astype(np.float64)
    # 以第一条 tick 为零点, 转秒
    if n > 0:
        t = (tick - tick[0]) / 1000.0
    else:
        t = np.array([])

    ex = records["ex"].astype(np.float64)
    ey = records["ey"].astype(np.float64)
    lost = (records["flags"] & 0x01).astype(bool)
    pan_dly = records["pan_dly"].astype(np.float64)
    tilt_dly = records["tilt_dly"].astype(np.float64)

    # ---- 1. 丢失统计 ----
    lost_pct = 100 * np.sum(lost) / max(n, 1)
    lost_ratio_over_time = None

    # ---- 2. 帧间隔 / 视觉延迟 ----
    frame_tick = records["frame_tick"].astype(np.float64)
    frame_valid = frame_tick > 0
    track_valid = ~lost & frame_valid
    latency_all = np.full(n, np.nan, dtype=np.float64)
    if np.any(frame_valid):
        # 帧间隔: 相邻不同 frame_tick 的差
        ft_valid = frame_tick[frame_valid]
        ft_unique = np.unique(ft_valid)
        if len(ft_unique) > 1:
            frame_intervals = np.diff(ft_unique)
            frame_interval_mean = np.mean(frame_intervals)
            frame_interval_p95 = np.percentile(frame_intervals, 95)
            frame_rate_est = 1000.0 / frame_interval_mean if frame_interval_mean > 0 else 0
        else:
            frame_intervals = np.array([0])
            frame_interval_mean = frame_interval_p95 = 0
            frame_rate_est = 0

        # UART收包到100Hz控制环采用的等待时间，不是端到端视觉延迟。
        latency = (tick[frame_valid] - frame_tick[frame_valid])
        latency_all[frame_valid] = latency
        latency_mean = np.mean(latency)
        latency_p95 = np.percentile(latency, 95)
        latency_max = np.max(latency)
    else:
        frame_intervals = np.array([0])
        frame_interval_mean = frame_interval_p95 = frame_rate_est = 0
        latency_mean = latency_p95 = latency_max = 0

    # ---- 3. 误差统计 (非丢失段) ----
    ex_valid = ex[track_valid]
    ey_valid = ey[track_valid]
    if len(ex_valid) > 0:
        ex_rms = np.sqrt(np.mean(ex_valid ** 2))
        ey_rms = np.sqrt(np.mean(ey_valid ** 2))
        ex_max = np.max(np.abs(ex_valid))
        ey_max = np.max(np.abs(ey_valid))
    else:
        ex_rms = ey_rms = ex_max = ey_max = 0

    # ---- 4. 振荡分析 (过零检测) ----
    def analyze_oscillation(err, label):
        if len(err) < 3:
            return f"  {label}: 数据不足"
        sign = np.sign(err)
        # 过零点: 符号变化
        zero_cross = np.where(np.diff(sign) != 0)[0]
        if len(zero_cross) < 2:
            return f"  {label}: 过零{len(zero_cross)}次 (无明显振荡)"
        # 振荡周期 (采样点数)
        periods = np.diff(zero_cross)
        avg_period_samples = np.mean(periods)
        avg_period_s = avg_period_samples / header["rate"]
        osc_freq = 1.0 / avg_period_s if avg_period_s > 0 else 0
        # 振荡幅度 (相邻过零点间峰值)
        amps = []
        for i in range(len(zero_cross) - 1):
            seg = err[zero_cross[i]:zero_cross[i + 1]]
            if len(seg) > 0:
                amps.append(np.max(np.abs(seg)))
        avg_amp = np.mean(amps) if amps else 0
        return (f"  {label}: 过零{len(zero_cross)}次, "
                f"周期≈{avg_period_s*1000:.0f}ms ({osc_freq:.1f}Hz), "
                f"幅度≈{avg_amp:.1f}px")

    # ---- 打印报告 ----
    print(f"\n[1] 数据完整性")
    print(f"  记录数: {n}")
    print(f"  丢失率: {lost_pct:.1f}%")

    print(f"\n[2] 帧率 / 延迟 (诊断'追不上'的关键)")
    print(f"  视觉帧间隔: 均值={frame_interval_mean:.1f}ms "
          f"P95={frame_interval_p95:.1f}ms → 估计帧率≈{frame_rate_est:.1f}fps")
    print(f"  收包到控制采用(tick-frame): 均值={latency_mean:.0f}ms "
          f"P95={latency_p95:.0f}ms 最大={latency_max:.0f}ms")
    if latency_p95 > 50:
        print(f"  ⚠ 控制采用等待偏高: STM32主循环可能被阻塞")
    if frame_rate_est < 30 and frame_rate_est > 0:
        print(f"  ⚠ 帧率偏低({frame_rate_est:.0f}fps): MaixCAM2 处理过慢或传输瓶颈")

    print(f"\n[3] 误差收敛 (越小越好)")
    print(f"  Pan  误差: RMS={ex_rms:.1f}px  最大={ex_max:.0f}px")
    print(f"  Tilt 误差: RMS={ey_rms:.1f}px  最大={ey_max:.0f}px")
    if ex_rms > 30:
        print(f"  ⚠ Pan RMS 偏大: 误差未收敛 → 疑似追不上或增益不足")

    print(f"\n[4] 振荡分析 (诊断'晃动'的关键)")
    print(analyze_oscillation(ex_valid, "Pan "))
    print(analyze_oscillation(ey_valid, "Tilt"))

    oled_known = records["oled_online"] >= 0
    if np.any(oled_known):
        offline_count = int(np.sum(records["oled_online"][oled_known] == 0))
        max_errors = int(np.max(records["oled_errors"][oled_known]))
        print(f"\n[5] OLED: 离线采样={offline_count}, 最大I2C错误计数={max_errors}")

    # ---- 存 CSV ----
    csv_path = out_dir / "trace.csv"
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "tick", "frame_tick", "vx", "vy", "err_x", "err_y",
                     "pan_delay_us", "tilt_delay_us", "pan_freq_hz", "tilt_freq_hz",
                     "pan_dir", "tilt_dir", "lost", "vel_pan", "vel_tilt",
                     "search_active",
                     "aim_mode", "track_mode", "vision_seq", "vision_flags",
                     "vision_mode", "a4_scale_code", "a4_scale",
                     "oled_online", "oled_errors"])
        for i in range(n):
            r = records[i]
            pan_hz = 1e6 / r["pan_dly"] if r["pan_dly"] > 0 else 0
            tilt_hz = 1e6 / r["tilt_dly"] if r["tilt_dly"] > 0 else 0
            scale_code = (int(r["vision_flags"]) >> 3) & 0x1F
            w.writerow([
                f"{t[i]:.3f}", r["tick"], r["frame_tick"], r["vx"], r["vy"],
                r["ex"], r["ey"], r["pan_dly"], r["tilt_dly"],
                f"{pan_hz:.0f}", f"{tilt_hz:.0f}",
                r["pan_dir"], r["tilt_dir"],
                int(bool(r["flags"] & 0x01)),
                int(bool(r["flags"] & 0x02)),
                int(bool(r["flags"] & 0x04)),
                int(bool(r["flags"] & 0x08)),
                AIM_MODES.get(r["aim"], r["aim"]),
                TRACK_MODES.get(r["track"], r["track"]),
                r["vision_seq"],
                f"0x{int(r['vision_flags']):02X}",
                VISION_MODES.get((int(r["vision_flags"]) >> 1) & 0x03, "unknown"),
                scale_code,
                f"{decode_a4_scale(scale_code):.5f}" if scale_code else "",
                r["oled_online"], r["oled_errors"],
            ])
    print(f"\n[+] CSV 已保存: {csv_path}")
    return {"t": t, "ex": ex, "ey": ey, "lost": lost,
            "pan_dly": pan_dly, "tilt_dly": tilt_dly,
            "frame_intervals": frame_intervals, "latency": latency_all}


def configure_chinese_plot_font(matplotlib):
    """选择本机可用的中文字体，避免标题和坐标轴显示为方框。"""
    from matplotlib import font_manager

    font_paths = [
        Path(r"C:\Windows\Fonts\msyh.ttc"),
        Path(r"C:\Windows\Fonts\simhei.ttf"),
        Path(r"C:\Windows\Fonts\Deng.ttf"),
        Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
        Path("/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"),
        Path("/System/Library/Fonts/PingFang.ttc"),
    ]

    for font_path in font_paths:
        if not font_path.exists():
            continue
        try:
            font_manager.fontManager.addfont(str(font_path))
            font_name = font_manager.FontProperties(fname=str(font_path)).get_name()
            matplotlib.rcParams["font.family"] = "sans-serif"
            matplotlib.rcParams["font.sans-serif"] = [font_name, "DejaVu Sans"]
            matplotlib.rcParams["axes.unicode_minus"] = False
            print(f"[+] 图表中文字体: {font_name}")
            return
        except (OSError, RuntimeError, ValueError):
            continue

    matplotlib.rcParams["axes.unicode_minus"] = False
    print("[!] 未找到中文字体，图表中文可能显示为方框")


def plot_diagnostics(data, header, out_dir):
    """生成诊断图表."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[!] matplotlib 未安装, 跳过图表. pip install matplotlib")
        return

    configure_chinese_plot_font(matplotlib)

    t = data["t"]
    ex = data["ex"]
    ey = data["ey"]
    lost = data["lost"]
    rate = header["rate"]

    fig, axes = plt.subplots(4, 1, figsize=(14, 16), sharex=True)
    fig.suptitle(f"Trace 诊断 (rate={rate}Hz, {len(t)} records)", fontsize=14)

    # 图1: 误差收敛曲线
    ax = axes[0]
    ax.plot(t, ex, label="err_x (Pan)", color="C0", linewidth=0.8)
    ax.plot(t, ey, label="err_y (Tilt)", color="C1", linewidth=0.8)
    ax.axhline(0, color="gray", linewidth=0.5)
    # 标记丢失段
    lost_t = t[lost]
    for lt in lost_t:
        ax.axvline(lt, color="red", alpha=0.05, linewidth=0.5)
    ax.set_ylabel("像素误差")
    ax.set_title("误差收敛 (恒偏=追不上, 振荡=晃动)")
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    # 图2: 电机速度 (延时, 越小越快)
    ax = axes[1]
    pan_freq = np.zeros_like(t, dtype=float)
    tilt_freq = np.zeros_like(t, dtype=float)
    np.divide(1e6, data["pan_dly"], out=pan_freq,
              where=data["pan_dly"] > 0)
    np.divide(1e6, data["tilt_dly"], out=tilt_freq,
              where=data["tilt_dly"] > 0)
    ax.plot(t, pan_freq, label="Pan freq (Hz)", color="C0", linewidth=0.8)
    ax.plot(t, tilt_freq, label="Tilt freq (Hz)", color="C1", linewidth=0.8)
    ax.set_ylabel("步进频率 (Hz)")
    ax.set_title("电机速度响应")
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    # 图3: 视觉数据延迟
    ax = axes[2]
    latency = data["latency"]
    ax.plot(t, latency, color="C2", linewidth=0.8)
    ax.set_ylabel("延迟 (ms)")
    ax.set_title("UART收包到控制采用等待 (tick - frame_tick)")
    ax.grid(True, alpha=0.3)

    # 图4: 丢失状态
    ax = axes[3]
    ax.fill_between(t, 0, lost.astype(int), step="pre", alpha=0.4, color="red", label="lost")
    ax.set_ylabel("丢失")
    ax.set_xlabel("时间 (秒)")
    ax.set_title("目标丢失状态")
    ax.set_ylim(-0.1, 1.1)
    ax.legend(loc="upper right")
    ax.grid(True, alpha=0.3)

    fig.tight_layout(rect=(0, 0, 1, 0.98))
    plot_path = out_dir / "trace_diagnostics.png"
    fig.savefig(plot_path, dpi=120)
    plt.close(fig)
    print(f"[+] 诊断图表已保存: {plot_path}")

    # ---- 额外: 误差-速度散点 (看线性度) ----
    fig2, ax2 = plt.subplots(figsize=(8, 6))
    mask = (~lost) & (data["pan_dly"] > 0)
    if np.any(mask):
        ax2.scatter(np.abs(ex[mask]), 1e6 / data["pan_dly"][mask],
                    s=3, alpha=0.3, color="C0", label="Pan")
    mask = (~lost) & (data["tilt_dly"] > 0)
    if np.any(mask):
        ax2.scatter(np.abs(ey[mask]), 1e6 / data["tilt_dly"][mask],
                    s=3, alpha=0.3, color="C1", label="Tilt")
    ax2.set_xlabel("|误差| (像素)")
    ax2.set_ylabel("步进频率 (Hz)")
    ax2.set_title("误差-速度映射 (线性=健康, 饱和=极速不够)")
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    plot2_path = out_dir / "trace_err_vs_speed.png"
    fig2.savefig(plot2_path, dpi=120)
    plt.close(fig2)
    print(f"[+] 误差-速度散点图已保存: {plot2_path}")


# ==================== 主入口 ====================
def main():
    ap = argparse.ArgumentParser(description="STM32 视觉伺服 trace 接收与分析")
    ap.add_argument("--port", help="串口 (如 COM5 / /dev/ttyUSB0)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--host", help="ESP32-S3 TCP桥地址 (如 192.168.4.1)")
    ap.add_argument("--tcp-port", type=int, default=23)
    ap.add_argument("--file", help="从已保存的二进制文件分析 (跳过串口接收)")
    ap.add_argument("--out", default="trace_out", help="输出目录")
    ap.add_argument("--no-plot", action="store_true", help="不生成图表")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.file:
        # 从文件分析
        print(f"[*] 从文件读取: {args.file}")
        data = Path(args.file).read_bytes()
        idx = data.find(SYNC_PATTERN)
        if idx < 0:
            print("[ERROR] 文件中未找到同步帧头")
            sys.exit(1)
        data = data[idx + len(SYNC_PATTERN):]
        header = parse_header(data[:HEADER_SIZE])
        rec_size = header["rec_size"] or RECORD_SIZE
        record_bytes = data[HEADER_SIZE:HEADER_SIZE + header["count"] * rec_size]
    elif args.port or args.host:
        if args.port and args.host:
            ap.error("--port 和 --host 只能选择一个")
        header, record_bytes = receive_trace(
            args.port, args.baud, host=args.host, tcp_port=args.tcp_port)
        # 同时保存原始二进制
        raw_path = out_dir / "trace_raw.bin"
        raw_path.write_bytes(SYNC_PATTERN + struct.pack(HEADER_FMT, *[
            header["magic"], header["version"], header["rec_size"],
            header["rate"], header["count"], header["start_tick"], 0xFFFFFFFF
        ]) + record_bytes)
        print(f"[+] 原始二进制已保存: {raw_path}")
    else:
        ap.error("需要 --port、--host 或 --file")

    if header["magic"] != TRACE_MAGIC:
        print(f"[ERROR] magic 不匹配: 0x{header['magic']:08X} != 0x{TRACE_MAGIC:08X}")
        sys.exit(1)

    records = parse_records(record_bytes, header)
    if len(records) == 0:
        print("[ERROR] 无有效记录")
        sys.exit(1)

    data = analyze(records, header, out_dir)
    if not args.no_plot:
        plot_diagnostics(data, header, out_dir)

    print(f"\n[✓] 完成. 输出目录: {out_dir.resolve()}")


if __name__ == "__main__":
    main()
