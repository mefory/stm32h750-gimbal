#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Merge MaixCAM2, ESP32-S3 and STM32 vision logs by packet identity."""

import argparse
import csv
import statistics
from pathlib import Path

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


def read_csv(path):
    with Path(path).open("r", newline="", encoding="utf-8-sig") as file_obj:
        rows = []
        for row in csv.DictReader(file_obj):
            # A powered-off Maix app can leave a NUL-padded or partial final
            # line. Keep all complete records and ignore only that tail data.
            if not row or any(value is None for value in row.values()):
                continue
            if any("\x00" in value for value in row.values()):
                continue
            rows.append(row)
        return rows


def as_int(value, default=None):
    if value is None or str(value).strip() == "":
        return default
    return int(str(value).strip(), 0)


def packet_key(seq, x, y, flags):
    seq = as_int(seq)
    flags = as_int(flags)
    # STM32 intentionally keeps the previous X/Y when a lost packet arrives.
    if flags & 0x01:
        return seq, flags, None, None
    return seq, flags, as_int(x), as_int(y)


def maix_key(row):
    return packet_key(row["seq"], row["x"], row["y"], row["flags"])


def esp_key(row):
    return packet_key(row["seq"], row["x"], row["y"], row["flags"])


def stm_key(row):
    return packet_key(
        row["vision_seq"], row["vx"], row["vy"], row["vision_flags"])


def stm_packet_events(rows):
    """Keep the first 100 Hz control sample for each newly received packet."""
    events = []
    last_frame_tick = None
    for row in rows:
        frame_tick = as_int(row.get("frame_tick"), 0)
        if frame_tick <= 0 or frame_tick == last_frame_tick:
            continue
        last_frame_tick = frame_tick
        events.append(row)
    return events


def find_anchor(reference, observed, ref_key, obs_key, sample_count=32):
    """Find the most likely ordered start, preferring the latest equal score."""
    if not reference or not observed:
        return None
    observed_sample = observed[:sample_count]
    first_key = obs_key(observed_sample[0])
    best_index = None
    best_score = -1
    for start, row in enumerate(reference):
        if ref_key(row) != first_key:
            continue
        ref_index = start
        score = 0
        for obs_row in observed_sample:
            wanted = obs_key(obs_row)
            limit = min(len(reference), ref_index + sample_count * 3)
            while ref_index < limit and ref_key(reference[ref_index]) != wanted:
                ref_index += 1
            if ref_index >= limit:
                break
            score += 1
            ref_index += 1
        if score >= best_score:
            best_score = score
            best_index = start
    return best_index


def ordered_match(reference, observed, ref_key, obs_key, start):
    matches = {}
    if start is None:
        return matches
    ref_index = start
    for obs_row in observed:
        wanted = obs_key(obs_row)
        while ref_index < len(reference) and ref_key(reference[ref_index]) != wanted:
            ref_index += 1
        if ref_index >= len(reference):
            break
        matches[ref_index] = obs_row
        ref_index += 1
    return matches


def percentile(values, fraction):
    if not values:
        return 0.0
    ordered = sorted(values)
    index = int((len(ordered) - 1) * fraction)
    return float(ordered[index])


def value(row, key):
    return "" if row is None else row.get(key, "")


def main():
    parser = argparse.ArgumentParser(
        description="按视觉包序号与内容合并 Maix/ESP32/STM32 调试日志")
    parser.add_argument("--maix", required=True, help="Maix debug/tx.csv")
    parser.add_argument("--esp", required=True, help="网页下载的 esp_vision.csv")
    parser.add_argument("--stm", required=True, help="trace_dump.py 生成的 trace.csv")
    parser.add_argument("--out", default="merged_vision.csv", help="合并CSV路径")
    args = parser.parse_args()

    maix_rows = read_csv(args.maix)
    esp_rows = read_csv(args.esp)
    stm_rows = stm_packet_events(read_csv(args.stm))
    if not maix_rows or not esp_rows or not stm_rows:
        parser.error("输入日志为空，Maix、ESP32和STM32三份日志都必须包含数据")

    esp_anchor = find_anchor(maix_rows, esp_rows, maix_key, esp_key)
    stm_anchor = find_anchor(maix_rows, stm_rows, maix_key, stm_key)
    esp_matches = ordered_match(
        maix_rows, esp_rows, maix_key, esp_key, esp_anchor)
    stm_matches = ordered_match(
        maix_rows, stm_rows, maix_key, stm_key, stm_anchor)
    if not esp_matches:
        parser.error("无法在Maix日志中找到ESP32记录，请确认三份日志来自同一次测试")

    first_index = min(esp_matches)
    last_index = max(esp_matches)
    fieldnames = [
        "packet_index", "maix_ticks_ms", "maix_frame", "seq", "x", "y",
        "flags", "mode", "a4_scale_code", "a4_scale", "maix_write_len",
        "esp_rx_ms", "esp_rx_us", "esp_seq_delta", "esp_uart_written",
        "stm_tick", "stm_frame_tick", "stm_control_age_ms",
        "stm_err_x", "stm_err_y", "stm_pan_delay_us", "stm_tilt_delay_us",
        "stm_pan_dir", "stm_tilt_dir", "stm_lost", "stm_vision_mode",
        "seen_by_esp", "seen_by_stm",
    ]

    output_path = Path(args.out)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    ages = []
    rows_written = 0
    with output_path.open("w", newline="", encoding="utf-8") as file_obj:
        writer = csv.DictWriter(file_obj, fieldnames=fieldnames)
        writer.writeheader()
        for index in range(first_index, last_index + 1):
            maix = maix_rows[index]
            esp = esp_matches.get(index)
            stm = stm_matches.get(index)
            maix_flags = as_int(maix["flags"], 0)
            scale_code = as_int(maix.get("a4_scale_code"), None)
            if scale_code is None:
                scale_code = (maix_flags >> 3) & 0x1F
            stm_tick = as_int(value(stm, "tick"), None)
            stm_frame_tick = as_int(value(stm, "frame_tick"), None)
            age = ""
            if stm_tick is not None and stm_frame_tick is not None:
                age = stm_tick - stm_frame_tick
                ages.append(age)
            writer.writerow({
                "packet_index": index,
                "maix_ticks_ms": maix["ticks_ms"],
                "maix_frame": maix["frame"],
                "seq": maix["seq"],
                "x": maix["x"],
                "y": maix["y"],
                "flags": maix["flags"],
                "mode": maix["mode"],
                "a4_scale_code": scale_code,
                "a4_scale": (f"{decode_a4_scale(scale_code):.5f}"
                             if scale_code else ""),
                "maix_write_len": maix["write_len"],
                "esp_rx_ms": value(esp, "rx_ms"),
                "esp_rx_us": value(esp, "rx_us"),
                "esp_seq_delta": value(esp, "seq_delta"),
                "esp_uart_written": value(esp, "uart_written"),
                "stm_tick": value(stm, "tick"),
                "stm_frame_tick": value(stm, "frame_tick"),
                "stm_control_age_ms": age,
                "stm_err_x": value(stm, "err_x"),
                "stm_err_y": value(stm, "err_y"),
                "stm_pan_delay_us": value(stm, "pan_delay_us"),
                "stm_tilt_delay_us": value(stm, "tilt_delay_us"),
                "stm_pan_dir": value(stm, "pan_dir"),
                "stm_tilt_dir": value(stm, "tilt_dir"),
                "stm_lost": value(stm, "lost"),
                "stm_vision_mode": value(stm, "vision_mode"),
                "seen_by_esp": int(esp is not None),
                "seen_by_stm": int(stm is not None),
            })
            rows_written += 1

    esp_uart_fail = sum(
        1 for row in esp_rows if as_int(row.get("uart_written"), 0) != 9)
    print(f"[+] 合并完成: {output_path.resolve()}")
    print(f"    Maix窗口: {rows_written} 包")
    print(f"    ESP匹配:  {len(esp_matches)}/{len(esp_rows)} 包")
    print(f"    STM匹配:  {len(stm_matches)}/{len(stm_rows)} 个新帧")
    print(f"    ESP UART写入失败: {esp_uart_fail}")
    if ages:
        print("    STM接收到控制采用: "
              f"mean={statistics.mean(ages):.2f}ms "
              f"p95={percentile(ages, 0.95):.2f}ms max={max(ages)}ms")
    print("    注意: 三端时钟彼此独立，本报告不直接计算Maix到STM绝对延迟。")


if __name__ == "__main__":
    main()
