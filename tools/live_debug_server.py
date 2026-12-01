#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PC-side live debugger for MaixCAM2, ESP32-S3 and STM32H750."""

import argparse
import csv
import json
import math
import queue
import socket
import struct
import subprocess
import sys
import threading
import time
import webbrowser
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse


ROOT_DIR = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT_ROOT = ROOT_DIR / "视觉2.0" / "debug_live"

MAIX_PORT = 5100
ESP_PORT = 5101
ESP_TCP_PORT = 23

MAIX_TX_FMT = "<2sBBIIHHBBBB"
MAIX_TRACK_FMT = "<2sBBIIBhhhhhhHHH7H"
MAIX_HELLO_FMT = "<2sBBII"
ESP_VISION_FMT = "<2sBBIIIHHBBBBIII"
ESP_STATUS_FMT = "<2sBB13IiIB"

LIVE_SYNC = bytes((0xA6, 0x6A, 0xA6, 0x6A))
LIVE_FRAME_SIZE = 40
DUMP_SYNC = bytes((0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A, 0xA5, 0x5A))
TRACE_HEADER_FMT = "<IHHIIII"
TRACE_HEADER_SIZE = struct.calcsize(TRACE_HEADER_FMT)
TRACE_RECORD_FMT = "<IIHHhhHHBBBBBBB5s"
TRACE_RECORD_SIZE = struct.calcsize(TRACE_RECORD_FMT)
TRACE_MAGIC = 0x54524143

MAIX_TX_FIELDS = [
    "pc_time", "source_ip", "ticks_ms", "frame", "seq", "x", "y",
    "flags", "mode", "write_len",
]
MAIX_TRACK_FIELDS = [
    "pc_time", "source_ip", "ticks_ms", "frame", "state",
    "target_x", "target_y", "laser_x", "laser_y", "error_x", "error_y",
    "uv_candidates", "laser_misses", "target_lost", "cap_ms", "det_ms",
    "cv_ms", "uv_ms", "core_ms", "show_ms", "total_ms",
]
ESP_VISION_FIELDS = [
    "pc_time", "source_ip", "rx_ms", "rx_us", "total", "seq", "x",
    "y", "flags", "seq_delta", "uart_written", "seq_gaps",
    "seq_duplicates", "uart_write_fails",
]
STM_LIVE_FIELDS = [
    "pc_time", "live_seq", "tick", "frame_tick", "vision_x", "vision_y",
    "err_x", "err_y", "pan_delay", "tilt_delay", "pan_dir", "tilt_dir",
    "flags", "aim_mode", "track_mode", "vision_seq", "vision_flags",
]


def now_text():
    return datetime.now().isoformat(timespec="milliseconds")


def crc16_ccitt(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (
                crc << 1) & 0xFFFF
    return crc


def optional_coord(value):
    return None if value == 32767 else value


class SessionFiles:
    def __init__(self, output_root):
        self.output_root = Path(output_root)
        self.lock = threading.Lock()
        self.path = None
        self.files = {}
        self.writers = {}
        self.last_flush = 0.0
        self.start("startup")

    def start(self, label):
        with self.lock:
            self._close_locked()
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            base = self.output_root / f"{stamp}_{label}"
            path = base
            suffix = 1
            while path.exists():
                path = Path(f"{base}_{suffix}")
                suffix += 1
            path.mkdir(parents=True, exist_ok=False)
            self.path = path
            self._open_csv("maix_tx", "maix_tx.csv", MAIX_TX_FIELDS)
            self._open_csv("maix_track", "maix_track.csv", MAIX_TRACK_FIELDS)
            self._open_csv("esp_vision", "esp_vision.csv", ESP_VISION_FIELDS)
            self._open_csv("stm_live", "stm_live.csv", STM_LIVE_FIELDS)
            self.files["shell"] = (path / "stm_shell.log").open(
                "a", encoding="utf-8")
            self.files["raw"] = (path / "stm_uart.raw").open("ab")
            self.last_flush = time.monotonic()
            return path

    def _open_csv(self, key, name, fields):
        file_obj = (self.path / name).open(
            "w", newline="", encoding="utf-8-sig")
        writer = csv.DictWriter(file_obj, fieldnames=fields)
        writer.writeheader()
        self.files[key] = file_obj
        self.writers[key] = writer

    def write(self, key, row):
        with self.lock:
            writer = self.writers.get(key)
            if writer is not None:
                writer.writerow(row)
            self._flush_due_locked()

    def shell(self, line):
        with self.lock:
            file_obj = self.files.get("shell")
            if file_obj is not None:
                file_obj.write(f"{now_text()} {line}\n")
            self._flush_due_locked()

    def raw(self, data):
        with self.lock:
            file_obj = self.files.get("raw")
            if file_obj is not None:
                file_obj.write(data)
            self._flush_due_locked()

    def save_trace(self, data):
        with self.lock:
            path = self.path / "stm_trace.bin"
            path.write_bytes(data)
            return path

    def write_summary(self, summary):
        with self.lock:
            path = self.path / "summary.json"
            path.write_text(
                json.dumps(summary, ensure_ascii=False, indent=2),
                encoding="utf-8")
            return path

    def _flush_due_locked(self):
        now = time.monotonic()
        if now - self.last_flush < 1.0:
            return
        for file_obj in self.files.values():
            file_obj.flush()
        self.last_flush = now

    def _close_locked(self):
        for file_obj in self.files.values():
            try:
                file_obj.flush()
                file_obj.close()
            except Exception:
                pass
        self.files = {}
        self.writers = {}

    def close(self):
        with self.lock:
            self._close_locked()


class RuntimeState:
    def __init__(self, output_root, auto_dump=True):
        self.lock = threading.RLock()
        self.sessions = SessionFiles(output_root)
        self.command_queue = queue.Queue()
        self.auto_dump = auto_dump
        self.tcp_worker = None
        self.control_relay = None
        self.started_at = time.monotonic()

        self.maix_ip = None
        self.maix_last = 0.0
        self.maix_tx_count = 0
        self.maix_track_count = 0
        self.latest_maix_tx = {}
        self.latest_maix_track = {}

        self.esp_ip = None
        self.esp_last = 0.0
        self.esp_vision_count = 0
        self.latest_esp_vision = {}
        self.latest_esp_status = {}

        self.stm_connected = False
        self.stm_last_rx = 0.0
        self.stm_live_count = 0
        self.stm_live_crc_errors = 0
        self.stm_live_seq_gaps = 0
        self.stm_last_live_seq = None
        self.latest_stm_live = {}
        self.stm_window = deque(maxlen=500)
        self.shell_lines = deque(maxlen=160)

        self.trace_state = "UNKNOWN"
        self.trace_dump_state = "IDLE"
        self.trace_dump_bytes = 0
        self.trace_dump_expected = 0
        self.record_started_at = None
        self.record_duration = 0
        self.last_error = ""

        self.relay_tx = 0
        self.relay_reply = 0
        self.relay_drops = 0

    def new_session(self, label):
        path = self.sessions.start(label)
        with self.lock:
            self.maix_tx_count = 0
            self.maix_track_count = 0
            self.esp_vision_count = 0
            self.stm_live_count = 0
            self.stm_live_crc_errors = 0
            self.stm_live_seq_gaps = 0
            self.stm_last_live_seq = None
            self.stm_window.clear()
            self.shell_lines.clear()
            self.last_error = ""
        return path

    def send_command(self, command):
        command = str(command).strip()
        if not command:
            return
        self.command_queue.put(command)

    def forward_vision(self, row):
        relay = self.control_relay
        if relay is None:
            return
        x = int(row["x"])
        y = int(row["y"])
        seq = int(row["seq"])
        flags = int(row["flags"])
        x_h, x_l = (x >> 8) & 0xFF, x & 0xFF
        y_h, y_l = (y >> 8) & 0xFF, y & 0xFF
        checksum = x_h ^ x_l ^ y_h ^ y_l ^ seq ^ flags
        relay.forward(bytes((0xAA, x_h, x_l, y_h, y_l, seq, flags,
                             checksum, 0x55)))

    def start_record(self, seconds):
        seconds = max(5, min(90, int(seconds)))
        with self.lock:
            if (not self.stm_connected or not self.stm_last_rx or
                    time.monotonic() - self.stm_last_rx >= 3.0):
                raise RuntimeError("STM32 has no recent debug UART data")
        path = self.new_session(f"record_{seconds}s")
        with self.lock:
            self.trace_state = "ERASING"
            self.trace_dump_state = "IDLE"
            self.trace_dump_bytes = 0
            self.trace_dump_expected = 0
            self.record_started_at = time.monotonic()
            self.record_duration = seconds
        self.send_command("TRACE LIVE 50")
        self.send_command(f"TRACE AUTO {seconds} 100")
        return path

    def request_trace_dump(self):
        worker = self.tcp_worker
        if worker is None:
            raise RuntimeError("ESP TCP connection is not ready")
        with self.lock:
            if (not self.stm_connected or not self.stm_last_rx or
                    time.monotonic() - self.stm_last_rx >= 3.0):
                raise RuntimeError("STM32 has no recent debug UART data")
            if self.trace_dump_state in ("WAIT_SYNC", "RECEIVING"):
                return
            self.trace_dump_state = "WAIT_SYNC"
            self.trace_dump_bytes = 0
            self.trace_dump_expected = 0
        worker.request_dump()

    def on_shell_line(self, line):
        clean = line.strip("\r\n")
        if not clean:
            return
        self.sessions.shell(clean)
        auto_dump_now = False
        with self.lock:
            self.shell_lines.append(clean)
            if "Trace: START" in clean:
                self.trace_state = "RECORDING"
                if self.record_started_at is None:
                    self.record_started_at = time.monotonic()
            elif ("Trace: STOP" in clean or
                  "AUTO duration reached" in clean):
                self.trace_state = "SAVING"
            elif ("Trace: SAVE DONE" in clean or
                  "saved trace kept" in clean):
                self.trace_state = "READY"
                auto_dump_now = self.auto_dump and (
                    self.trace_dump_state not in ("WAIT_SYNC", "RECEIVING",
                                                  "READY"))
            elif "Trace: erasing" in clean:
                self.trace_state = "ERASING"
            elif "Trace: cleared" in clean:
                self.trace_state = "IDLE"
            elif "Trace: saving to Flash" in clean:
                self.trace_state = "SAVING"
        if auto_dump_now:
            try:
                self.request_trace_dump()
            except Exception as error:
                self.set_error(str(error))

    def on_trace_dump_progress(self, received, expected):
        with self.lock:
            self.trace_dump_state = "RECEIVING"
            self.trace_dump_bytes = received
            self.trace_dump_expected = expected

    def on_trace_dump_complete(self, data):
        path = self.sessions.save_trace(data)
        with self.lock:
            self.trace_dump_state = "READY"
            self.trace_dump_bytes = len(data)
            self.trace_dump_expected = len(data)
        self.sessions.write_summary(self.status())
        output_dir = path.parent / "analysis"
        command = [
            sys.executable, str(ROOT_DIR / "tools" / "trace_dump.py"),
            "--file", str(path), "--out", str(output_dir),
        ]
        try:
            subprocess.Popen(command, cwd=str(ROOT_DIR))
        except Exception as error:
            self.set_error(f"trace analysis failed: {error}")

    def set_error(self, message):
        with self.lock:
            self.last_error = str(message)

    def add_stm_live(self, row):
        self.sessions.write("stm_live", row)
        with self.lock:
            seq = row["live_seq"]
            if self.stm_last_live_seq is not None:
                delta = (seq - self.stm_last_live_seq) & 0xFFFF
                if delta > 1:
                    self.stm_live_seq_gaps += delta - 1
            self.stm_last_live_seq = seq
            self.stm_live_count += 1
            self.latest_stm_live = row
            self.stm_window.append(row)

    def note_stm_crc_error(self):
        with self.lock:
            self.stm_live_crc_errors += 1

    def rolling_metrics(self):
        with self.lock:
            rows = list(self.stm_window)
        if not rows:
            return {
                "samples": 0, "lost_pct": 0.0, "err_x_rms": 0.0,
                "err_y_rms": 0.0, "pan_zero_cross": 0,
                "tilt_zero_cross": 0, "rate_hz": 0.0,
            }
        valid = [row for row in rows if not (row["flags"] & 0x01)]

        def rms(key):
            if not valid:
                return 0.0
            return math.sqrt(sum(row[key] ** 2 for row in valid) / len(valid))

        def zero_cross(key):
            values = [row[key] for row in valid if row[key] != 0]
            return sum(1 for old, new in zip(values, values[1:])
                       if (old < 0) != (new < 0))

        span_ms = rows[-1]["tick"] - rows[0]["tick"]
        rate = ((len(rows) - 1) * 1000.0 / span_ms
                if span_ms > 0 and len(rows) > 1 else 0.0)
        return {
            "samples": len(rows),
            "lost_pct": round(100.0 * (len(rows) - len(valid)) / len(rows), 2),
            "err_x_rms": round(rms("err_x"), 2),
            "err_y_rms": round(rms("err_y"), 2),
            "pan_zero_cross": zero_cross("err_x"),
            "tilt_zero_cross": zero_cross("err_y"),
            "rate_hz": round(rate, 1),
        }

    def status(self):
        now = time.monotonic()
        with self.lock:
            record_elapsed = (
                now - self.record_started_at
                if self.record_started_at is not None else 0.0)
            result = {
                "server_uptime_s": round(now - self.started_at, 1),
                "session_dir": str(self.sessions.path),
                "maix": {
                    "connected": bool(self.maix_last and now - self.maix_last < 3),
                    "ip": self.maix_ip or "",
                    "age_ms": int((now - self.maix_last) * 1000)
                    if self.maix_last else 0,
                    "tx_count": self.maix_tx_count,
                    "track_count": self.maix_track_count,
                    "tx": dict(self.latest_maix_tx),
                    "track": dict(self.latest_maix_track),
                },
                "esp": {
                    "connected": bool(self.esp_last and now - self.esp_last < 3),
                    "ip": self.esp_ip or "",
                    "age_ms": int((now - self.esp_last) * 1000)
                    if self.esp_last else 0,
                    "vision_count": self.esp_vision_count,
                    "vision": dict(self.latest_esp_vision),
                    "status": dict(self.latest_esp_status),
                },
                "stm": {
                    "connected": bool(
                        self.stm_connected and self.stm_last_rx and
                        now - self.stm_last_rx < 3.0),
                    "tcp_connected": self.stm_connected,
                    "age_ms": int((now - self.stm_last_rx) * 1000)
                    if self.stm_last_rx else 0,
                    "live_count": self.stm_live_count,
                    "live_crc_errors": self.stm_live_crc_errors,
                    "live_seq_gaps": self.stm_live_seq_gaps,
                    "latest": dict(self.latest_stm_live),
                    "rolling": self.rolling_metrics(),
                },
                "trace": {
                    "state": self.trace_state,
                    "dump_state": self.trace_dump_state,
                    "dump_bytes": self.trace_dump_bytes,
                    "dump_expected": self.trace_dump_expected,
                    "record_elapsed_s": round(record_elapsed, 1),
                    "record_duration_s": self.record_duration,
                },
                "relay": {
                    "enabled": self.control_relay is not None,
                    "tx": self.relay_tx,
                    "reply": self.relay_reply,
                    "drops": self.relay_drops,
                },
                "shell": list(self.shell_lines)[-40:],
                "last_error": self.last_error,
            }
        return result


class ControlRelay:
    """Redundant PC path for hotspots that isolate Wi-Fi clients."""

    def __init__(self, state):
        self.state = state
        self.queue = queue.Queue(maxsize=8)
        self.stop_event = threading.Event()
        self.thread = None

    def start(self):
        self.thread = threading.Thread(
            target=self.run, name="control-relay", daemon=True)
        self.thread.start()

    def forward(self, frame):
        item = (time.monotonic(), frame)
        try:
            self.queue.put_nowait(item)
        except queue.Full:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self.queue.put_nowait(item)
            except queue.Full:
                pass
            with self.state.lock:
                self.state.relay_drops += 1

    @staticmethod
    def valid_c0(data):
        return (len(data) == 7 and data[0] == 0xC0 and data[6] == 0x55 and
                (data[1] ^ data[2] ^ data[3] ^ data[4]) == data[5])

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", 5005))
        sock.settimeout(0.002)
        while not self.stop_event.is_set():
            with self.state.lock:
                esp_ip = self.state.esp_ip
                maix_ip = self.state.maix_ip
            if esp_ip:
                latest = None
                while True:
                    try:
                        latest = self.queue.get_nowait()
                    except queue.Empty:
                        break
                if latest is not None:
                    queued_at, frame = latest
                    if time.monotonic() - queued_at > 0.1:
                        with self.state.lock:
                            self.state.relay_drops += 1
                        continue
                    try:
                        sock.sendto(frame, (esp_ip, 5005))
                        with self.state.lock:
                            self.state.relay_tx += 1
                    except OSError as error:
                        self.state.set_error(f"control relay TX: {error}")
            try:
                data, source = sock.recvfrom(128)
            except socket.timeout:
                continue
            except OSError as error:
                self.state.set_error(f"control relay RX: {error}")
                continue
            if (maix_ip and source[0] == esp_ip and self.valid_c0(data)):
                try:
                    sock.sendto(data, (maix_ip, 5006))
                    with self.state.lock:
                        self.state.relay_reply += 1
                except OSError as error:
                    self.state.set_error(f"control relay reply: {error}")
        sock.close()

    def stop(self):
        self.stop_event.set()


class UdpReceivers:
    def __init__(self, state):
        self.state = state
        self.stop_event = threading.Event()
        self.threads = []

    def start(self):
        for port, handler, name in (
            (MAIX_PORT, self.handle_maix, "maix-udp"),
            (ESP_PORT, self.handle_esp, "esp-udp"),
        ):
            thread = threading.Thread(
                target=self.receive_loop, args=(port, handler),
                name=name, daemon=True)
            thread.start()
            self.threads.append(thread)

    def receive_loop(self, port, handler):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
        sock.bind(("0.0.0.0", port))
        sock.settimeout(0.5)
        while not self.stop_event.is_set():
            try:
                data, address = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                handler(data, address[0])
            except Exception as error:
                self.state.set_error(f"UDP {port}: {error}")
        sock.close()

    def handle_maix(self, data, source_ip):
        if len(data) < 4 or data[:2] != b"MX" or data[2] != 1:
            return
        packet_type = data[3]
        pc_time = now_text()
        with self.state.lock:
            self.state.maix_ip = source_ip
            self.state.maix_last = time.monotonic()

        if packet_type == 1 and len(data) == struct.calcsize(MAIX_TX_FMT):
            (_, _, _, ticks, frame, x, y, seq, flags,
             mode, write_len) = struct.unpack(MAIX_TX_FMT, data)
            row = {
                "pc_time": pc_time, "source_ip": source_ip,
                "ticks_ms": ticks, "frame": frame, "seq": seq, "x": x,
                "y": y, "flags": flags, "mode": mode,
                "write_len": write_len,
            }
            self.state.sessions.write("maix_tx", row)
            with self.state.lock:
                self.state.maix_tx_count += 1
                self.state.latest_maix_tx = row
            self.state.forward_vision(row)
        elif (packet_type == 2 and
              len(data) == struct.calcsize(MAIX_TRACK_FMT)):
            values = struct.unpack(MAIX_TRACK_FMT, data)
            times = values[15:22]
            row = {
                "pc_time": pc_time, "source_ip": source_ip,
                "ticks_ms": values[3], "frame": values[4],
                "state": values[5],
                "target_x": optional_coord(values[6]),
                "target_y": optional_coord(values[7]),
                "laser_x": optional_coord(values[8]),
                "laser_y": optional_coord(values[9]),
                "error_x": optional_coord(values[10]),
                "error_y": optional_coord(values[11]),
                "uv_candidates": values[12], "laser_misses": values[13],
                "target_lost": values[14],
                "cap_ms": times[0] / 10.0, "det_ms": times[1] / 10.0,
                "cv_ms": times[2] / 10.0, "uv_ms": times[3] / 10.0,
                "core_ms": times[4] / 10.0, "show_ms": times[5] / 10.0,
                "total_ms": times[6] / 10.0,
            }
            self.state.sessions.write("maix_track", row)
            with self.state.lock:
                self.state.maix_track_count += 1
                self.state.latest_maix_track = row

    def handle_esp(self, data, source_ip):
        if len(data) < 4 or data[:2] != b"EV" or data[2] != 1:
            return
        packet_type = data[3]
        pc_time = now_text()
        with self.state.lock:
            self.state.esp_ip = source_ip
            self.state.esp_last = time.monotonic()

        if packet_type == 1 and len(data) == struct.calcsize(ESP_VISION_FMT):
            values = struct.unpack(ESP_VISION_FMT, data)
            row = {
                "pc_time": pc_time, "source_ip": source_ip,
                "rx_ms": values[3], "rx_us": values[4],
                "total": values[5], "x": values[6], "y": values[7],
                "seq": values[8], "flags": values[9],
                "seq_delta": values[10], "uart_written": values[11],
                "seq_gaps": values[12], "seq_duplicates": values[13],
                "uart_write_fails": values[14],
            }
            self.state.sessions.write("esp_vision", row)
            with self.state.lock:
                self.state.esp_vision_count += 1
                self.state.latest_esp_vision = row
        elif packet_type == 2 and len(data) == struct.calcsize(ESP_STATUS_FMT):
            values = struct.unpack(ESP_STATUS_FMT, data)
            names = [
                "uptime_ms", "boot_id", "free_heap", "min_free_heap",
                "loop_max_us", "udp_vision", "uart_cmd", "bad_udp",
                "bad_uart", "debug_rx", "debug_tx", "debug_drops",
                "trace_control", "wifi_rssi", "maix_age_ms",
                "tcp_connected",
            ]
            status = dict(zip(names, values[3:]))
            with self.state.lock:
                self.state.latest_esp_status = status

    def stop(self):
        self.stop_event.set()


class StmStreamParser:
    def __init__(self, state):
        self.state = state
        self.buffer = bytearray()
        self.text_buffer = bytearray()
        self.dump_waiting = False
        self.dump_data = None
        self.dump_expected = 0
        self.lock = threading.RLock()

    def expect_dump(self):
        with self.lock:
            self.dump_waiting = True
            self.dump_data = None
            self.dump_expected = 0

    def feed(self, data):
        with self.lock:
            self.buffer.extend(data)
            self._parse_locked()

    def _parse_locked(self):
        while self.buffer:
            if self.dump_data is not None:
                self._consume_dump_locked()
                if self.dump_data is not None:
                    return
                continue

            live_index = self.buffer.find(LIVE_SYNC)
            dump_index = self.buffer.find(DUMP_SYNC) if self.dump_waiting else -1
            indexes = [index for index in (live_index, dump_index) if index >= 0]
            if not indexes:
                keep = max(len(LIVE_SYNC), len(DUMP_SYNC)) - 1
                consume = max(0, len(self.buffer) - keep)
                if consume:
                    self._consume_text_locked(bytes(self.buffer[:consume]))
                    del self.buffer[:consume]
                return

            index = min(indexes)
            if index > 0:
                self._consume_text_locked(bytes(self.buffer[:index]))
                del self.buffer[:index]

            if self.dump_waiting and self.buffer.startswith(DUMP_SYNC):
                del self.buffer[:len(DUMP_SYNC)]
                self.dump_data = bytearray(DUMP_SYNC)
                self.dump_expected = 0
                self.state.on_trace_dump_progress(len(self.dump_data), 0)
                continue

            if self.buffer.startswith(LIVE_SYNC):
                if len(self.buffer) < LIVE_FRAME_SIZE:
                    return
                frame = bytes(self.buffer[:LIVE_FRAME_SIZE])
                received_crc = struct.unpack_from("<H", frame, 38)[0]
                if crc16_ccitt(frame[4:38]) == received_crc:
                    self._consume_live_locked(frame)
                    del self.buffer[:LIVE_FRAME_SIZE]
                else:
                    self.state.note_stm_crc_error()
                    self._consume_text_locked(bytes((self.buffer[0],)))
                    del self.buffer[0]

    def _consume_dump_locked(self):
        if self.dump_expected == 0:
            needed = TRACE_HEADER_SIZE - (len(self.dump_data) - len(DUMP_SYNC))
            if needed > 0:
                take = min(needed, len(self.buffer))
                self.dump_data.extend(self.buffer[:take])
                del self.buffer[:take]
            if len(self.dump_data) < len(DUMP_SYNC) + TRACE_HEADER_SIZE:
                return
            header = struct.unpack(
                TRACE_HEADER_FMT,
                self.dump_data[len(DUMP_SYNC):len(DUMP_SYNC) + TRACE_HEADER_SIZE])
            magic, _, record_size, _, count, _, _ = header
            expected = len(DUMP_SYNC) + TRACE_HEADER_SIZE + count * record_size + 4
            if (magic != TRACE_MAGIC or record_size != TRACE_RECORD_SIZE or
                    count > 40000 or expected > 2 * 1024 * 1024):
                self.state.set_error("invalid STM trace dump header")
                self._consume_text_locked(bytes(self.dump_data))
                self.dump_data = None
                self.dump_waiting = False
                return
            self.dump_expected = expected

        needed = self.dump_expected - len(self.dump_data)
        if needed > 0 and self.buffer:
            take = min(needed, len(self.buffer))
            self.dump_data.extend(self.buffer[:take])
            del self.buffer[:take]
            self.state.on_trace_dump_progress(
                len(self.dump_data), self.dump_expected)
        if len(self.dump_data) < self.dump_expected:
            return

        header = struct.unpack(
            TRACE_HEADER_FMT,
            self.dump_data[len(DUMP_SYNC):len(DUMP_SYNC) + TRACE_HEADER_SIZE])
        count = header[4]
        footer = struct.unpack_from("<I", self.dump_data,
                                    len(self.dump_data) - 4)[0]
        if footer != (count ^ 0xDEADBEEF):
            self.state.set_error("STM trace dump footer check failed")
            with self.state.lock:
                self.state.trace_dump_state = "ERROR"
        else:
            self.state.on_trace_dump_complete(bytes(self.dump_data))
        self.dump_data = None
        self.dump_expected = 0
        self.dump_waiting = False

    def _consume_live_locked(self, frame):
        seq = struct.unpack_from("<H", frame, 4)[0]
        values = struct.unpack(TRACE_RECORD_FMT, frame[6:38])
        row = {
            "pc_time": now_text(), "live_seq": seq,
            "tick": values[0], "frame_tick": values[1],
            "vision_x": values[2], "vision_y": values[3],
            "err_x": values[4], "err_y": values[5],
            "pan_delay": values[6], "tilt_delay": values[7],
            "pan_dir": values[8], "tilt_dir": values[9],
            "flags": values[10], "aim_mode": values[11],
            "track_mode": values[12], "vision_seq": values[13],
            "vision_flags": values[14],
        }
        self.state.add_stm_live(row)

    def _consume_text_locked(self, data):
        self.text_buffer.extend(data)
        while True:
            newline = self.text_buffer.find(b"\n")
            if newline < 0:
                if len(self.text_buffer) > 4096:
                    del self.text_buffer[:-1024]
                return
            raw = bytes(self.text_buffer[:newline + 1])
            del self.text_buffer[:newline + 1]
            line = raw.decode("utf-8", errors="replace").strip("\r\n")
            self.state.on_shell_line(line)


class EspTcpWorker:
    def __init__(self, state):
        self.state = state
        self.parser = StmStreamParser(state)
        self.stop_event = threading.Event()
        self.thread = None

    def start(self):
        self.thread = threading.Thread(
            target=self.run, name="esp-tcp", daemon=True)
        self.thread.start()

    def request_dump(self):
        self.parser.expect_dump()
        self.state.send_command("TRACE DUMP")

    def run(self):
        active_ip = None
        sock = None
        last_probe = 0.0
        while not self.stop_event.is_set():
            with self.state.lock:
                wanted_ip = self.state.esp_ip
            if not wanted_ip:
                time.sleep(0.2)
                continue
            if sock is None or active_ip != wanted_ip:
                if sock is not None:
                    sock.close()
                try:
                    sock = socket.create_connection(
                        (wanted_ip, ESP_TCP_PORT), timeout=3)
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF,
                                    256 * 1024)
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    sock.settimeout(0.15)
                    active_ip = wanted_ip
                    with self.state.lock:
                        self.state.stm_connected = True
                        self.state.stm_last_rx = 0.0
                        self.state.last_error = ""
                    last_probe = 0.0
                    self.state.send_command("TRACE LIVE 50")
                    self.state.send_command("TRACE STATUS")
                except OSError as error:
                    self.state.set_error(f"ESP TCP connect {wanted_ip}: {error}")
                    sock = None
                    time.sleep(1.0)
                    continue

            try:
                while True:
                    command = self.state.command_queue.get_nowait()
                    sock.sendall(command.encode("ascii", errors="ignore") + b"\r\n")
            except queue.Empty:
                pass
            except OSError:
                sock.close()
                sock = None
                with self.state.lock:
                    self.state.stm_connected = False
                continue

            now = time.monotonic()
            with self.state.lock:
                stm_last_rx = self.state.stm_last_rx
            if (now - last_probe >= 2.0 and
                    (not stm_last_rx or now - stm_last_rx >= 2.0)):
                try:
                    sock.sendall(b"TRACE STATUS\r\n")
                    last_probe = now
                except OSError:
                    sock.close()
                    sock = None
                    with self.state.lock:
                        self.state.stm_connected = False
                    continue

            try:
                data = sock.recv(8192)
                if not data:
                    raise ConnectionError("ESP closed TCP stream")
                with self.state.lock:
                    self.state.stm_last_rx = time.monotonic()
                self.state.sessions.raw(data)
                self.parser.feed(data)
            except socket.timeout:
                continue
            except (OSError, ConnectionError) as error:
                self.state.set_error(str(error))
                try:
                    sock.close()
                except Exception:
                    pass
                sock = None
                with self.state.lock:
                    self.state.stm_connected = False
                time.sleep(0.5)

        if sock is not None:
            sock.close()

    def stop(self):
        self.stop_event.set()


INDEX_HTML = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>云台实时调试</title>
<style>
body{margin:0;background:#101316;color:#e8edf2;font-family:system-ui,Segoe UI,sans-serif}
header{padding:14px 18px;border-bottom:1px solid #303840;background:#171c21;display:flex;justify-content:space-between;align-items:center}
h1{font-size:18px;margin:0}main{max-width:1100px;margin:auto;padding:14px;display:grid;gap:14px}
.band{border-bottom:1px solid #303840;padding:4px 0 16px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:8px}
.metric{padding:9px;border-left:3px solid #4aa3df;background:#171c21}.label{font-size:12px;color:#91a0ad}.value{font-size:20px;margin-top:3px}
button,input{height:38px;border:1px solid #48545f;background:#202830;color:#eef3f7;padding:0 12px;border-radius:5px}
button{font-weight:650}button:disabled{opacity:.45}.controls{display:flex;gap:8px;flex-wrap:wrap}.controls input{min-width:260px;flex:1}
pre{height:220px;overflow:auto;background:#080a0c;color:#9be39b;padding:10px;margin:8px 0 0;font:12px/1.4 Consolas,monospace;white-space:pre-wrap}
.ok{color:#74d99f}.bad{color:#ff7d7d}.small{font-size:12px;color:#91a0ad}.error{color:#ff9b82;min-height:20px}
</style></head><body>
<header><h1>云台实时调试</h1><span id="session" class="small"></span></header>
<main>
<section class="band"><div class="controls">
<button onclick="startRecord()">开始 60 秒</button><button onclick="post('/api/record/stop')">停止</button>
<button onclick="post('/api/trace/dump')">抓取 Trace</button><button onclick="post('/api/command',{command:'TRACE LIVE 50'})">实时 Trace 50Hz</button>
<input id="command" placeholder="STM32 Shell 命令"><button onclick="sendCommand()">发送</button>
</div><div id="error" class="error"></div></section>
<section class="band"><div class="grid">
<div class="metric"><div class="label">MaixCAM2</div><div id="maix" class="value">--</div></div>
<div class="metric"><div class="label">ESP32-S3</div><div id="esp" class="value">--</div></div>
<div class="metric"><div class="label">STM32实时流</div><div id="stm" class="value">--</div></div>
<div class="metric"><div class="label">记录状态</div><div id="trace" class="value">--</div></div>
</div></section>
<section class="band"><div class="grid">
<div class="metric"><div class="label">Pan RMS</div><div id="panRms" class="value">--</div></div>
<div class="metric"><div class="label">Tilt RMS</div><div id="tiltRms" class="value">--</div></div>
<div class="metric"><div class="label">丢靶率</div><div id="lost" class="value">--</div></div>
<div class="metric"><div class="label">实时采样率</div><div id="rate" class="value">--</div></div>
<div class="metric"><div class="label">误差过零 Pan / Tilt</div><div id="zero" class="value">--</div></div>
</div></section>
<section class="band"><div class="label">三端链路</div><pre id="links" style="height:112px"></pre></section>
<section><div class="label">STM32 Shell</div><pre id="shell"></pre></section>
</main><script>
let polling=false;
async function post(path,body){try{const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:body?JSON.stringify(body):''});const t=await r.text();if(!r.ok)throw Error(t);document.getElementById('error').textContent=t}catch(e){document.getElementById('error').textContent=e}}
function startRecord(){post('/api/session/start?sec=60')}
function sendCommand(){const i=document.getElementById('command');if(i.value.trim()){post('/api/command',{command:i.value.trim()});i.value=''}}
document.getElementById('command').addEventListener('keydown',e=>{if(e.key==='Enter')sendCommand()});
function link(id,item){const e=document.getElementById(id);e.textContent=(item.connected?'在线 ':'离线 ')+(item.ip||'');e.className='value '+(item.connected?'ok':'bad')}
async function poll(){if(polling)return;polling=true;try{const s=await (await fetch('/api/status',{cache:'no-store'})).json();link('maix',s.maix);link('esp',s.esp);const m=s.stm.rolling;const stmText=s.stm.connected?'在线 '+s.stm.live_count+'帧':(s.stm.tcp_connected?'TCP已连 / 无STM数据':'离线');document.getElementById('stm').textContent=stmText;document.getElementById('stm').className='value '+(s.stm.connected?'ok':'bad');document.getElementById('trace').textContent=s.trace.state+' / '+s.trace.dump_state;document.getElementById('panRms').textContent=m.err_x_rms+' px';document.getElementById('tiltRms').textContent=m.err_y_rms+' px';document.getElementById('lost').textContent=m.lost_pct+'%';document.getElementById('rate').textContent=m.rate_hz+' Hz';document.getElementById('zero').textContent=m.pan_zero_cross+' / '+m.tilt_zero_cross;const mt=s.maix.tx||{},ev=s.esp.vision||{},es=s.esp.status||{};document.getElementById('links').textContent='Maix seq='+(mt.seq??'--')+' mode='+(mt.mode??'--')+' xy='+(mt.x??'--')+','+(mt.y??'--')+' flags='+(mt.flags??'--')+'\nESP  seq='+(ev.seq??'--')+' xy='+(ev.x??'--')+','+(ev.y??'--')+' flags='+(ev.flags??'--')+' gaps='+(ev.seq_gaps??0)+' uartFail='+(ev.uart_write_fails??0)+'\nRelay '+(s.relay.enabled?'ON':'OFF')+' tx='+s.relay.tx+' dropped/stale='+s.relay.drops+'  TraceCtl='+(es.trace_control??0)+'  dbgRx/Tx='+(es.debug_rx??0)+'/'+(es.debug_tx??0)+'\nSTM live='+s.stm.live_count+' crcErr='+s.stm.live_crc_errors+' seqGaps='+s.stm.live_seq_gaps;document.getElementById('shell').textContent=s.shell.join('\n');document.getElementById('session').textContent=s.session_dir;document.getElementById('error').textContent=s.last_error||''}catch(e){document.getElementById('error').textContent=e}finally{polling=false}}
setInterval(poll,500);poll();
</script></body></html>"""


class DebugHttpHandler(BaseHTTPRequestHandler):
    state = None

    def log_message(self, format_string, *args):
        return

    def send_body(self, code, body, content_type="text/plain; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def read_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        return json.loads(self.rfile.read(length).decode("utf-8"))

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/":
            self.send_body(200, INDEX_HTML, "text/html; charset=utf-8")
        elif parsed.path == "/api/status":
            self.send_body(
                200, json.dumps(self.state.status(), ensure_ascii=False),
                "application/json; charset=utf-8")
        else:
            self.send_body(404, "not found\n")

    def do_POST(self):
        parsed = urlparse(self.path)
        try:
            if parsed.path == "/api/session/start":
                seconds = int(parse_qs(parsed.query).get("sec", ["60"])[0])
                path = self.state.start_record(seconds)
                self.send_body(200, f"记录已开始：{path}")
            elif parsed.path == "/api/record/stop":
                self.state.send_command("TRACE STOP")
                self.send_body(200, "已发送 TRACE STOP")
            elif parsed.path == "/api/trace/dump":
                self.state.request_trace_dump()
                self.send_body(200, "已发送 TRACE DUMP")
            elif parsed.path == "/api/command":
                command = self.read_json().get("command", "")
                self.state.send_command(command)
                self.send_body(200, f"已发送：{command}")
            else:
                self.send_body(404, "not found\n")
        except Exception as error:
            self.state.set_error(str(error))
            self.send_body(400, str(error))


def main():
    parser = argparse.ArgumentParser(description="三端云台实时调试服务")
    parser.add_argument("--host", default="127.0.0.1", help="本地网页监听地址")
    parser.add_argument("--port", type=int, default=8765, help="本地网页端口")
    parser.add_argument("--out-root", default=str(DEFAULT_OUTPUT_ROOT),
                        help="会话输出根目录")
    parser.add_argument("--no-auto-dump", action="store_true",
                        help="记录保存完成后不自动抓取STM Trace")
    parser.add_argument("--open-browser", action="store_true",
                        help="启动后打开本地网页")
    parser.add_argument("--control-relay", action="store_true",
                        help="热点隔离时由电脑冗余转发Maix控制帧")
    args = parser.parse_args()

    state = RuntimeState(args.out_root, auto_dump=not args.no_auto_dump)
    udp_receivers = UdpReceivers(state)
    control_relay = ControlRelay(state) if args.control_relay else None
    tcp_worker = EspTcpWorker(state)
    state.tcp_worker = tcp_worker
    state.control_relay = control_relay
    DebugHttpHandler.state = state
    server = ThreadingHTTPServer((args.host, args.port), DebugHttpHandler)
    server.daemon_threads = True

    udp_receivers.start()
    if control_relay is not None:
        control_relay.start()
    tcp_worker.start()
    url = f"http://{args.host}:{args.port}"
    print(f"[+] 本地调试页面: {url}")
    print(f"[+] 会话目录: {state.sessions.path}")
    print(f"[+] 等待 Maix UDP/{MAIX_PORT} 与 ESP UDP/{ESP_PORT}...")
    if args.open_browser:
        webbrowser.open(url)

    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        print("\n[*] 正在停止调试服务...")
    finally:
        server.server_close()
        udp_receivers.stop()
        if control_relay is not None:
            control_relay.stop()
        tcp_worker.stop()
        state.sessions.write_summary(state.status())
        state.sessions.close()


if __name__ == "__main__":
    main()
