"""Serial session for distance-only results and opt-in waveform captures."""

import csv
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
import struct
import time

import serial

from rx_protocol import FrameParser, crc16


DISTANCE_PACKET = struct.Struct("<2sIIH")
DISTANCE_MAGIC = b"DR"
DISTANCE_TIMING_PACKET = struct.Struct("<2sIIHH")
DISTANCE_TIMING_MAGIC = b"DT"
INVALID_DISTANCE = 0xFFFFFFFF
DEADLINE_MISS = 0xFFFFFFFE
DEBUG_COMMANDS = {
    "仅接收 RX": b"r",
    "40 kHz 短脉冲 TX+RX": b"b",
    "Chirp · 1024 对 I/Q": b"c",
    "Chirp · 16384 原始 ADC 点": b"C",
}


@dataclass(frozen=True)
class DistanceTiming:
    sequence: int
    round_us: int
    algorithm: int


class DistanceParser:
    def __init__(self):
        self.pending = bytearray()
        self.bad_crc = 0

    def feed(self, chunk):
        self.pending.extend(chunk)
        frames = []
        while True:
            starts = [start for magic in (DISTANCE_MAGIC, DISTANCE_TIMING_MAGIC)
                      if (start := self.pending.find(magic)) >= 0]
            if not starts:
                self.pending[:] = self.pending[-1:] if self.pending.endswith(b"D") else b""
                break
            del self.pending[:min(starts)]
            is_timing = self.pending.startswith(DISTANCE_TIMING_MAGIC)
            packet = DISTANCE_TIMING_PACKET if is_timing else DISTANCE_PACKET
            if len(self.pending) < packet.size:
                break
            fields = packet.unpack_from(self.pending)
            if crc16(self.pending[:packet.size - 2]) != fields[-1]:
                self.bad_crc += 1
                del self.pending[0]
                continue
            frames.append(DistanceTiming(*fields[1:-1]) if is_timing else fields[1:-1])
            del self.pending[:packet.size]
        return frames


@dataclass(frozen=True)
class DistanceRecord:
    elapsed_s: float
    sequence: int
    distance_mm: float | None
    status: str
    round_us: int | None = None
    algorithm: int = 65535

    @property
    def round_hz(self):
        return 1_000_000 / self.round_us if self.round_us else None


class SerialSession:
    KEEPALIVE_S = 0.5
    DISTANCE_FRESH_S = 0.5
    DISTANCE_TIMEOUT_S = 2.5
    DEBUG_TIMEOUT_S = 8.0
    STOP_GAP_S = 0.12

    def __init__(self, clock=time.monotonic, serial_factory=serial.Serial):
        self.clock = clock
        self.serial_factory = serial_factory
        self.link = None
        self.port = None
        self.mode = "idle"
        self.status = "请选择板卡串口。"
        self.distance_parser = DistanceParser()
        self.waveform_parser = FrameParser()
        self.history = deque(maxlen=3600)
        self.frame_times = deque(maxlen=21)
        self.distance_mm = None
        self.distance_seq = None
        self.distance_total = 0
        self.distance_invalid = 0
        self.distance_timings = 0
        self.distance_best_round_us = None
        self.debug_frame = None
        self.debug_bytes = 0
        self.bytes_received = 0
        self._origin = 0.0
        self._deadline = 0.0
        self._heartbeat = 0.0
        self._last_write = 0.0
        self._stop_at = 0.0
        self._stop_sent = False
        self._stop_message = ""

    @property
    def ready(self):
        return self.link is not None and self.mode == "idle"

    @property
    def frequency_hz(self):
        if self.mode != "distance" or len(self.frame_times) < 4:
            return None
        elapsed = self.frame_times[-1] - self.frame_times[0]
        return (len(self.frame_times) - 1) / elapsed if elapsed > 0 else None

    @property
    def distance_live(self):
        last_round_us = self.history[-1].round_us if self.history else None
        fresh_for = max(self.DISTANCE_FRESH_S, 2 * (last_round_us or 0) / 1_000_000)
        return bool(self.link is not None and self.mode == "distance" and self.frame_times and
                    self.clock() - self.frame_times[-1] <= fresh_for)

    def connect(self, port):
        if self.link is not None:
            return
        try:
            self.link = self.serial_factory(port, baudrate=115200, timeout=0, write_timeout=0.08)
        except (OSError, ValueError) as exc:
            self.status = f"无法打开 {port}。请检查接线和串口占用。{exc}"
            return
        self.port = port
        self.status = f"{port} 已连接。"

    def disconnect(self, message="串口已断开。"):
        link = self.link
        if link is not None:
            if self.mode in ("distance", "stopping"):
                try:
                    self._write(b"s")
                except OSError:
                    # The MCU stops when the last keepalive expires.
                    pass
            try:
                link.close()
            except OSError:
                pass
        self.link = None
        self.port = None
        self.mode = "idle"
        self.distance_mm = None
        self.status = message

    def _write(self, command):
        if self.link.write(command) != len(command):
            raise serial.SerialTimeoutException("串口命令发送不完整")
        self._last_write = self.clock()

    def start_distance(self):
        if not self.ready:
            return
        self.distance_parser = DistanceParser()
        self.history.clear()
        self.frame_times.clear()
        self.distance_mm = self.distance_seq = None
        self.distance_total = self.distance_invalid = 0
        self.distance_timings = 0
        self.distance_best_round_us = None
        try:
            self.link.reset_input_buffer()
            self._write(b"D")
        except OSError as exc:
            self.disconnect(f"无法启动测距。{exc}")
            return
        self.mode = "distance"
        self._origin = self._last_write
        self._deadline = self._last_write + self.DISTANCE_TIMEOUT_S
        self._heartbeat = self._last_write + self.KEEPALIVE_S
        self.status = "正在等待首帧距离。"

    def stop_distance(self, message="连续测距已停止。"):
        if self.mode != "distance":
            return
        self.mode = "stopping"
        self.distance_mm = None
        self._stop_message = message
        self._stop_sent = False
        # UART4 is polled by the MCU. Space STOP after a recent keepalive.
        self._stop_at = max(self.clock(), self._last_write + self.STOP_GAP_S)
        self.status = "正在停止测距。"

    def capture(self, name):
        if not self.ready:
            return
        command = DEBUG_COMMANDS[name]
        self.waveform_parser = FrameParser()
        self.debug_frame = None
        self.debug_bytes = 0
        try:
            self.link.reset_input_buffer()
            self._write(command)
        except OSError as exc:
            self.disconnect(f"调试命令发送失败。{exc}")
            return
        self.mode = "debug"
        self._deadline = self._last_write + self.DEBUG_TIMEOUT_S
        self.status = f"正在采集 {name}。"

    def _receive_distance(self, data, now):
        for message in self.distance_parser.feed(data):
            if isinstance(message, DistanceTiming):
                if message.round_us == 0:
                    if self.mode == "stopping" and self._stop_sent:
                        self.mode = "idle"
                        self.status = self._stop_message
                        return
                    continue
                if not self.history or self.history[-1].sequence != message.sequence:
                    continue
                record = self.history[-1]
                if record.round_us is not None:
                    continue
                self.history[-1] = replace(record, round_us=message.round_us, algorithm=message.algorithm)
                if self.distance_timings == 0 and self.mode == "stopping" and self._stop_sent:
                    self._stop_at = self._last_write + self.DISTANCE_TIMEOUT_S
                self.distance_timings += 1
                if record.distance_mm is not None:
                    best = self.distance_best_round_us
                    if best is None or message.round_us < best:
                        self.distance_best_round_us = message.round_us
                continue

            sequence, range_um = message
            if sequence == self.distance_seq:
                continue
            self.distance_seq = sequence
            self.distance_total += 1
            self.frame_times.append(now)
            self._deadline = now + self.DISTANCE_TIMEOUT_S
            if range_um == DEADLINE_MISS:
                kind = "deadline"
            elif range_um == INVALID_DISTANCE:
                kind = "invalid"
            else:
                kind = "valid"
            distance_mm = range_um / 1000 if kind == "valid" else None
            self.history.append(DistanceRecord(now - self._origin, sequence, distance_mm, kind))
            self.distance_invalid += kind != "valid"
            if self.mode != "distance":
                continue
            self.distance_mm = distance_mm
            if kind == "deadline":
                self.stop_distance("旧版固件触发 100 ms 预算保护，测距已停止。")
                return
            self.status = "连续测距中。" if kind == "valid" else "本帧无有效距离。"

    def _receive_debug(self, data):
        self.debug_bytes += len(data)
        frames = self.waveform_parser.feed(data)
        if frames:
            self.debug_frame = frames[-1]
            self.mode = "idle"
            self.status = "已收到调试帧，可查看波形或保存 CSV。"

    def poll(self):
        if self.link is None:
            return
        now = self.clock()
        try:
            available = self.link.in_waiting
            if available:
                data = self.link.read(min(available, 65536))
                self.bytes_received += len(data)
                if self.mode in ("distance", "stopping"):
                    self._receive_distance(data, now)
                elif self.mode == "debug":
                    self._receive_debug(data)
            if self.mode == "distance":
                if now >= self._deadline:
                    message = ("距离帧已中断。"
                               if self.distance_total else "未收到距离帧，请确认板卡运行仅距离固件。")
                    self.stop_distance(message)
                elif now >= self._heartbeat:
                    self._write(b"K")
                    self._heartbeat = self._last_write + self.KEEPALIVE_S
            if self.mode == "stopping" and now >= self._stop_at:
                if not self._stop_sent:
                    self._write(b"s")
                    self._stop_sent = True
                    # Measured rounds can exceed the legacy stop guard. Wait
                    # for the board's confirmation before offering another mode.
                    wait = self.DISTANCE_TIMEOUT_S if self.distance_timings or not self.history else self.STOP_GAP_S
                    self._stop_at = self._last_write + wait
                elif self.distance_timings:
                    self.disconnect("未收到板卡停止确认，串口已释放。")
                else:
                    self.mode = "idle"
                    self.status = self._stop_message
            if self.mode == "debug" and now >= self._deadline:
                self.mode = "idle"
                self.status = "调试帧接收超时，请检查板卡和串口。"
        except OSError as exc:
            self.disconnect(f"串口通信中断。{exc}")

    def save_distances(self, path):
        with Path(path).open("w", encoding="utf-8-sig", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(("elapsed_s", "sequence", "distance_mm", "status", "algorithm", "round_us", "round_hz"))
            for record in self.history:
                distance = "" if record.distance_mm is None else f"{record.distance_mm:.3f}"
                writer.writerow((f"{record.elapsed_s:.6f}", record.sequence, distance, record.status,
                                 record.algorithm, record.round_us, record.round_hz))
