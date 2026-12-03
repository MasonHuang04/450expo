"""Local HTTP interface for the distance-only and waveform serial modes."""

import argparse
from collections import deque
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
from urllib.request import urlopen

import numpy as np
import serial
from serial.tools import list_ports

from rx_protocol import demo_frame, range_precise_mm, temperature_status
from serial_session import SerialSession

sys.path.insert(1, str(Path(__file__).resolve().parents[1] / "tools"))
from viewer_page_lease import PageLeases, require_page_id, state_query


DEFAULT_PORT = 8767
HISTORY_LIMIT = 650
DEBUG_MODES = {
    "rx": "仅接收 RX",
    "burst": "40 kHz 短脉冲 TX+RX",
    "chirp": "Chirp · 1024 对 I/Q",
    "chirp_raw": "Chirp · 16384 原始 ADC 点",
}
PAGE_FILE = Path(__file__).with_name("viewer.html")


class ViewerServer(ThreadingHTTPServer):
    allow_reuse_address = False

    def server_bind(self):
        exclusive = getattr(socket, "SO_EXCLUSIVEADDRUSE", None)
        if exclusive is not None:
            self.socket.setsockopt(socket.SOL_SOCKET, exclusive, 1)
        super().server_bind()


def open_serial(port, **options):
    # Match the original viewer so opening the port does not assert reset lines.
    link = serial.Serial(port=None, xonxoff=False, rtscts=False, dsrdtr=False, **options)
    link.dtr = link.rts = False
    link.port = port
    try:
        link.open()
        link.reset_input_buffer()
    except OSError:
        link.close()
        raise
    return link


class Session:
    def __init__(self, clock=time.monotonic, serial_factory=open_serial, ports=list_ports.comports):
        self.lock = threading.RLock()
        self.clock = clock
        self.serial_factory = serial_factory
        self.list_ports = ports
        self.io = SerialSession(clock, serial_factory)
        self.mode = "distance"
        self.debug_auto = False
        self.next_debug = 0.0
        self.frame = None
        self.revision = 0
        self.frames_received = 0
        self.wave_history = deque(maxlen=HISTORY_LIMIT)
        self.wave_origin = None
        self.distance_started = 0.0
        self.page_leases = PageLeases(clock)

    def connect(self, port):
        with self.lock:
            if port not in {item.device for item in self.list_ports()}:
                raise ValueError("端口不存在。请接入 USB-UART 后刷新端口列表。")
            self.disconnect()
            self.io = SerialSession(self.clock, self.serial_factory)
            self.io.connect(port)
            self.page_leases.port_opened()
            self.frame = None
            self.frames_received = 0
            self.mode = "distance"
            self.wave_history.clear()
            self.wave_origin = None
            self.revision += 1
            if self.io.link is None:
                raise ValueError(self.io.status)

    def disconnect(self, message="串口已断开。"):
        with self.lock:
            self.debug_auto = False
            self.io.disconnect(message)

    def _require_ready(self):
        if self.io.link is None:
            raise ValueError("请先连接串口。")
        if not self.io.ready:
            raise ValueError("请先停止连续测距，并等待当前采集结束。")

    def _capture(self, mode):
        self._require_ready()
        self.io.capture(DEBUG_MODES[mode])
        if self.io.mode != "debug":
            raise ValueError(self.io.status)
        if self.mode == "distance":
            self.frame = None
            self.revision += 1
        self.mode = mode

    def request(self, mode):
        if not isinstance(mode, str) or mode not in DEBUG_MODES:
            raise ValueError("请选择波形调试模式后单次采集。")
        with self.lock:
            self.debug_auto = False
            self._capture(mode)

    def set_auto(self, enabled, mode):
        with self.lock:
            if not enabled:
                self.debug_auto = False
                if self.io.mode == "distance":
                    self.io.stop_distance()
                elif self.io.mode == "debug":
                    self.io.status = "已停止连续采集，等待当前调试帧。"
                return
            if not isinstance(mode, str) or (mode != "distance" and mode not in DEBUG_MODES):
                raise ValueError("未知采集模式。")
            self._require_ready()
            if mode == "distance":
                self.io.start_distance()
                if self.io.mode != "distance":
                    raise ValueError(self.io.status)
                self.debug_auto = False
                self.mode = mode
                self.frame = None
                self.distance_started = time.time()
                self.revision += 1
            else:
                self._capture(mode)
                self.debug_auto = True

    def show_demo(self):
        with self.lock:
            if self.io.link is not None:
                raise ValueError("请先断开串口，再查看离线演示。")
            self.mode = "rx"
            self.frame = demo_frame()
            self.io.status = "离线演示：合成 40 kHz 数据。"
            self.revision += 1

    def _record_wave(self, frame, now):
        self.frame = frame
        self.frames_received += 1
        self.revision += 1
        if frame.flags & 4 and not (frame.demo or frame.flags & 16):
            if self.wave_origin is None:
                self.wave_origin = now
            value = range_precise_mm(frame)
            self.wave_history.append({
                "elapsed_s": now - self.wave_origin, "timestamp_s": time.time(),
                "sequence": frame.sequence, "range_mm": value, "valid": value is not None,
                "beat_hz": frame.beat_millihz / 1000, "peak_ratio": frame.peak_ratio_x100 / 100,
                "dsp_ms": frame.dsp_cycles / 170000, "temperature_status": temperature_status(frame),
                "sound_speed_mm_s": frame.sound_speed_mm_s, "algorithm": frame.algorithm,
            })

    def tick(self):
        with self.lock:
            now = self.clock()
            if self.page_leases.release_due() and self.io.link is not None:
                self.disconnect("页面已关闭或失去连接，串口已自动释放。")
                return
            count, previous_mode = self.io.distance_total, self.io.mode
            timed_count = self.io.distance_timings
            self.io.poll()
            new_count = self.io.distance_total - count
            if new_count > 0:
                self.frames_received += new_count
            self.revision += new_count + self.io.distance_timings - timed_count
            if previous_mode == "debug" and self.io.mode == "idle":
                if self.io.debug_frame is None:
                    self.debug_auto = False
                else:
                    self._record_wave(self.io.debug_frame, now)
                    self.next_debug = self.clock() + 0.05
            if not self.io.link:
                self.debug_auto = False
            elif self.debug_auto and self.io.ready and now >= self.next_debug:
                try:
                    self._capture(self.mode)
                except ValueError:
                    self.debug_auto = False

    @staticmethod
    def _waveform_payload(frame):
        payload = asdict(frame)
        payload["temperature_status"] = temperature_status(frame)
        payload["range_precise_mm"] = range_precise_mm(frame)
        if frame.payload_format == 1:
            x = np.asarray(frame.samples) + 1j * np.asarray(frame.samples_q)
            hann = frame.algorithm in (0, 1, 2, 7, 9, 10, 13)
            window = np.hanning(len(x)) if hann else np.kaiser(len(x), 4)
            power = np.abs(np.fft.fft(x * window)) ** 2
            bins = np.arange(len(x) // 2 + 1)
            folded = np.maximum(power[bins], power[-bins])
            peak = max(float(folded.max()), 1e-12)
            payload["spectrum_db"] = (10 * np.log10(np.maximum(folded, 1e-12) / peak)).tolist()
            payload["spectrum_window"] = "Hann" if hann else "Kaiser β=4"
        return payload

    def close_page(self, page_id):
        with self.lock:
            self.page_leases.close(page_id)

    def snapshot(self, revision=-1, page_id=None):
        with self.lock:
            self.page_leases.seen(page_id)
            distance_mode = self.mode == "distance"
            changed = revision != self.revision
            frame = None
            history = None
            if changed and distance_mode:
                history = [{
                    "elapsed_s": record.elapsed_s,
                    "timestamp_s": self.distance_started + record.elapsed_s,
                    "sequence": record.sequence, "range_mm": record.distance_mm,
                    "valid": record.distance_mm is not None, "status": record.status,
                    "algorithm": record.algorithm, "round_us": record.round_us, "round_hz": record.round_hz,
                } for record in list(self.io.history)[-HISTORY_LIMIT:]]
                if history:
                    frame = {"kind": "distance", **history[-1]}
            elif changed:
                history = list(self.wave_history)
                frame = self._waveform_payload(self.frame) if self.frame is not None else None
            parser = self.io.waveform_parser
            return {
                "connected": self.io.link is not None, "port": self.io.port,
                "auto": self.io.mode == "distance" or self.debug_auto,
                "waiting": self.io.mode in ("debug", "stopping"),
                "status": self.io.status, "auto_mode": self.mode, "history": history,
                "bytes_received": self.io.bytes_received, "frames_received": self.frames_received,
                "distance_invalid": self.io.distance_invalid if distance_mode else None,
                "frequency_hz": self.io.frequency_hz if distance_mode else None,
                "distance_best_round_us": self.io.distance_best_round_us if distance_mode else None,
                "distance_live": self.io.distance_live if distance_mode else False,
                "bad_crc": self.io.distance_parser.bad_crc if distance_mode else parser.bad_crc,
                "bad_headers": 0 if distance_mode else parser.bad_headers,
                "last_header_error": "" if distance_mode else parser.last_header_error,
                "last_header_hex": "" if distance_mode else parser.last_header_hex,
                "revision": self.revision,
                "frame": frame,
            }


def make_handler(session):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, status, content, content_type="application/json; charset=utf-8"):
            if not isinstance(content, bytes):
                content = json.dumps(content, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(content)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def local_request(self):
            host = self.headers.get("Host", "")
            allowed = {f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}"}
            origin = self.headers.get("Origin")
            return host in allowed and (not origin or origin == "http://" + host)

        def do_GET(self):
            if not self.local_request():
                self.send(403, {"error": "Local access only"})
            elif self.path == "/":
                self.send(200, PAGE_FILE.read_bytes(), "text/html; charset=utf-8")
            elif self.path == "/api/health":
                self.send(200, {"tool": "tool_disonly"})
            elif self.path == "/api/ports":
                self.send(200, {"serial_available": True, "ports": [
                    {"port": item.device, "description": item.description}
                    for item in session.list_ports()
                ]})
            elif self.path.partition("?")[0] == "/api/state":
                try:
                    revision, page_id = state_query(self.path.partition("?")[2],
                                                    self.headers.get("Sec-Fetch-Site"))
                except ValueError as exc:
                    self.send(400, {"error": str(exc)})
                    return
                self.send(200, session.snapshot(revision, page_id))
            else:
                self.send(404, {"error": "Not found"})

        def do_POST(self):
            if not self.local_request() or self.headers.get("X-RX-Viewer") != "1":
                self.send(403, {"error": "Local viewer requests only"})
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 <= length <= 1024:
                    raise ValueError("请求长度不正确。")
                data = json.loads(self.rfile.read(length) or b"{}")
                if not isinstance(data, dict):
                    raise ValueError("请求格式不正确。")
                if self.path == "/api/connect":
                    session.connect(str(data.get("port", "")))
                elif self.path == "/api/disconnect":
                    session.disconnect()
                elif self.path == "/api/page/close":
                    session.close_page(require_page_id(data.get("page")))
                elif self.path == "/api/request":
                    session.request(data.get("mode", "rx"))
                elif self.path == "/api/auto":
                    if not isinstance(data.get("enabled"), bool):
                        raise ValueError("连续采集状态不正确。")
                    session.set_auto(data["enabled"], data.get("mode", "distance"))
                elif self.path == "/api/demo":
                    session.show_demo()
                else:
                    self.send(404, {"error": "Not found"})
                    return
                self.send(200, {"ok": True})
            except (ValueError, OSError) as exc:
                self.send(400, {"error": str(exc)})

    return Handler


def open_chrome(url):
    for name in ("ProgramFiles", "ProgramFiles(x86)", "LOCALAPPDATA"):
        parent = os.environ.get(name)
        if parent:
            chrome = Path(parent) / "Google/Chrome/Application/chrome.exe"
            if chrome.is_file():
                subprocess.Popen([str(chrome), url])
                return
    print(f"Open this address in your browser: {url}", flush=True)


def already_running(url):
    try:
        with urlopen(url + "api/health", timeout=0.6) as response:
            return json.load(response) == {"tool": "tool_disonly"}
    except (OSError, ValueError):
        return False


def open_running_viewer(url, no_browser):
    if not already_running(url):
        return False
    print(f"tool_disonly is already running at {url}", flush=True)
    if not no_browser:
        open_chrome(url)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--check", action="store_true", help="check local dependencies")
    args = parser.parse_args()
    if args.check:
        print(f"Ready: pyserial {serial.__version__}, NumPy {np.__version__}")
        return
    url = f"http://127.0.0.1:{args.port}/"
    if args.port and open_running_viewer(url, args.no_browser):
        return
    session = Session()
    try:
        server = ViewerServer(("127.0.0.1", args.port), make_handler(session))
    except OSError as exc:
        if args.port and open_running_viewer(url, args.no_browser):
            return
        raise SystemExit(f"Unable to open the viewer: {exc}. Try --port 0.") from exc
    stop = threading.Event()

    def poll_serial():
        while not stop.wait(0.01):
            session.tick()

    worker = threading.Thread(target=poll_serial, daemon=True)
    worker.start()
    url = f"http://127.0.0.1:{server.server_port}/"
    print(f"tool_disonly: {url}\nKeep this window open. Press Ctrl+C to stop.", flush=True)
    try:
        if not args.no_browser:
            open_chrome(url)
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        worker.join(timeout=1)
        session.disconnect()
        server.server_close()


if __name__ == "__main__":
    main()
