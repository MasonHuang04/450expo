"""Exercise the local page and both serial modes on a simulated device."""

import csv
import io
import struct
import threading
import time
from types import SimpleNamespace
from unittest import TestCase

from playwright.sync_api import expect, sync_playwright

from rx_protocol import Frame, crc16, encode_frame
from rx_viewer import Session, ViewerServer, make_handler
from serial_session import INVALID_DISTANCE
from viewer_page_lease import PAGE_CLOSE_GRACE_S, PAGE_TIMEOUT_S


class SerialFixture:
    def __init__(self, round_us=None):
        self.commands = []
        self.pending = bytearray()
        self.next_frame = None
        self.sequence = 0
        self.closed = False
        self.algorithm = 4
        self.round_us = round_us
        self.period_s = .084 if round_us is not None else .1

    def send_timing(self, round_us):
        packet = struct.pack("<2sIIH", b"DT", self.sequence, round_us, self.algorithm)
        self.pending.extend(packet + struct.pack("<H", crc16(packet)))

    @property
    def in_waiting(self):
        now = time.monotonic()
        while self.next_frame is not None and now >= self.next_frame:
            self.sequence += 1
            value = INVALID_DISTANCE if self.sequence == 3 else 250250
            packet = struct.pack("<2sII", b"DR", self.sequence, value)
            self.pending.extend(packet + struct.pack("<H", crc16(packet)))
            if self.round_us is not None:
                self.send_timing(self.round_us)
            self.next_frame += self.period_s
        return len(self.pending)

    def read(self, size):
        data = bytes(self.pending[:size])
        del self.pending[:size]
        return data

    def write(self, data):
        self.commands.append(data)
        if data == b"D":
            self.sequence = 0
            self.next_frame = time.monotonic() + self.period_s
        elif data == b"s":
            self.next_frame = None
            if self.round_us is not None:
                self.send_timing(0)
        elif data in (b"c", b"C"):
            assert self.next_frame is None
            iq = data == b"c"
            frame = Frame(
                100 if iq else 101, 31250 if iq else 500000, 0x2E if iq else 0x27,
                (10, 100, -80, 20) * 256 if iq else (2048, 0, 4095, 2200) * 4096,
                tx_start_sample=1, chirp_start_hz=38000, chirp_end_hz=42000,
                chirp_duration_us=20000, adc_sample_rate_hz=500000, sound_speed_mm_s=343000,
                algorithm=self.algorithm, payload_format=int(iq), samples_q=(30, 60, 90, 25) * 256 if iq else (),
                temperature_centi_c=3100, beat_millihz=350000, dsp_cycles=8120000,
                range_candidate_mm=300,
            )
            self.pending.extend(encode_frame(frame))
        return len(data)

    def reset_input_buffer(self):
        self.pending.clear()

    def close(self):
        self.closed = True


def fixture_ports():
    return [SimpleNamespace(device="COM_TEST", description="USB-UART fixture")]


class WebViewerTest(TestCase):
    def test_quiet_uart_shows_last_result_and_recovers(self):
        link = SerialFixture()
        session = Session(serial_factory=lambda *_a, **_kw: link, ports=fixture_ports)
        server = ViewerServer(("127.0.0.1", 0), make_handler(session))
        stop = threading.Event()

        def worker():
            while not stop.wait(0.006):
                session.tick()

        threading.Thread(target=worker, daemon=True).start()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            with sync_playwright() as playwright:
                browser = playwright.chromium.launch(channel="chrome", headless=True)
                try:
                    page = browser.new_page()
                    page.goto(f"http://127.0.0.1:{server.server_port}/")
                    expect(page.locator("#port")).to_have_value("COM_TEST")
                    page.locator("#connect").click()
                    page.locator("#continuous").click()
                    expect(page.locator("#distance")).to_have_text("候选距离 250.25 mm")
                    with session.lock:
                        link.next_frame = None
                    expect(page.locator("#distance")).to_have_text("上次距离 250.25 mm")
                    expect(page.locator("#frameinfo")).to_contain_text("历史结果")
                    self.assertEqual(session.io.mode, "distance")
                    with session.lock:
                        link.sequence = 10
                        link.next_frame = time.monotonic()
                    expect(page.locator("#distance")).to_have_text("候选距离 250.25 mm")
                    with session.lock:
                        link.next_frame = None
                    expect(page.locator("#status")).to_contain_text("距离帧已中断")
                    expect(page.locator("#distance")).to_have_text("上次距离 250.25 mm")
                    self.assertEqual(link.commands[-1], b"s")
                    self.assertEqual(session.io.history[-1].distance_mm, 250.25)
                finally:
                    browser.close()
        finally:
            stop.set()
            server.shutdown()
            server.server_close()
            session.disconnect()

    def test_distance_display_fit_csv_and_waveforms(self):
        link = SerialFixture(round_us=80000)
        link.algorithm = 9
        session = Session(serial_factory=lambda *_a, **_kw: link, ports=fixture_ports)
        server = ViewerServer(("127.0.0.1", 0), make_handler(session))
        stop = threading.Event()

        def worker():
            while not stop.wait(0.006):
                session.tick()

        threading.Thread(target=worker, daemon=True).start()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            with sync_playwright() as playwright:
                browser = playwright.chromium.launch(channel="chrome", headless=True)
                try:
                    self.check_page(browser, server.server_port, link, session)
                finally:
                    browser.close()
        finally:
            stop.set()
            server.shutdown()
            server.server_close()
            session.disconnect()

    def check_page(self, browser, port, link, session):
        page = browser.new_page(accept_downloads=True)
        errors = []
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.goto(f"http://127.0.0.1:{port}/")
        expect(page.locator("#mode")).to_have_value("distance")
        expect(page.locator("#wavepanel")).to_be_hidden()
        expect(page.locator("#port")).to_have_value("COM_TEST")
        page.locator("#connect").click()
        expect(page.locator("#continuous")).to_be_enabled()
        expect(page.locator("#acquire")).to_be_disabled()
        page.locator("#continuous").click()
        expect(page.locator("#source")).to_contain_text("仅距离")
        expect(page.locator("#distance")).to_contain_text("250.25 mm")
        expect(page.locator("#methodinfo")).to_contain_text("Hann · FFT + Bluestein CZT (1024)")
        expect(page.locator("#timinginfo")).to_contain_text("80.00 ms (12.50 Hz)")
        expect(page.locator("#timinginfo")).to_contain_text("最快有效轮次 12.50 Hz")
        page.wait_for_function(r"""() =>
            Number(document.querySelector('#frameinfo').textContent.match(/帧 (\d+)/)?.[1]) >= 21""")
        rate = float(page.locator("#frameinfo").inner_text().split()[-2])
        self.assertTrue(11.6 <= rate <= 12.3, rate)
        expect(page.locator("#counters")).to_contain_text("无效距离 1 帧")
        self.assertEqual(set(link.commands), {b"D", b"K"})
        page.locator("#fit-enabled").check()
        page.locator("#fit-a").fill("2")
        page.locator("#fit-b").fill("5")
        expect(page.locator("#distance")).to_contain_text("505.50 mm")
        page.locator("#fit-enabled").uncheck()
        link.algorithm = 13
        expect(page.locator("#methodinfo")).to_contain_text("Hann · FFT + Bluestein CZT (33)")
        with page.expect_download() as ui_download:
            page.locator("#savehistory").click()
        text = ui_download.value.path().read_text(encoding="utf-8-sig")
        rows = list(csv.DictReader(io.StringIO(text)))
        self.assertEqual(rows[0]["range_mm"], "250.25")
        self.assertEqual(rows[0]["round_us"], "80000")
        self.assertEqual(rows[0]["round_hz"], "12.5")
        self.assertEqual(rows[0]["algorithm"], "9")
        self.assertTrue(any(row["algorithm"] == "13" for row in rows))
        self.assertEqual(rows[2]["range_mm"], "")
        self.assertEqual(rows[2]["status"], "invalid")

        page.locator("#continuous").click()
        expect(page.locator("#mode")).to_be_enabled()
        expect(page.locator("#distance")).to_have_text("上次距离 250.25 mm")
        self.assertEqual(link.commands[-1], b"s")
        page.locator("#mode").select_option("chirp")
        expect(page.locator("#acquire")).to_be_enabled()
        page.locator("#acquire").click()
        expect(page.locator("#frameinfo")).to_contain_text("1024 个 I/Q 点")
        expect(page.locator("#timinginfo")).to_be_hidden()
        expect(page.locator("#wavepanel")).to_be_visible()
        expect(page.locator("#spectrumpanel")).to_be_visible()
        self.assertEqual(link.commands[-1], b"c")
        for method, window, variant in (
            (10, "Hann", "局部 CZT"), (11, "Kaiser β=4", "局部 CZT"),
            (12, "Kaiser β=4", "Bluestein CZT"), (13, "Hann", "Bluestein CZT"),
        ):
            link.algorithm = method
            page.locator("#acquire").click()
            expect(page.locator("#methodinfo")).to_have_text(f"MCU · {window} · FFT + {variant} (33)")
            self.assertEqual(session.snapshot()["frame"]["spectrum_window"], window)
        page.locator("#mode").select_option("chirp_raw")
        page.locator("#acquire").click()
        expect(page.locator("#frameinfo")).to_contain_text("16384 个 ADC 点")
        expect(page.locator("#stats")).to_contain_text("8192")
        expect(page.locator("#spectrumpanel")).to_be_hidden()
        self.assertEqual(link.commands[-1], b"C")
        other = browser.new_page()
        other.goto(f"http://127.0.0.1:{port}/")
        expect(other.locator("#connect")).to_have_text("断开")
        self.leave_page(page, session)
        other.wait_for_timeout((PAGE_CLOSE_GRACE_S + 0.25) * 1000)
        self.assertFalse(link.closed)
        self.leave_page(other, session)
        limit = time.monotonic() + PAGE_CLOSE_GRACE_S + 1.0
        while not link.closed and time.monotonic() < limit:
            time.sleep(0.02)
        self.assertTrue(link.closed, "The last pagehide should release the port before the fallback timeout.")
        self.assertFalse(errors, errors)

    def leave_page(self, page, session):
        # Chromium may hand keepalive requests off to the browser process
        # as the document navigates away. Verify the server received it.
        page_id = page.evaluate("pageId")
        page.goto("about:blank")
        limit = time.monotonic() + 0.8
        while time.monotonic() < limit:
            with session.lock:
                lease = session.page_leases.leases.get(page_id)
                if lease is not None and lease.closing:
                    return
            time.sleep(0.02)
        self.fail("The server did not receive the pagehide notification.")

    def test_closed_page_stops_stream(self):
        link = SerialFixture()
        clock = [100.0]
        session = Session(clock=lambda: clock[0], serial_factory=lambda *_a, **_kw: link,
                          ports=fixture_ports)
        session.snapshot(page_id="a" * 32)
        session.connect("COM_TEST")
        session.set_auto(True, "distance")
        clock[0] += PAGE_TIMEOUT_S + 0.2
        session.tick()
        self.assertEqual(link.commands, [b"D", b"s"])
        self.assertIsNone(session.io.link)
        self.assertTrue(link.closed)
        self.assertIn("串口已自动释放", session.io.status)

    def test_reload_and_late_poll_on_closing_page(self):
        link = SerialFixture()
        clock = [100.0]
        session = Session(clock=lambda: clock[0], serial_factory=lambda *_a, **_kw: link,
                          ports=fixture_ports)
        first, second = "a" * 32, "b" * 32
        session.snapshot(page_id=first)
        session.connect("COM_TEST")
        session.close_page(first)
        session.snapshot(page_id=first)  # A queued response must not renew a closed page.
        clock[0] += PAGE_CLOSE_GRACE_S / 2
        session.snapshot(page_id=second)
        clock[0] += PAGE_CLOSE_GRACE_S
        session.tick()
        self.assertFalse(link.closed, "The reloaded page should keep the connection.")
        session.close_page(second)
        session.snapshot(page_id=second)
        clock[0] += PAGE_CLOSE_GRACE_S + 0.1
        session.tick()
        self.assertTrue(link.closed)
        self.assertEqual(link.commands, [])

    def test_port_rejects_duplicate_listener(self):
        with ViewerServer(("127.0.0.1", 0), make_handler(Session())) as server:
            with self.assertRaises(OSError):
                with ViewerServer(("127.0.0.1", server.server_port), make_handler(Session())):
                    pass
