"""Exercise page-triggered serial closure in the original waveform viewer."""

from http.server import ThreadingHTTPServer
import threading
import time
from types import SimpleNamespace
from unittest import TestCase, mock

from playwright.sync_api import expect, sync_playwright

from rx_protocol import demo_frame
from rx_viewer import Session, make_handler
from viewer_page_lease import PAGE_CLOSE_GRACE_S, PAGE_TIMEOUT_S, PageLeases


class SerialFixture:
    def __init__(self):
        self.closed = False
        self.in_waiting = 0

    def open(self):
        pass

    def read(self, count):
        return b""

    def reset_input_buffer(self):
        pass

    def close(self):
        self.closed = True


class OriginalViewerTest(TestCase):
    def test_idle_port_released_after_page_timeout_and_data_preserved(self):
        clock = [100.0]
        session = Session()
        session.page_leases = PageLeases(lambda: clock[0])
        page_id = "a" * 32
        session.snapshot(page_id=page_id)
        link = SerialFixture()
        session.link = link
        session.port = "COM_TEST"
        session.page_leases.port_opened()
        frame = demo_frame()
        session.frame = frame
        session.history.append({"sequence": 7, "range_mm": 300.0})
        clock[0] += PAGE_TIMEOUT_S + 0.1
        session.snapshot()  # A diagnostic read is not a browser heartbeat.
        session.tick()
        self.assertTrue(link.closed)
        self.assertIsNone(session.link)
        self.assertIs(session.frame, frame)
        self.assertEqual(len(session.history), 1)

    def test_chrome_pagehide_releases_idle_port(self):
        link = SerialFixture()
        session = Session()
        server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(session))
        stop = threading.Event()

        def worker():
            while not stop.wait(0.01):
                session.tick()

        poller = threading.Thread(target=worker, daemon=True)
        poller.start()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            ports = [SimpleNamespace(device="COM_TEST", description="Fixture")]
            with mock.patch("rx_viewer.serial.Serial", return_value=link), \
                 mock.patch("rx_viewer.list_ports.comports", return_value=ports), sync_playwright() as playwright:
                browser = playwright.chromium.launch(channel="chrome", headless=True)
                try:
                    page = browser.new_page()
                    page.goto(f"http://127.0.0.1:{server.server_port}/")
                    expect(page.locator("#port")).to_have_value("COM_TEST")
                    page.locator("#connect").click()
                    expect(page.locator("#connect")).to_have_text("断开")
                    page.goto("about:blank")
                    limit = time.monotonic() + PAGE_CLOSE_GRACE_S + 1.0
                    while not link.closed and time.monotonic() < limit:
                        time.sleep(0.02)
                    self.assertTrue(link.closed, "Original viewer did not release the port after pagehide.")
                finally:
                    browser.close()
        finally:
            stop.set()
            poller.join(timeout=1)
            server.shutdown()
            server.server_close()
            session.disconnect()
