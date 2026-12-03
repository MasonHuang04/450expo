"""Distance packets and timing tests; every serial link is simulated."""

import ctypes
import os
from pathlib import Path
import random
import shutil
import struct
import subprocess
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase, SkipTest

from rx_protocol import crc16
from rx_viewer import Session
from serial_session import DEADLINE_MISS, INVALID_DISTANCE, DistanceParser, DistanceTiming, SerialSession


def packet(sequence, micrometres):
    data = struct.pack("<2sII", b"DR", sequence, micrometres)
    return data + struct.pack("<H", crc16(data))


def timing_packet(sequence, round_us, algorithm=9):
    data = struct.pack("<2sIIH", b"DT", sequence, round_us, algorithm)
    return data + struct.pack("<H", crc16(data))


class MemorySerial:
    def __init__(self):
        self.pending = bytearray()
        self.commands = []
        self.closed = False
        self.error = False

    @property
    def in_waiting(self):
        if self.error:
            raise OSError("fixture disconnect")
        return len(self.pending)

    def read(self, count):
        data = bytes(self.pending[:count])
        del self.pending[:count]
        return data

    def write(self, data):
        self.commands.append(data)
        return len(data)

    def reset_input_buffer(self):
        self.pending.clear()

    def close(self):
        self.closed = True


class DistanceWireTest(TestCase):
    @classmethod
    def setUpClass(cls):
        gcc = shutil.which(os.environ.get("HOST_GCC", "C:/Program Files/msys64/ucrt64/bin/gcc.exe"))
        if gcc is None:
            raise SkipTest("Set HOST_GCC to verify the actual C packet encoder")
        cls.temp = TemporaryDirectory(prefix="distance-wire-")
        cls.binary = Path(cls.temp.name)/("protocol.dll" if os.name == "nt" else "protocol.so")
        core = Path(__file__).resolve().parents[2]/"STM32G474RBT3_FW/Core"
        env = dict(os.environ)
        env["PATH"] = str(Path(gcc).parent)+os.pathsep+env.get("PATH", "")
        subprocess.run([gcc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-shared",
                        "-I"+str(core/"Inc"), str(core/"Src/protocol.c"), "-o", str(cls.binary)],
                       check=True, env=env)
        cls.library = ctypes.CDLL(str(cls.binary))
        cls.library.protocol_encode_distance.argtypes = [ctypes.POINTER(ctypes.c_uint8),
                                                        ctypes.c_uint32, ctypes.c_uint32]
        cls.library.protocol_encode_distance.restype = None
        cls.library.protocol_encode_distance_timing.argtypes = [
            ctypes.POINTER(ctypes.c_uint8), ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint16,
        ]
        cls.library.protocol_encode_distance_timing.restype = None

    @classmethod
    def tearDownClass(cls):
        if os.name == "nt":
            import _ctypes
            _ctypes.FreeLibrary(cls.library._handle)
        cls.temp.cleanup()

    def c_packet(self, sequence, value):
        output = (ctypes.c_uint8*12)()
        self.library.protocol_encode_distance(output, sequence, value)
        return bytes(output)

    def test_c_encoder_matches_python_at_boundaries(self):
        self.assertEqual(crc16(b"123456789"), 0x4B37)
        for seq in (0, 1, 0x5244, 0xFFFFFFFE, 0xFFFFFFFF):
            for value in (0, 100001, 435586, 1500000, INVALID_DISTANCE, DEADLINE_MISS):
                encoded = self.c_packet(seq, value)
                self.assertEqual(encoded, packet(seq, value))
                for split in range(13):
                    parser = DistanceParser()
                    self.assertEqual(parser.feed(encoded[:split])+parser.feed(encoded[split:]), [(seq, value)])

    def test_10000_c_packets_with_chunks_corruption_and_resync(self):
        rng = random.Random(450)
        stream = bytearray(b"noiseD")
        expected = []
        corruptions = 0
        for sequence in range(10000):
            value = 100000+(sequence*977)%1400001
            encoded = bytearray(self.c_packet(sequence, value))
            if sequence % 97 == 0:
                encoded[8] ^= 0x80
                corruptions += 1
            else:
                expected.append((sequence, value))
            stream.extend(encoded)
        parser = DistanceParser()
        actual = []
        offset = 0
        while offset < len(stream):
            size = rng.randint(1, 37)
            actual.extend(parser.feed(stream[offset:offset+size]))
            offset += size
        self.assertEqual(actual, expected)
        self.assertGreaterEqual(parser.bad_crc, corruptions)
        self.assertLess(len(parser.pending), 12)

    def test_c_timing_packet_matches_distance_at_any_split(self):
        sequence = 0xFFFFFFFF
        output = (ctypes.c_uint8 * 14)()
        self.library.protocol_encode_distance_timing(output, sequence, 183842, 9)
        self.assertEqual(bytes(output), timing_packet(sequence, 183842))
        stream = self.c_packet(sequence, 435586) + bytes(output)
        expected = [(sequence, 435586), DistanceTiming(sequence, 183842, 9)]
        for i in range(len(stream) + 1):
            parser = DistanceParser()
            self.assertEqual(parser.feed(stream[:i]) + parser.feed(stream[i:]), expected)
        corrupt = bytearray(output)
        corrupt[7] ^= 0x80
        parser = DistanceParser()
        self.assertEqual(parser.feed(corrupt + stream), expected)
        self.assertEqual(parser.bad_crc, 1)


class DistanceSessionTest(TestCase):
    def setUp(self):
        self.clock = [100.0]
        self.link = MemorySerial()
        self.session = SerialSession(lambda: self.clock[0], lambda *_a, **_k: self.link)
        self.session.connect("TEST")
        self.session.start_distance()

    def receive(self, sequence, value):
        self.link.pending.extend(packet(sequence, value))
        self.session.poll()

    def test_10000_frames_at_10hz_keep_fraction_and_keepalive(self):
        for sequence in range(10000):
            self.clock[0] = 100.0+sequence/10
            self.receive(sequence, 435000+sequence%1000)
        self.assertEqual(self.session.distance_total, 10000)
        self.assertEqual(self.session.distance_mm, 435.999)
        self.assertAlmostEqual(self.session.frequency_hz, 10.0, places=8)
        self.assertEqual(len(self.session.history), 3600)
        self.assertEqual(self.session.history[-1].sequence, 9999)
        self.assertEqual(self.session.distance_parser.bad_crc, 0)
        self.assertTrue(self.session.distance_live)
        self.assertEqual(self.link.commands[0], b"D")
        self.assertEqual(set(self.link.commands[1:]), {b"K"})

    def test_duplicate_sequence_and_uint32_wrap(self):
        for sequence in (0xFFFFFFFE, 0xFFFFFFFF, 0xFFFFFFFF, 0):
            self.receive(sequence, 250125)
        self.assertEqual(self.session.distance_total, 3)
        self.assertEqual(self.session.distance_seq, 0)
        self.assertEqual(self.session.distance_mm, 250.125)

    def test_invalid_and_deadline_do_not_reuse_valid_range(self):
        self.receive(1, 250125)
        self.receive(2, INVALID_DISTANCE)
        self.assertIsNone(self.session.distance_mm)
        self.assertIsNone(self.session.history[-1].distance_mm)
        self.receive(3, DEADLINE_MISS)
        self.assertEqual(self.session.mode, "stopping")
        self.assertEqual(self.session.history[-1].status, "deadline")
        self.assertEqual(self.session.distance_invalid, 2)

    def test_receive_timeout_sends_stop_and_preserves_history(self):
        self.receive(1, 250125)
        self.clock[0] += 2.6
        self.session.poll()
        self.assertEqual(self.link.commands[-1], b"s")
        self.assertIsNone(self.session.distance_mm)
        self.assertFalse(self.session.distance_live)
        self.clock[0] += .13
        self.session.poll()
        self.assertEqual(self.session.mode, "idle")
        self.assertIn("距离帧已中断", self.session.status)
        self.assertEqual(self.session.history[-1].distance_mm, 250.125)

    def test_stop_is_spaced_after_keepalive(self):
        self.clock[0] += .5
        self.session.poll()
        self.assertEqual(self.link.commands[-1], b"K")
        self.session.stop_distance()
        self.clock[0] += .11
        self.session.poll()
        self.assertEqual(self.link.commands[-1], b"K")
        self.clock[0] += .02
        self.session.poll()
        self.assertEqual(self.link.commands[-1], b"s")

    def test_slow_rounds_continue_and_stop_waits_for_confirmation(self):
        for sequence, value, duration in ((1, 1499500, 190000), (2, INVALID_DISTANCE, 85000),
                                          (3, 1499700, 185000), (4, 1499600, 200000)):
            self.clock[0] += .2
            self.link.pending.extend(packet(sequence, value) + timing_packet(sequence, duration))
            self.session.poll()
        self.assertEqual(self.session.distance_total, 4)
        self.assertEqual(self.session.distance_invalid, 1)
        self.assertEqual(self.session.distance_best_round_us, 185000)
        self.assertAlmostEqual(self.session.frequency_hz, 5.0)
        self.assertEqual(self.session.mode, "distance")

        self.session.stop_distance()
        self.clock[0] += .13
        self.session.poll()
        self.assertEqual(self.link.commands[-1], b"s")
        self.clock[0] += .3
        self.session.poll()
        self.assertEqual(self.session.mode, "stopping")
        self.link.pending.extend(timing_packet(4, 0))
        self.session.poll()
        self.assertTrue(self.session.ready)
        self.assertEqual(self.session.distance_total, 4)

    def test_serial_error_marks_last_frame_as_history(self):
        self.receive(1, 250125)
        self.link.error = True
        self.session.poll()
        self.assertIsNone(self.session.link)
        self.assertFalse(self.session.distance_live)
        self.assertEqual(self.session.history[-1].distance_mm, 250.125)

    def test_snapshot_distinguishes_live_and_old_result(self):
        link = MemorySerial()
        viewer = Session(clock=lambda: self.clock[0], serial_factory=lambda *_a, **_k: link,
                         ports=lambda: [SimpleNamespace(device="TEST", description="Fixture")])
        viewer.snapshot(page_id="a"*32)
        viewer.connect("TEST")
        viewer.set_auto(True, "distance")
        link.pending.extend(packet(1, 250125))
        viewer.tick()
        state = viewer.snapshot()
        self.assertTrue(state["distance_live"])
        self.assertEqual(state["frame"]["range_mm"], 250.125)
        self.assertIsNone(state["frame"]["round_us"])
        link.pending.extend(timing_packet(0, 50000) + timing_packet(1, 80000))
        viewer.tick()
        timed_state = viewer.snapshot(revision=state["revision"])
        self.assertEqual(timed_state["frame"]["round_us"], 80000)
        self.assertEqual(timed_state["frame"]["round_hz"], 12.5)
        self.assertEqual(timed_state["frame"]["algorithm"], 9)
        self.assertEqual(timed_state["frames_received"], 1)
        self.assertEqual(timed_state["distance_best_round_us"], 80000)
        self.clock[0] += .6
        viewer.tick()
        state = viewer.snapshot(revision=timed_state["revision"])
        self.assertFalse(state["distance_live"])
        self.assertTrue(state["auto"])
