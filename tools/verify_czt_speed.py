"""Verify frame independence and record host-only CZT optimization timings.

The baseline must be a Core snapshot from before the speed changes, including
methods 10/11. Host timings must not be interpreted as Cortex-M4 deadlines.
"""

import argparse
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
import verify_bluestein as dsp
from verify_local_czt import equal_frame
from verify_local_czt33_methods import build_from_core


def verify_sequence(current, before):
    count = 0
    # Warm-cache hits with new samples/start frequency/window, then cache-key
    # changes from sign, spacing and length. Every answer uses an uncached oracle.
    windows = []
    for kaiser in (0, 1):
        window = np.empty(1024, np.int16)
        current.coefficients(window, kaiser)
        windows.append(window)
    rng = np.random.default_rng(450)
    first = dsp.interleaved(1000*np.exp(2j*np.pi*523.37*np.arange(1024)/31250))
    second = dsp.interleaved(rng.normal(0, 300, 1024)+1j*rng.normal(0, 300, 1024))
    zeros = np.zeros(2048, np.int16)
    for points, step, start in ((65, .4768125, 500), (65, .4768125, 800),
                               (65, -.4768125, -800), (65, .008, 116.619),
                               (1024, .02983, 1000), (33, .953625, 500),
                               (65, .4768125, 500)):
        for iq, window in ((first, windows[0]), (second, windows[1]),
                           (zeros, windows[1]), (first, windows[0])):
            old = np.empty(2*points, np.float32)
            new = np.empty(2*points, np.float32)
            before.spectrum_points(iq, window, start, step, points, old)
            current.spectrum_points(iq, window, start, step, points, new)
            np.testing.assert_array_equal(new, old)
            count += 1
    frames = 0
    for method in (2, 5, 6, 7, 8, 9, 10, 11):
        for distance, speed in ((500, 343000), (800, 343000), (100, 307060),
                                (1499, 382810), (500, 343000)):
            for adc in (dsp.echo(distance, speed, seed=frames), np.full(16384, 2048, np.uint16)):
                equal_frame(current, before, adc, method, speed)
                frames += 1
    return {"cache_sequence_spectra_bitwise_identical": count,
            "alternating_frame_results_and_iq_identical": frames}


def timings(current, before):
    adc = dsp.echo(500, 343000, seed=450)
    report = {}
    for method in (2, 5, 6, 7, 8, 9, 10, 11):
        elapsed = {}
        for label, library in (("before", before), ("after", current)):
            dsp.process(library, adc, method)
            runs = []
            for _ in range(5):
                start = perf_counter()
                for _ in range(20):
                    dsp.process(library, adc, method)
                runs.append((perf_counter()-start)*1000/20)
            elapsed[label+"_host_ms"] = float(np.median(runs))
        elapsed["host_speedup"] = elapsed["before_host_ms"]/elapsed["after_host_ms"]
        report[str(method)] = elapsed
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc", type=Path, required=True)
    parser.add_argument("--baseline-core", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    with TemporaryDirectory(prefix="czt-speed-", ignore_cleanup_errors=True) as temporary:
        folder = Path(temporary)
        current = build_from_core(folder/"current", args.gcc, dsp.CORE)
        before = build_from_core(folder/"before", args.gcc, args.baseline_core)
        report = verify_sequence(current, before)
        report["host_only_timings"] = timings(current, before)
        report["mcu_deadline_verified"] = False
        if os.name == "nt":
            import _ctypes
            _ctypes.FreeLibrary(current._handle)
            _ctypes.FreeLibrary(before._handle)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
