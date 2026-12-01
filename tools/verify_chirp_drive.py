"""Verify the actual Chirp timing helpers, pulse separation and fundamental phase.

Uses host GCC only. Does not connect to or control the board.
"""

import argparse
import cmath
import ctypes as ct
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
INC = ROOT / "STM32G474RBT3_FW/Core/Inc"

BRIDGE = r"""
#include "chirp_tx_schedule.h"
#if defined(_WIN32)
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif
API unsigned period(unsigned cycle,unsigned start,unsigned end,unsigned duration) {
    return chirp_tx_period_ticks(cycle,start,end,duration,1360000000u);
}
API int row(unsigned period,unsigned gap,unsigned duty,unsigned *out) {
    return chirp_tx_compare_ticks(period,gap,duty,out);
}
"""


def fundamental(period, compares):
    a, b, c, d = (v / period for v in compares)
    ph = lambda t: cmath.exp(-2j * math.pi * t)
    return (ph(a) - ph(b) - ph(c) + ph(d)) / (2j * math.pi)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc", default="gcc")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    gcc = shutil.which(args.gcc)
    if not gcc:
        parser.error("Host GCC is required")
    config = (INC / "mcu_acquisition_control.h").read_text(encoding="utf-8")
    def macro(name):
        return int(re.search(r"^#define " + name + r" (\d+)u", config, re.M)[1])
    start, end = macro("APP_CHIRP_START_HZ"), macro("APP_CHIRP_END_HZ")
    duration, count = macro("APP_CHIRP_DURATION_US"), macro("APP_CHIRP_STEPS")
    selected = macro("APP_CHIRP_PULSE_PERMILLE")
    gap = 1360000000 * macro("APP_TX_GAP_NS") // 2000000000
    assert (start, end, duration, count) == (38000, 42000, 20000, 800)
    env = dict(os.environ)
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env.get("PATH", "")
    with TemporaryDirectory(prefix="chirp-drive-", ignore_cleanup_errors=True) as directory:
        temp = Path(directory)
        source = temp / "bridge.c"
        source.write_text(BRIDGE, encoding="utf-8")
        binary = temp / ("timing.dll" if os.name == "nt" else "timing.so")
        subprocess.run([gcc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-shared",
                        "-I" + str(INC), str(source), "-lm", "-o", str(binary)],
                       env=env, check=True)
        library = ct.CDLL(str(binary))
        library.period.argtypes = [ct.c_uint32] * 4
        library.period.restype = ct.c_uint32
        library.row.argtypes = [ct.c_uint32] * 3 + [ct.POINTER(ct.c_uint32)]
        library.row.restype = ct.c_int
        # Existing HRTIM preload pipeline repeats row zero before rows 1..798.
        cycle_numbers = [0, 0, *range(2, count)]
        periods = [library.period(cycle, start, end, duration) for cycle in cycle_numbers]
        elapsed_us = sum(periods) / 1360.0
        assert abs(elapsed_us - duration) < 1.0
        checked, ratios, phases, widths, gaps = 0, [], [], [], []
        for duty in sorted({0, 20, 100, 250, 500, selected}):
            for period in periods:
                output = (ct.c_uint32 * 4)()
                assert library.row(period, gap, duty, output)
                a, b, c, d = output
                half = period // 2
                original = [gap, half - gap, half + gap, period - gap]
                assert 0 < a < b < c < d < period
                assert a >= gap and period - d >= gap and c - b >= 2 * gap
                assert a + b == half and c + d == half + period
                assert abs((b - a) - (d - c)) <= 1
                if duty == 0:
                    assert list(output) == original  # Exact legacy duty restoration.
                else:
                    requested = min(period * duty // 1000, half - 2 * gap)
                    assert 0 <= b - a - requested <= 1
                    assert 0 <= d - c - requested <= 2
                ratio = fundamental(period, output) / fundamental(period, original)
                assert abs(cmath.phase(ratio)) < 1e-10
                if duty == selected:
                    ratios.append(abs(ratio))
                    phases.append(abs(cmath.phase(ratio)))
                    widths.extend([(b - a) / 1360.0, (d - c) / 1360.0])
                    gaps.append((c - b) / 1360.0)
                checked += 1
        for invalid in [1, 19, 501, 1000, 0xFFFFFFFF]:
            assert not library.row(34000, gap, invalid, (ct.c_uint32 * 4)())
        for invalid_period, invalid_gap in [(0, gap), (65536, gap), (34000, 0),
                                            (34000, 9000), (34000, 0xFFFFFFFF)]:
            assert not library.row(invalid_period, invalid_gap, selected, (ct.c_uint32 * 4)())
        assert not library.row(34000, gap, selected, None)
        report = {
            "carrier_cycles": len(periods), "chirp_duration_setting_us": duration,
            "scheduled_duration_us": elapsed_us, "start_hz": start, "end_hz": end,
            "selected_pulse_permille_per_polarity": selected,
            "pulse_width_us_minmax": [min(widths), max(widths)],
            "minimum_both_low_interval_us": min(gaps),
            "ideal_fundamental_voltage_ratio_to_legacy_minmax": [min(ratios), max(ratios)],
            "maximum_fundamental_phase_change_rad": max(phases),
            "valid_table_rows_checked": checked, "invalid_parameters_rejected": 11,
            "legacy_zero_setting_exact": True,
            "physical_voltage_and_acoustic_output_verified": False,
        }
        if selected == 100:
            assert .308 < min(ratios) <= max(ratios) < .312
        if os.name == "nt":
            import _ctypes
            _ctypes.FreeLibrary(library._handle)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print("PASS duration/cycle count, symmetric phase, non-overlap and legacy restoration")


if __name__ == "__main__":
    main()
