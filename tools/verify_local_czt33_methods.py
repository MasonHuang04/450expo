"""Check fixed-33 method dispatch against the pre-addition firmware snapshot.

Runs the actual C DSP on the host. No board, serial port, or MCU timing is used.
"""

import argparse
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import verify_bluestein as dsp
from verify_local_czt import equal_frame, fine_reference


def build_from_core(folder, gcc, core, **options):
    previous = dsp.CORE
    try:
        dsp.CORE = core
        return dsp.build_bridge(folder, gcc, **options)
    finally:
        dsp.CORE = previous


def verify(current, current33, before, before33):
    samples = [(dsp.echo(distance, speed, seed=450), speed)
               for speed in (307060, 343000, 382810)
               for distance in (100, 101, 253.4, 500, 1000.3, 1499, 1500)]
    clipped = dsp.echo(500, 343000)
    clipped[1000] = 4095
    samples += [(clipped, 343000), (np.full(16384, 2048, np.uint16), 343000)]
    legacy_cases = new_cases = 0
    for adc, speed in samples:
        for method in (*range(10), 99):
            equal_frame(current, before, adc, method, speed)
            legacy_cases += 1
        for method, old_method, base, slot in ((10, 2, 0, 27), (11, 5, 3, 29)):
            new = dsp.process(current, adc, method, speed)
            old = dsp.process(before33, adc, old_method, speed)
            assert new[0] == old[0], (method, speed, "return")
            np.testing.assert_array_equal(new[1][:7], old[1][:7])
            np.testing.assert_array_equal(new[2], old[2])
            np.testing.assert_array_equal(new[1][slot:slot+2], new[1][1:3])
            assert new[1][7+base+2] == new[1][13+base+2] == 0
            other_slot = 29 if method == 10 else 27
            assert not np.any(new[1][other_slot:other_slot+2])
            # Fixed-33 methods must ignore the configurable method-2/5 grid.
            equal_frame(current, current33, adc, method, speed)
            new_cases += 1
    return {
        "legacy_methods_unchanged": [*range(10), 99],
        "legacy_result_and_iq_cases_identical": legacy_cases,
        "new33_matches_previous_direct33_cases": new_cases,
        "new33_independent_of_configurable_grid_cases": new_cases,
        "new_methods": {"10": "Hann local CZT 33", "11": "Kaiser local CZT 33"},
        "configured_direct_points": current.direct_points(),
        "configured_bluestein_points": current.bluestein_points(),
        "known_100mm_integer_boundary_behavior_preserved": True,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc", type=Path, required=True)
    parser.add_argument("--baseline-core", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    # ctypes keeps Windows DLL handles open until process exit.
    with TemporaryDirectory(prefix="local-czt33-", ignore_cleanup_errors=(os.name == "nt")) as temporary:
        folder = Path(temporary)
        current = build_from_core(folder / "current", args.gcc, dsp.CORE)
        current33 = build_from_core(folder / "current33", args.gcc, dsp.CORE, czt_points=33)
        before = build_from_core(folder / "before", args.gcc, args.baseline_core)
        before33 = build_from_core(folder / "before33", args.gcc, args.baseline_core, czt_points=33)
        report = verify(current, current33, before, before33)
        report["independent_33_point_reference"] = fine_reference(current33)
        report["mcu_timing_measured"] = False
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(report, indent=2))
        if os.name == "nt":
            import _ctypes
            for library in (current, current33, before, before33):
                _ctypes.FreeLibrary(library._handle)


if __name__ == "__main__":
    main()
