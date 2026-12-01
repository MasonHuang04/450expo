"""Verify the configured direct local CZT and compatibility with a baseline grid.

NumPy's complex exponential DFT is the independent fine-search reference.
No serial port or board is accessed. Host timings are not MCU timings.
"""

import argparse
import json
import os
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import numpy as np
import verify_bluestein as dsp


def equal_frame(first, second, adc, method, speed):
    a = dsp.process(first, adc, method, speed)
    b = dsp.process(second, adc, method, speed)
    assert a[0] == b[0], (method, speed, "return")
    np.testing.assert_array_equal(a[1], b[1], err_msg=f"method {method} result")
    np.testing.assert_array_equal(a[2], b[2], err_msg=f"method {method} IQ")


def regression(current, rollback, before):
    samples = [(dsp.echo(distance, speed, seed=450), speed)
               for speed in (307060, 343000, 382810)
               for distance in (100, 101, 253.4, 500, 1000.3, 1499, 1500)]
    clipped = dsp.echo(500, 343000)
    clipped[1000] = 4095
    samples += [(clipped, 343000), (np.full(16384, 2048, np.uint16), 343000)]
    unchanged, restored = 0, 0
    unchanged_methods = [0, 1, 3, 4, 8, 9]
    if current.bluestein_points() == before.bluestein_points():
        unchanged_methods = sorted([*unchanged_methods, 6, 7])
    for adc, speed in samples:
        for method in (*range(10), 99):
            equal_frame(rollback, before, adc, method, speed)
            restored += 1
        for method in unchanged_methods:
            equal_frame(current, before, adc, method, speed)
            unchanged += 1
    return {"unchanged_methods": unchanged_methods,
            "unchanged_method_cases_identical": unchanged,
            "baseline_grid_compatibility_cases_identical": restored}


def fine_reference(library):
    count = library.direct_points()
    assert 2 <= count <= 1025
    includes_original = count >= 33 and (count - 1) % 32 == 0
    low_bound, high_bound = 116618, 1749271
    n = np.arange(1024)
    checked, maximum_error, maximum_loss = 0, 0, 0.0
    for kaiser in (0, 1):
        window = np.empty(1024, np.int16)
        library.coefficients(window, kaiser)
        for sign in (-1, 1):
            for bin_abs in (4, 20, 57):
                center = bin_abs * 31250 * 1000 // 1024
                half = 31250 * 1000 // (2 * 1024)
                low, high = max(center-half, low_bound), min(center+half, high_bound)
                grid = low + ((high-low)*np.arange(count, dtype=np.int64) + (count-1)//2)//(count-1)
                original_grid = low + ((high-low)*np.arange(33, dtype=np.int64) + 16)//32
                if includes_original:
                    np.testing.assert_array_equal(grid[::((count-1)//32)], original_grid)
                kernel = np.exp(-2j*np.pi*(sign*grid[:, None]/1000)*n[None, :]/31250)
                for fraction in (0, .13, .371, .5, .81, 1):
                    frequency = (low + (high-low)*fraction)/1000
                    for amplitude, phase in ((20, .0), (1000, .7), (15000, 2.4)):
                        iq = dsp.interleaved(amplitude*np.exp(1j*(sign*2*np.pi*frequency*n/31250+phase)))
                        power = np.abs(kernel @ dsp.quantized_window_input(iq, window))**2
                        expected = int(np.argmax(power))
                        actual_frequency = library.direct_peak(iq, sign*bin_abs, low_bound, high_bound, kaiser)
                        matches = np.flatnonzero(grid == actual_frequency)
                        assert len(matches) == 1, (actual_frequency, grid)
                        actual = int(matches[0])
                        error = abs(actual-expected)
                        loss = max(0.0, 1.0-float(power[actual]/power[expected]))
                        maximum_error = max(maximum_error, error)
                        maximum_loss = max(maximum_loss, loss)
                        # The firmware uses interpolated Q15 sin/cos, rather
                        # than double exponentials; a near-tie may choose a neighbour.
                        assert error <= 1, (kaiser, sign, bin_abs, frequency, amplitude, actual, expected)
                        assert loss < 2e-4, loss
                        checked += 1
    return {"numpy_direct_dft_reference_cases": checked,
            "max_reference_peak_difference_grid_points": maximum_error,
            "max_relative_reference_power_loss": maximum_loss,
            "original_33_grid_is_exact_subset_of_current": includes_original}


def pipeline(current, before):
    points, old_points = current.direct_points(), before.direct_points()
    errors = {f"{label}_method{m}_{count}": [] for m in (2, 5)
              for label, count in (("before", old_points), ("current", points))}
    valid = {2: 0, 5: 0}
    boundary_invalid = []
    frames = 0
    for distance in range(100, 1501, 10):
        for trial in range(3):
            adc = dsp.echo(distance, 343000, seed=distance*1000+trial)
            for method in (2, 5):
                old_ok, old, old_iq = dsp.process(before, adc, method)
                ok, new, iq = dsp.process(current, adc, method)
                assert ok and old_ok
                np.testing.assert_array_equal(iq, old_iq)
                # Bias, clipping, coarse peak and noise estimate are unaffected.
                np.testing.assert_array_equal(new[[0, 3, 4, 5]], old[[0, 3, 4, 5]])
                assert new[1] == new[7+method] and new[2] == new[13+method]
                assert new[2] == 343000*int(new[1])//400000000
                errors[f"before_method{method}_{old_points}"].append(343000*int(old[1])/400000000-distance)
                errors[f"current_method{method}_{points}"].append(343000*int(new[1])/400000000-distance)
                valid[method] += int(new[6])
                if not new[6]:
                    # Preserve the existing integer-range gate at the exact
                    # 100-mm endpoint; do not change it while changing the grid.
                    assert distance == 100 and new[2] == 99, (distance, method, new.tolist())
                    boundary_invalid.append({"method":method,"distance_mm":distance,"seed_index":trial,
                                             "previous_valid":bool(old[6]),"previous_range_mm":int(old[2])})
            frames += 1
    for method in (2, 5):
        bad = dsp.echo(500, 343000)
        bad[0] = 4095
        assert not dsp.process(current, bad, method)[1][6]
        assert not dsp.process(current, np.full(16384, 2048, np.uint16), method)[0]
    summary = {k:{"rmse_mm":float(np.sqrt(np.mean(np.square(v)))),
                  "max_abs_error_mm":float(np.max(np.abs(v)))} for k,v in errors.items()}
    return {"synthetic_frames_per_method":frames,"snr_db_before_mixing":20,
            "valid_frames":valid,"exact_100mm_boundary_invalid_frames":boundary_invalid,
            "synthetic_grid_comparison":summary}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc", default="gcc")
    parser.add_argument("--baseline-core", type=Path,
                        help="optional pre-change Core/ snapshot; otherwise compare with the 33-point setting")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    gcc = shutil.which(args.gcc)
    if not gcc:
        parser.error("Host GCC is required")
    report = {"board_timing_measured":False}
    with TemporaryDirectory(prefix="local-czt-verify-", ignore_cleanup_errors=True) as directory:
        temp = Path(directory)
        current = dsp.build_bridge(temp/"current", Path(gcc))
        source_core = dsp.CORE
        try:
            if args.baseline_core:
                dsp.CORE = args.baseline_core.resolve()
            before = dsp.build_bridge(temp/"before", Path(gcc),
                                      czt_points=None if args.baseline_core else 33)
        finally:
            dsp.CORE = source_core
        points, old_points = current.direct_points(), before.direct_points()
        rollback = dsp.build_bridge(temp/"compatible", Path(gcc), czt_points=old_points,
                                    bluestein_points=before.bluestein_points())
        assert rollback.direct_points() == old_points
        assert rollback.bluestein_points() == before.bluestein_points()
        report.update(direct_czt_points=points, intervals=points-1,
                      previous_direct_czt_points=old_points,
                      bluestein_points=current.bluestein_points(),
                      previous_bluestein_points=before.bluestein_points(),
                      full_bin_grid_hz=31250/1024/(points-1),
                      full_bin_distance_grid_mm_at_343m_s=343000/400000*(31250/1024/(points-1)),
                      fine_loop_count_ratio_to_baseline=points/old_points)
        report.update(regression(current, rollback, before))
        print("PASS unchanged estimators and exact baseline-grid compatibility", flush=True)
        report.update(fine_reference(current))
        print(f"PASS {points}-point direct search against independent NumPy DFT", flush=True)
        report.update(pipeline(current, before))
        print("PASS methods 2/5, I/Q and invalid-input handling", flush=True)
        if os.name == "nt":
            import _ctypes
            for library in (current, rollback, before):
                _ctypes.FreeLibrary(library._handle)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
