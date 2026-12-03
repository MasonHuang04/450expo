"""Host verification of Bluestein CZT and firmware methods 6–9, 12 and 13.

Run with NumPy and SciPy installed. --baseline-ref compares methods 0..5 at the
original 33-point direct-CZT setting with that Git revision. The live pipeline
uses the configured direct-CZT count. Generated binaries and source copies use a temporary
directory. --output writes the optional numeric verification report.
"""

import argparse
import ctypes as ct
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from scipy.signal import czt

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "STM32G474RBT3_FW/Core"
FS = 31250
N = 1024
M = int(re.search(r"^#define CHIRP_BLUESTEIN_POINTS (\d+)u",
                  (CORE / "Inc/chirp_bluestein.h").read_text(encoding="utf-8"),
                  re.M).group(1))
DENSE_M = int(re.search(r"^#define CHIRP_BLUESTEIN_DENSE_POINTS (\d+)u",
                        (CORE / "Inc/chirp_bluestein.h").read_text(encoding="utf-8"),
                        re.M).group(1))
SHORT_M = int(re.search(r"^#define CHIRP_BLUESTEIN_33_POINTS (\d+)u",
                        (CORE / "Inc/chirp_bluestein.h").read_text(encoding="utf-8"),
                        re.M).group(1))

BRIDGE = r"""
#include "rx_processing.c"
#ifdef WITH_BLUESTEIN
#include "chirp_bluestein.c"
#endif
#if defined(_WIN32)
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif
API int process(const uint16_t *adc, uint32_t method, uint32_t speed,
                uint32_t *out, int16_t *iq) {
    ChirpDspResult result = {0};
    bool ok = method == 99u ?
        chirp_dsp_process_mm_s(adc,16384,500000,8,38000,42000,20000,speed,100,1500,&result) :
        chirp_dsp_process_method_mm_s(adc,16384,500000,8,38000,42000,20000,speed,100,1500,method,&result);
    out[0]=result.mean_code; out[1]=result.beat_millihz; out[2]=result.range_mm;
    out[3]=result.peak_ratio_x100; out[4]=result.clipped_count;
    out[5]=result.peak_bin; out[6]=result.valid;
    for (unsigned i=0;i<6;i++) {
        out[7+i]=result.method_beat_millihz[i];
        out[13+i]=result.method_range_mm[i];
    }
    for(unsigned i=0;i<2048;i++) iq[i]=chirp_dsp_baseband_iq()[i];
#ifdef WITH_BLUESTEIN
    out[19]=result.method_beat_millihz[6]; out[20]=result.method_range_mm[6];
#endif
#ifdef CHIRP_METHOD_HANN_BLUESTEIN
    out[21]=result.method_beat_millihz[7]; out[22]=result.method_range_mm[7];
#endif
#ifdef CHIRP_METHOD_KAISER_BLUESTEIN_1024
    out[23]=result.method_beat_millihz[8]; out[24]=result.method_range_mm[8];
    out[25]=result.method_beat_millihz[9]; out[26]=result.method_range_mm[9];
#endif
#ifdef CHIRP_METHOD_HANN_CZT_33
    out[27]=result.method_beat_millihz[10]; out[28]=result.method_range_mm[10];
    out[29]=result.method_beat_millihz[11]; out[30]=result.method_range_mm[11];
#endif
#ifdef CHIRP_METHOD_KAISER_BLUESTEIN_33
    out[31]=result.method_beat_millihz[12]; out[32]=result.method_range_mm[12];
    out[33]=result.method_beat_millihz[13]; out[34]=result.method_range_mm[13];
#endif
    return ok;
}
API uint32_t direct_points(void) { return CHIRP_CZT_POINTS; }
API uint32_t bluestein_points(void) {
#ifdef WITH_BLUESTEIN
    return CHIRP_BLUESTEIN_POINTS;
#else
    return 0u;
#endif
}
#ifdef WITH_BLUESTEIN
API uint32_t direct_peak(const int16_t *iq,int bin,uint32_t low,uint32_t high,uint32_t kaiser) {
    for (unsigned i=0;i<2048;i++) chirp_baseband_iq[i]=iq[i];
#ifdef CHIRP_METHOD_HANN_CZT_33
    return chirp_czt_dense_frequency_millihz(bin,31250,low,high,kaiser!=0,CHIRP_CZT_POINTS);
#else
    return chirp_czt_dense_frequency_millihz(bin,31250,low,high,kaiser!=0);
#endif
}
API void coefficients(int16_t *out,uint32_t kaiser) {
    for(unsigned n=0;n<1024;n++) out[n]=(int16_t)chirp_window_q15(n,kaiser!=0);
}
API void spectrum(const int16_t *iq,const int16_t *window,double start,double step,float *out) {
#ifdef CHIRP_BLUESTEIN_DENSE_POINTS
    bluestein_transform(iq,window,start/31250.0,step/31250.0,CHIRP_BLUESTEIN_POINTS);
#else
    bluestein_transform(iq,window,start/31250.0,step/31250.0);
#endif
    for(unsigned k=0;k<2u*CHIRP_BLUESTEIN_POINTS;k++) out[k]=bluestein_signal[k];
}
#ifdef CHIRP_BLUESTEIN_DENSE_POINTS
API void spectrum_points(const int16_t *iq,const int16_t *window,
                         double start,double step,uint32_t points,float *out) {
    bluestein_transform(iq,window,start/31250.0,step/31250.0,points);
    for(unsigned k=0;k<2u*points;k++) out[k]=bluestein_signal[k];
}
API int peak_points(const int16_t *iq,const int16_t *window,int bin,
                    uint32_t low,uint32_t high,uint32_t points,uint32_t *out) {
    return chirp_bluestein_peak_with_points_millihz(iq,window,31250,bin,low,high,points,out);
}
#endif
API int peak(const int16_t *iq,const int16_t *window,int bin,
             uint32_t low,uint32_t high,uint32_t *out) {
    return chirp_bluestein_peak_millihz(iq,window,31250,bin,low,high,out);
}
API int null_inputs(void) {
    uint32_t out=123456;
    return !chirp_bluestein_peak_millihz(NULL,NULL,31250,4,100,200,&out) && out==123456;
}
#endif
"""


def build_bridge(folder, gcc, baseline_ref=None, czt_points=None, bluestein_points=None):
    folder.mkdir()
    if baseline_ref:
        for relative in ("Src/rx_processing.c", "Inc/rx_processing.h",
                         "Inc/rx_processing_tables.h", "Inc/kaiser_window_q15.h"):
            name = "STM32G474RBT3_FW/Core/" + relative
            data = subprocess.check_output(["git", "show", f"{baseline_ref}:{name}"], cwd=ROOT)
            (folder / Path(relative).name).write_bytes(data)
    else:
        for name in ("rx_processing.c", "chirp_bluestein.c"):
            shutil.copy2(CORE / "Src" / name, folder / name)
        for name in ("rx_processing.h", "chirp_bluestein.h", "rx_processing_tables.h",
                     "kaiser_window_q15.h"):
            shutil.copy2(CORE / "Inc" / name, folder / name)
        twiddles = CORE / "Inc/bluestein_twiddles.h"
        if twiddles.is_file():
            shutil.copy2(twiddles, folder / twiddles.name)
        if bluestein_points is not None:
            # Only the temporary verification snapshot is altered; the tested
            # implementation stays the same while reproducing an earlier grid.
            header = folder / "chirp_bluestein.h"
            value, changed = re.subn(r"(?m)^#define CHIRP_BLUESTEIN_POINTS \d+u$",
                f"#define CHIRP_BLUESTEIN_POINTS {bluestein_points}u",
                header.read_text(encoding="utf-8"))
            assert changed == 1
            header.write_text(value, encoding="utf-8")
    source = folder / "bridge.c"
    source.write_text(BRIDGE, encoding="utf-8")
    binary = folder / ("dsp.dll" if os.name == "nt" else "dsp.so")
    flags = [] if baseline_ref else ["-DWITH_BLUESTEIN"]
    if czt_points is not None:
        flags.append(f"-DCHIRP_CZT_POINTS={czt_points}")
    env = dict(os.environ)
    env["PATH"] = str(gcc.parent) + os.pathsep + env.get("PATH", "")
    built = subprocess.run([str(gcc), "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                            "-shared", *flags, "-I" + str(folder), str(source),
                            "-lm", "-o", str(binary)], env=env, capture_output=True, text=True)
    if built.returncode:
        raise RuntimeError(built.stdout + built.stderr)
    library = ct.CDLL(str(binary))
    i16 = np.ctypeslib.ndpointer(dtype=np.int16, flags="C_CONTIGUOUS")
    u16 = np.ctypeslib.ndpointer(dtype=np.uint16, flags="C_CONTIGUOUS")
    u32 = np.ctypeslib.ndpointer(dtype=np.uint32, flags="C_CONTIGUOUS")
    library.process.argtypes = [u16, ct.c_uint32, ct.c_uint32, u32, i16]
    library.process.restype = ct.c_int
    library.direct_points.argtypes = []
    library.direct_points.restype = ct.c_uint32
    library.bluestein_points.argtypes = []
    library.bluestein_points.restype = ct.c_uint32
    if not baseline_ref:
        library.direct_peak.argtypes = [i16, ct.c_int, ct.c_uint32, ct.c_uint32, ct.c_uint32]
        library.direct_peak.restype = ct.c_uint32
        f32 = np.ctypeslib.ndpointer(dtype=np.float32, flags="C_CONTIGUOUS")
        library.coefficients.argtypes = [i16, ct.c_uint32]
        library.spectrum.argtypes = [i16, i16, ct.c_double, ct.c_double, f32]
        library.peak.argtypes = [i16, i16, ct.c_int, ct.c_uint32, ct.c_uint32, u32]
        library.peak.restype = ct.c_int
        if hasattr(library, "peak_points"):
            library.spectrum_points.argtypes = [i16, i16, ct.c_double, ct.c_double, ct.c_uint32, f32]
            library.peak_points.argtypes = [i16, i16, ct.c_int, ct.c_uint32,
                                           ct.c_uint32, ct.c_uint32, u32]
            library.peak_points.restype = ct.c_int
    return library


def process(library, adc, method, speed=343000):
    out, iq = np.zeros(35, np.uint32), np.empty(2048, np.int16)
    ok = library.process(adc, method, speed, out, iq)
    return ok, out, iq


def interleaved(values):
    result = np.empty(2 * N, np.int16)
    result[0::2] = np.rint(values.real)
    result[1::2] = np.rint(values.imag)
    return result


def quantized_window_input(iq, window):
    integer = (iq.astype(np.int64).reshape(N, 2) * window[:, None]) >> 11
    return integer[:, 0] + 1j * integer[:, 1]


def echo(distance_mm, speed, seed=None, phase=0.0):
    elapsed = (np.arange(16384) - 8) / 500000.0 - 2 * distance_mm / speed
    active = (elapsed >= 0) & (elapsed < .02)
    clean = 40 * np.sin(2 * np.pi * (38000 * elapsed + 100000 * elapsed**2) + phase) * active
    if seed is not None:
        sigma = np.sqrt(np.mean(clean[active]**2) / 100)
        clean = clean + np.random.default_rng(seed).normal(0, sigma, clean.size)
    return np.clip(np.rint(clean + 2039), 0, 4095).astype(np.uint16)


def verify_transform(library, kaiser, points=M):
    rng = np.random.default_rng(450)
    n = np.arange(N)
    inputs = [interleaved(1000 * np.exp(2j*np.pi*523.37*n/FS)),
              interleaved(1000 * np.exp(-2j*np.pi*1027.48*n/FS)),
              interleaved(rng.normal(0, 300, N) + 1j*rng.normal(0, 300, N)),
              np.full(2*N, 32767, np.int16), np.zeros(2*N, np.int16)]
    impulse = np.zeros(2*N, np.int16)
    impulse[-2:] = (15000, -7000)
    inputs.append(impulse)
    # The first input sample contributes through b[M-1] to the final output.
    # This catches a missing positive kernel coefficient when M=N+1.
    impulse = np.zeros(2*N, np.int16)
    impulse[:2] = (15000, -7000)
    inputs.append(impulse)
    max_error = 0.0
    for iq in inputs:
        x = quantized_window_input(iq, kaiser)
        for start, span in ((510., 30.5152), (-1040., -30.5152),
                            (116.619, .256), (1720., 29.44)):
            step = span / (points - 1)
            actual = np.empty(2*points, np.float32)
            library.spectrum_points(iq, kaiser, start, step, points, actual)
            actual = actual[0::2].astype(float) + 1j * actual[1::2]
            reference = czt(x, m=points, w=np.exp(-2j*np.pi*step/FS), a=np.exp(2j*np.pi*start/FS))
            error = np.max(np.abs(actual-reference)) / max(1., np.max(np.abs(reference)))
            assert error < 2e-5, (start, step, error)
            max_error = max(max_error, float(error))
    assert library.null_inputs()
    zeros = np.zeros(2*N, np.int16)
    for bin_index, low, high in ((0,100,200), (512,100,200), (-512,100,200),
                                 (4,200,100), (4,1000000,2000000), (4,116619,1749271)):
        output = np.array([123456], np.uint32)
        assert not library.peak_points(zeros, kaiser, bin_index, low, high, points, output)
        assert output[0] == 123456
    for sign in (-1, 1):
        center = 20 * FS * 1000 // N
        half = FS * 1000 // (2 * N)
        for endpoint in (center - half, center + half):
            iq = interleaved(1000 * np.exp(sign*2j*np.pi*endpoint/1000*n/FS))
            output = np.zeros(1, np.uint32)
            assert library.peak_points(iq, kaiser, sign*20, 116619, 1749271, points, output)
            assert output[0] == endpoint
    for unsupported in (0, 1, N+1):
        output = np.array([123456], np.uint32)
        assert not library.peak_points(iq, kaiser, 20, 116619, 1749271, unsupported, output)
        assert output[0] == 123456
    return max_error


def verify_legacy(current, baseline):
    checked = 0
    for speed in (307060, 343000, 382810):
        for distance in (100, 101, 253.4, 500, 1000.3, 1499, 1500):
            adc = echo(distance, speed, seed=checked)
            for method in (*range(6), 99):
                old_ok, old, old_iq = process(baseline, adc, method, speed)
                new_ok, new, new_iq = process(current, adc, method, speed)
                assert old_ok == new_ok and np.array_equal(old[:19], new[:19]), (speed, distance, method)
                assert np.array_equal(old_iq, new_iq)
                checked += 1
    return checked


def verify_pipeline(library, kaiser, trials):
    direct_label = f"kaiser_direct_czt{library.direct_points()}"
    hann = np.empty(N, np.int16)
    library.coefficients(hann, 0)
    windows = {"rectangular": np.full(N, 32767, np.int16),
               "hann": hann, "kaiser4": kaiser}
    refined_methods = {
        8: (DENSE_M, "method8_kaiser_1024"),
        9: (DENSE_M, "method9_hann_1024"),
        12: (SHORT_M, "method12_kaiser_33"),
        13: (SHORT_M, "method13_hann_33"),
    }
    errors = {name: [] for name in (*windows, "old_kaiser_log", direct_label,
                                  "method7_hann_coarse_and_bluestein",
                                  *(label for _, label in refined_methods.values()))}
    valid = hann_valid = 0
    refined_valid = dict.fromkeys(refined_methods, 0)
    for distance in np.arange(100, 1501, 10):
        for trial in range(trials):
            adc = echo(distance, 343000, seed=int(distance)*1000+trial)
            ok, old, iq = process(library, adc, 99)
            assert ok
            ok, new, iq_new = process(library, adc, 6)
            assert ok and np.array_equal(iq, iq_new) and new[1] == new[19]
            repeat_ok, repeat, _ = process(library, adc, 6)
            assert repeat_ok and np.array_equal(new, repeat)
            assert new[7+3] == old[7+3] and new[3] == process(library, adc, 3)[1][3]
            assert new[20] == (343000 * int(new[19])) // 400000000
            valid += int(new[6])
            hann_ok, hann_result, hann_iq = process(library, adc, 7)
            assert hann_ok and np.array_equal(iq, hann_iq)
            assert hann_result[1] == hann_result[21] and hann_result[2] == hann_result[22]
            assert hann_result[7] == old[7] and hann_result[3] == old[3]
            assert hann_result[22] == (343000 * int(hann_result[21])) // 400000000
            repeat_ok, repeat, _ = process(library, adc, 7)
            assert repeat_ok and np.array_equal(hann_result, repeat)
            hann_valid += int(hann_result[6])
            errors["method7_hann_coarse_and_bluestein"].append(
                343000 * int(hann_result[1]) / 400000000 - distance)
            spectrum = np.fft.fft(quantized_window_input(iq, kaiser))
            bin_abs = int(new[5])
            signed_bin = bin_abs if abs(spectrum[bin_abs]) >= abs(spectrum[-bin_abs]) else -bin_abs
            for name, window in windows.items():
                frequency = np.zeros(1, np.uint32)
                assert library.peak(iq, window, signed_bin, 116619, 1749271, frequency)
                if name == "kaiser4":
                    assert frequency[0] == new[1]
                errors[name].append(343000 * int(frequency[0]) / 400000000 - distance)
            hann_spectrum = np.fft.fft(quantized_window_input(iq, hann))
            hann_bin = int(hann_result[5])
            hann_signed_bin = hann_bin if abs(hann_spectrum[hann_bin]) >= abs(hann_spectrum[-hann_bin]) else -hann_bin
            frequency = np.zeros(1, np.uint32)
            assert library.peak(iq, hann, hann_signed_bin, 116619, 1749271, frequency)
            assert frequency[0] == hann_result[1]
            for method, window, coarse, slot, bin_index, old_result in (
                    (8, kaiser, 3, 23, signed_bin, new),
                    (9, hann, 0, 25, hann_signed_bin, hann_result),
                    (12, kaiser, 3, 31, signed_bin, new),
                    (13, hann, 0, 33, hann_signed_bin, hann_result)):
                points, label = refined_methods[method]
                ok, refined, refined_iq = process(library, adc, method)
                assert ok and np.array_equal(iq, refined_iq)
                assert refined[1] == refined[slot] and refined[2] == refined[slot+1]
                assert refined[7+coarse] == old[7+coarse] and refined[3] == old_result[3]
                repeat_ok, repeat, _ = process(library, adc, method)
                assert repeat_ok and np.array_equal(refined, repeat)
                frequency = np.zeros(1, np.uint32)
                assert library.peak_points(iq, window, bin_index, 116619, 1749271, points, frequency)
                assert frequency[0] == refined[1], (method, distance, frequency[0], refined[1])
                refined_valid[method] += int(refined[6])
                errors[label].append(343000 * int(refined[1]) / 400000000 - distance)
            errors["old_kaiser_log"].append(343000 * int(old[11]) / 400000000 - distance)
            errors[direct_label].append(343000 * int(old[12]) / 400000000 - distance)
    for distance in (100, 101, 500, 1499, 1500):
        for speed in (307060, 382810):
            for method in (6, 7, *refined_methods):
                ok, result, _ = process(library, echo(distance, speed, phase=1.2), method, speed)
                assert ok and 100 <= result[2] <= 1500 and result[6]
    clipped = echo(500,343000)
    clipped[0] = 4095
    for method in (6, 7, *refined_methods):
        assert not process(library,clipped,method)[1][6]
        assert not process(library,np.zeros(16384,np.uint16),method)[0]
    for sign in (-1, 1):
        for frequency_hz in (123.4, 523.37, 1735.1):
            iq = interleaved(1000 * np.exp(sign*2j*np.pi*frequency_hz*np.arange(N)/FS))
            frequency = np.zeros(1, np.uint32)
            signed_bin = sign * round(frequency_hz*N/FS)
            for points in (SHORT_M, M, DENSE_M):
                assert library.peak_points(iq, hann, signed_bin, 116619, 1749271, points, frequency)
                assert abs(frequency[0]/1000-frequency_hz) < FS/N/(points-1)/2 + .001
    return {"frames": len(errors["kaiser4"]), "method6_valid": valid,
            "method7_valid": hann_valid,
            **{f"method{method}_valid": count for method, count in refined_valid.items()},
            "snr_db_before_mixing": 20, "trials_per_distance": trials,
            "window_comparison": {name: {"rmse_mm": float(np.sqrt(np.mean(np.square(e)))),
                                         "max_abs_error_mm": float(np.max(np.abs(e)))}
                                  for name,e in errors.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc", default="gcc")
    parser.add_argument("--baseline-ref")
    parser.add_argument("--trials", type=int, default=5)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    gcc = shutil.which(args.gcc)
    if gcc is None or args.trials < 1:
        parser.error("A host GCC compiler and at least one trial are required")
    source = (CORE/"Inc/kaiser_window_q15.h").read_text(encoding="utf-8")
    coefficients = re.search(r"chirp_kaiser_beta4_q15\[1024\]\s*=\s*\{([^}]+)", source, re.S)[1]
    kaiser = np.array([int(v) for v in coefficients.split(",") if v.strip()], np.int16)
    report = {"czt_points": M, "czt_intervals": M - 1,
              "full_bin_grid_hz": FS / N / (M - 1),
              "short_czt_points": SHORT_M, "short_czt_intervals": SHORT_M - 1,
              "short_full_bin_grid_hz": FS / N / (SHORT_M - 1),
              "dense_czt_points": DENSE_M, "dense_czt_intervals": DENSE_M - 1,
              "dense_full_bin_grid_hz": FS / N / (DENSE_M - 1)}
    with TemporaryDirectory(prefix="bluestein-verify-", ignore_cleanup_errors=True) as directory:
        temp = Path(directory)
        library = build_bridge(temp/"current", Path(gcc))
        report["direct_czt_points"] = library.direct_points()
        report["max_spectrum_error_relative_to_peak"] = verify_transform(library, kaiser)
        report["short_spectrum_error_relative_to_peak"] = verify_transform(library, kaiser, SHORT_M)
        report["dense_spectrum_error_relative_to_peak"] = verify_transform(library, kaiser, DENSE_M)
        print("PASS Bluestein spectra against SciPy CZT", flush=True)
        if args.baseline_ref:
            baseline = build_bridge(temp/"baseline", Path(gcc), args.baseline_ref)
            legacy_grid = build_bridge(temp/"legacy_grid", Path(gcc), czt_points=33)
            report["legacy_comparison_czt_points"] = 33
            report["legacy_cases_identical"] = verify_legacy(legacy_grid, baseline)
            print("PASS legacy methods with the original 33-point grid", report["legacy_cases_identical"], flush=True)
        report.update(verify_pipeline(library, kaiser, args.trials))
        # Windows DLLs stay loaded until process exit; explicitly release these
        # test-only handles after all ctypes calls, before cleaning the directory.
        if os.name == "nt":
            import _ctypes
            _ctypes.FreeLibrary(library._handle)
            if args.baseline_ref:
                _ctypes.FreeLibrary(baseline._handle)
                _ctypes.FreeLibrary(legacy_grid._handle)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
