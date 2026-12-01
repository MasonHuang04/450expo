"""Compare the six estimators using the current 450expo C DSP and RX AWGN.

No serial connection, target-board operation, or firmware modification occurs.
An analytic fractional-delay echo replaces the built-in integer-delay fixture.
"""
import argparse
import csv
import ctypes as ct
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import time

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
CORE = REPO / 'STM32G474RBT3_FW/Core'
IDS = list('ABCDEF')
LABELS = ['Hann + FFT bin', 'Hann + FFT log interpolation', 'Hann + local zoom (33 points)',
          'Kaiser4 + FFT bin', 'Kaiser4 + FFT log interpolation', 'Kaiser4 + local zoom (33 points)']
FS, COUNT, C, SLOPE = 500000, 16384, 343., 200000.


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(output):
    output.mkdir(parents=True, exist_ok=True)
    snapshot = output / 'source_snapshot'
    snapshot.mkdir(exist_ok=True)
    sources = [CORE / 'Src/rx_processing.c', CORE / 'Src/chirp_bluestein.c',
               CORE / 'Inc/chirp_bluestein.h'] + [CORE / 'Inc' / name for name in
        ['rx_processing.h', 'rx_processing_tables.h', 'kaiser_window_q15.h',
         'mcu_acquisition_control.h']]
    hashes = {}
    for source in sources:
        digest = sha(source)
        shutil.copy2(source, snapshot / source.name)
        if digest != sha(snapshot / source.name):
            raise RuntimeError('Source changed during snapshot')
        hashes[str(source.relative_to(REPO))] = digest
    config = (snapshot / 'mcu_acquisition_control.h').read_text(encoding='utf-8')
    def macro(name):
        return int(re.search(r'^#define\s+' + name + r'\s+(\d+)', config, re.M).group(1))
    assert [macro(n) for n in ['RX_SAMPLES', 'APP_CHIRP_START_HZ', 'APP_CHIRP_END_HZ',
        'APP_CHIRP_DURATION_US', 'APP_CHIRP_MAX_RANGE_MM']] == [COUNT, 38000, 42000, 20000, 1500]
    gcc = shutil.which('gcc')
    if gcc is None:
        raise RuntimeError('A host GCC compiler is required')
    dll = output / 'simulation_dsp.dll'
    # This dated experiment and its labels describe the original 33-point grid.
    command = [gcc, '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-shared',
               '-DCHIRP_CZT_POINTS=33',
               '-I' + str(snapshot), str(HERE / 'host_bridge.c'),
               str(snapshot / 'chirp_bluestein.c'), '-o', str(dll)]
    compiler_env = dict(os.environ)
    compiler_env['PATH'] = str(Path(gcc).parent) + os.pathsep + compiler_env.get('PATH', '')
    built = subprocess.run(command, env=compiler_env, capture_output=True, text=True)
    if built.returncode:
        raise RuntimeError('Host compilation failed: ' + built.stdout + built.stderr)
    library = ct.CDLL(str(dll))
    u16 = np.ctypeslib.ndpointer(dtype=np.uint16, ndim=1, flags='C_CONTIGUOUS')
    u32 = np.ctypeslib.ndpointer(dtype=np.uint32, ndim=1, flags='C_CONTIGUOUS')
    library.simulation_process.argtypes = [u16, ct.c_uint32, ct.c_uint32, u32, u32, u32]
    library.simulation_process.restype = ct.c_int
    library.simulation_copy_iq.argtypes = [np.ctypeslib.ndpointer(dtype=np.int16, ndim=1, flags='C_CONTIGUOUS')]
    library.simulation_window.argtypes = [np.ctypeslib.ndpointer(dtype=np.int32, ndim=1, flags='C_CONTIGUOUS'), ct.c_uint32]
    return library, hashes, macro('APP_CHIRP_SIM_TX_MARKER_SAMPLE'), macro('APP_CHIRP_SIM_ECHO_PEAK_CODES'), command


def process(library, adc, marker, method=6):
    frequencies, ranges, metadata = np.zeros(6, np.uint32), np.zeros(6, np.uint32), np.zeros(4, np.uint32)
    if not library.simulation_process(adc, marker, method, frequencies, ranges, metadata):
        raise RuntimeError('Firmware DSP returned false')
    estimates = C * frequencies.astype(float) / (2 * SLOPE)
    return estimates, frequencies, ranges, metadata


def echo(distance, marker, amplitude):
    delay = 2 * distance / 1000 / C
    time_since_echo = (np.arange(COUNT) - marker) / FS - delay
    active = (time_since_echo >= 0) & (time_since_echo < .020)
    signal = amplitude * np.sin(2*np.pi*(38000*time_since_echo + .5*SLOPE*time_since_echo**2)) * active
    assert active.sum() in (9999, 10000, 10001)
    assert np.flatnonzero(active)[-1] < COUNT - 1
    return signal, active


def quantize(signal):
    values = np.rint(signal + 2039.)
    clips = int(np.count_nonzero((values < 0) | (values > 4095)))
    return np.clip(values, 0, 4095).astype(np.uint16), clips


def verify(library, marker, amplitude):
    reports = []
    for distance in [100., 500.5, 1000., 1500.]:
        signal, active = echo(distance, marker, amplitude)
        adc, _ = quantize(signal)
        first = process(library, adc, marker)
        # The live method must match its slot in the six-method comparison.
        live = process(library, adc, marker, method=4)
        repeat = process(library, adc, marker)
        assert int(first[1][4]) == int(live[1][4])
        assert np.array_equal(first[1], repeat[1])
        assert first[3][0] == 0
        iq = np.empty(2048, np.int16)
        library.simulation_copy_iq(iq)
        # Independent floating FFT checks the sign, sample rate and bin mapping.
        checks = []
        frequencies = np.fft.fftfreq(1024, d=16/FS)
        valid = (np.abs(frequencies) >= 2*SLOPE*.1/C) & (np.abs(frequencies) <= 2*SLOPE*1.5/C)
        for widx in range(2):
            window = np.empty(1024, np.int32)
            library.simulation_window(window, widx)
            real = (iq[::2].astype(np.int64) * window) >> 11
            imag = (iq[1::2].astype(np.int64) * window) >> 11
            spectrum = np.fft.fft(real + 1j*imag)
            k = np.flatnonzero(valid)[np.argmax(np.abs(spectrum[valid])**2)]
            expected_millihz = int(abs(frequencies[k])*1000)
            assert abs(expected_millihz - int(first[1][widx*3])) <= 1
            checks.append(expected_millihz)
        reports.append({'distance_mm': distance, 'six_method_frequencies_millihz': first[1].tolist(),
                        'floating_fft_bins_millihz': checks, 'live_kaiser_matches': True, 'repeat_identical': True})
    return reports


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=HERE/'output')
    parser.add_argument('--trials', type=int, default=100)
    parser.add_argument('--noise-step-mm', type=float, default=10.)
    parser.add_argument('--dense-step-mm', type=float, default=1.)
    args = parser.parse_args()
    assert args.trials >= 2 and args.noise_step_mm > 0 and args.dense_step_mm > 0
    start = time.perf_counter()
    library, hashes, marker, amplitude, build_command = prepare(args.output)
    validation = verify(library, marker, amplitude)
    clean_rows, noisy_rows, positional_rows, summaries = [], [], [], []
    clean_distances = np.round(np.arange(100., 1500.0001, args.dense_step_mm), 8)
    assert clean_distances[-1] == 1500
    clean_errors = np.empty((len(clean_distances), 6))
    for i, distance in enumerate(clean_distances):
        signal, _ = echo(distance, marker, amplitude)
        adc, clipped = quantize(signal)
        estimates, freq, ranges, meta = process(library, adc, marker)
        clean_errors[i] = estimates - distance
        clean_rows.append({'distance_mm': distance, 'adc_clipped': clipped,
                           **{f'{k}_error_mm': clean_errors[i,j] for j,k in enumerate(IDS)}})
    print(f'Noiseless grid complete: {len(clean_distances)} positions', flush=True)
    positions = np.round(np.arange(100., 1500.0001, args.noise_step_mm), 8)
    assert positions[-1] == 1500
    errors = np.empty((len(positions), args.trials, 6))
    flags = np.empty_like(errors, dtype=bool)
    measured_snr, total_clips = [], 0
    for i, distance in enumerate(positions):
        signal, active = echo(distance, marker, amplitude)
        power = np.mean(signal[active]**2)
        sigma = np.sqrt(power / 100.)
        for trial in range(args.trials):
            seed = 20261130 + i * args.trials + trial
            noise = np.random.default_rng(seed).normal(0., sigma, COUNT)
            actual_snr = 10*np.log10(power / np.mean(noise[active]**2))
            adc, clipped = quantize(signal + noise)
            estimates, freq, ranges, meta = process(library, adc, marker)
            errors[i, trial] = estimates - distance
            flags[i, trial] = (meta[0] == 0) & (ranges >= 100) & (ranges <= 1500)
            total_clips += clipped
            measured_snr.append(actual_snr)
            row = {'distance_mm': distance, 'trial': trial, 'seed': seed,
                   'measured_pre_adc_snr_db': actual_snr, 'adc_clipped': clipped,
                   'firmware_clip_margin_count': int(meta[0])}
            for j, ident in enumerate(IDS):
                row.update({f'{ident}_error_mm': errors[i, trial, j],
                            f'{ident}_beat_millihz': int(freq[j]), f'{ident}_valid': int(flags[i, trial, j])})
            noisy_rows.append(row)
            if distance == 500 and trial == 0:
                iq = np.empty(2048, np.int16)
                library.simulation_copy_iq(iq)
                np.savez_compressed(args.output/'example_500mm.npz', clean_rx=signal, noise=noise,
                    adc=adc, iq_interleaved=iq, estimated_ranges_mm=estimates, seed=seed)
        for j, ident in enumerate(IDS):
            e = errors[i,:,j]
            positional_rows.append({'distance_mm': distance, 'id': ident, 'bias_mm': e.mean(),
                'std_mm': e.std(ddof=1), 'rmse_mm': np.sqrt(np.mean(e**2)),
                'p95_abs_error_mm': np.percentile(np.abs(e),95),
                'maximum_observed_abs_error_mm': np.max(np.abs(e)), 'valid_fraction': flags[i,:,j].mean()})
        if i % 20 == 0:
            print(f'20 dB: {i+1}/{len(positions)} positions, elapsed {time.perf_counter()-start:.1f} s', flush=True)
    for j, (ident, label) in enumerate(zip(IDS, LABELS)):
        for name, error in [('noiseless', clean_errors[:,j]), ('snr20db', errors[:,:,j].ravel())]:
            row = {'condition': name, 'id': ident, 'algorithm': label, 'observations': error.size,
                   'bias_mm': error.mean(), 'rmse_mm': np.sqrt(np.mean(error**2)),
                   'p95_abs_error_mm': np.percentile(np.abs(error),95),
                   'maximum_observed_abs_error_mm': np.max(np.abs(error)),
                   'fraction_abs_error_le_1mm': np.mean(np.abs(error)<=1)}
            if name == 'snr20db':
                row['pooled_within_position_std_mm'] = float(np.sqrt(np.mean(np.var(errors[:,:,j],axis=1,ddof=1))))
                row['firmware_valid_fraction'] = float(flags[:,:,j].mean())
            else:
                row['pooled_within_position_std_mm'] = ''
                row['firmware_valid_fraction'] = ''
            summaries.append(row)
    write_csv(args.output/'summary.csv', summaries)
    write_csv(args.output/'noiseless_distance_sweep.csv', clean_rows)
    write_csv(args.output/'snr20db_trials.csv', noisy_rows)
    write_csv(args.output/'snr20db_by_distance.csv', positional_rows)
    np.savez_compressed(args.output/'comparison_arrays.npz', clean_distances=clean_distances,
        clean_errors_mm=clean_errors, noisy_distances=positions, noisy_errors_mm=errors, firmware_valid=flags)
    for path, digest in hashes.items():
        if sha(REPO/path) != digest:
            raise RuntimeError('Live source changed during the run; results use the saved snapshot.')
    manifest = {'source_sha256': hashes, 'source_files_unchanged': True,
        'compiler': subprocess.run([build_command[0], '--version'], capture_output=True, text=True).stdout.splitlines()[0],
        'python': platform.python_version(), 'numpy': np.__version__, 'verification': validation,
        'parameters': {'adc_fs_hz': FS, 'adc_count': COUNT, 'adc_bits': 12, 'bias_codes': 2039,
            'echo_peak_codes': amplitude, 'tx_marker_sample': marker, 'chirp_hz': [38000,42000],
            'chirp_seconds': .020, 'sound_speed_m_s': C, 'slope_hz_s': SLOPE,
            'fir_taps':129, 'decimation':16, 'fft_points':1024, 'local_zoom_points':33,
            'range_mm':[100,1500], 'snr_rx_db':20, 'trials_per_distance':args.trials,
            'noisy_distance_step_mm':args.noise_step_mm, 'noiseless_distance_step_mm':args.dense_step_mm,
            'reflection_phase_rad':0, 'noise_seed_base':20261130},
        'snr_observed_before_adc_db': {'mean': float(np.mean(measured_snr)), 'min':float(min(measured_snr)),
                                     'max':float(max(measured_snr))},
        'adc_rail_clipped_samples': total_clips,
        'snr_definition': 'Expected active echo power divided by additive white Gaussian noise variance, before 12-bit ADC quantization.',
        'reference': {'doi':'10.3390/s22249899', 'year':2022, 'location':'Section 4',
            'title':'Modified FMCW Scheme for Improved Ultrasonic Positioning and Ranging of Unmanned Ground Vehicles at Distances < 50 mm',
            'paper_snr_db':[40,20,0,-20,-40],
            'use':'20 dB is a literature-informed simulation condition; paper hardware and waveform differ.'},
        'error_definition':'Estimated distance from firmware beat_millihz minus exact target distance; mm. No integer-mm display truncation.',
        'limits':['One ideal stationary reflected target; analytic fractional delay; zero extra reflection phase.',
                  'No transducer frequency response, multipath, leakage, analog delay, or clock/temperature drift.',
                  'Host-compiled original DSP validates numerical behavior, not MCU execution time or physical accuracy.',
                  'All observations including boundaries and invalid-range flags are retained.',
                  'Local zoom is the current 33-point direct-DFT implementation, not the older full-band 4096-point CZT.'],
        'elapsed_seconds': time.perf_counter()-start}
    (args.output/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps({'summary':summaries,'snr_db':manifest['snr_observed_before_adc_db'],
                      'clipped_samples':total_clips,'seconds':manifest['elapsed_seconds']},indent=2))


if __name__ == '__main__':
    main()
