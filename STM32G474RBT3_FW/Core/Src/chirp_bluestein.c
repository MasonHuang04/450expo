#include "chirp_bluestein.h"
#include "rx_processing.h"
#include "bluestein_twiddles.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define BLUESTEIN_FFT_SIZE 2048u
#define TWO_PI 6.28318530717958647693

_Static_assert(BLUESTEIN_FFT_SIZE >= CHIRP_DSP_FFT_SIZE + CHIRP_BLUESTEIN_POINTS - 1u,
               "Bluestein FFT must hold the linear convolution");
_Static_assert(CHIRP_BLUESTEIN_POINTS >= 2u && CHIRP_BLUESTEIN_POINTS <= CHIRP_DSP_FFT_SIZE,
               "Kernel generation requires 2..1024 output points");
_Static_assert(CHIRP_BLUESTEIN_DENSE_POINTS <= CHIRP_DSP_FFT_SIZE &&
               BLUESTEIN_FFT_SIZE >= CHIRP_DSP_FFT_SIZE + CHIRP_BLUESTEIN_DENSE_POINTS - 1u,
               "Dense CZT must fit the existing kernel and FFT buffers");

static float bluestein_signal[2u * BLUESTEIN_FFT_SIZE];
static float bluestein_kernel[2u * BLUESTEIN_FFT_SIZE];
/* Kernel coefficients depend only on grid spacing and output length, never
   on the captured samples, selected window, or coarse-peak start frequency. */
static double kernel_step_turns;
static uint32_t kernel_points;
static bool kernel_ready;

static void unit_phasor(double turns, float *real, float *imaginary)
{
    /* Reduce in double precision before calling the Cortex-M4F float routines. */
    const float angle = (float)(TWO_PI * (turns - floor(turns + 0.5)));
    *real = cosf(angle);
    *imaginary = sinf(angle);
}

static void fft_2048(float *data, bool inverse)
{
    uint32_t reversed = 0u;
    for (uint32_t i = 1u; i < BLUESTEIN_FFT_SIZE; ++i) {
        uint32_t bit = BLUESTEIN_FFT_SIZE >> 1u;
        while ((reversed & bit) != 0u) { reversed ^= bit; bit >>= 1u; }
        reversed ^= bit;
        if (i < reversed) {
            const float real = data[2u * i], imaginary = data[2u * i + 1u];
            data[2u * i] = data[2u * reversed];
            data[2u * i + 1u] = data[2u * reversed + 1u];
            data[2u * reversed] = real;
            data[2u * reversed + 1u] = imaginary;
        }
    }

    for (uint32_t length = 2u; length <= BLUESTEIN_FFT_SIZE; length <<= 1u) {
        const uint32_t half = length >> 1u;
        const uint32_t stride = BLUESTEIN_FFT_SIZE / length;
        for (uint32_t k = 0u; k < half; ++k) {
            const float wr = bluestein_twiddles[2u * k * stride];
            const float forward_wi = bluestein_twiddles[2u * k * stride + 1u];
            const float wi = inverse ? -forward_wi : forward_wi;
            for (uint32_t even = k; even < BLUESTEIN_FFT_SIZE; even += length) {
                const uint32_t odd = even + half;
                const float ar = data[2u * even], ai = data[2u * even + 1u];
                const float br = data[2u * odd], bi = data[2u * odd + 1u];
                const float tr = wr * br - wi * bi, ti = wr * bi + wi * br;
                data[2u * even] = ar + tr;
                data[2u * even + 1u] = ai + ti;
                data[2u * odd] = ar - tr;
                data[2u * odd + 1u] = ai - ti;
            }
        }
    }
    if (inverse) {
        for (uint32_t i = 0u; i < 2u * BLUESTEIN_FFT_SIZE; ++i)
            data[i] /= (float)BLUESTEIN_FFT_SIZE;
    }
}

/* X[k] = sum x[n] A^-n W^(n*k), A=exp(j*2*pi*f0/fs),
 * W=exp(-j*2*pi*df/fs). Factoring n*k=(n*n+k*k-(k-n)^2)/2
 * gives a[n]=x[n] A^-n W^(n*n/2), b[m]=W^(-m*m/2), and
 * X[k]=W^(k*k/2) (a*b)[k]. Negative kernel indices wrap at FFT_SIZE.
 * See Rabiner, Schafer & Rader, IEEE TAU 17(2), 1969, 86-92. */
static void bluestein_transform(const int16_t *iq, const int16_t *window_q15,
                                double start_turns, double step_turns, uint32_t points)
{
    memset(bluestein_signal, 0, sizeof(bluestein_signal));
    const bool rebuild_kernel = !kernel_ready || kernel_step_turns != step_turns ||
                                kernel_points != points;
    if (rebuild_kernel) memset(bluestein_kernel, 0, sizeof(bluestein_kernel));
    for (uint32_t n = 0u; n < CHIRP_DSP_FFT_SIZE; ++n) {
        float wr, wi;
        const double quadratic = 0.5 * step_turns * n * n;
        unit_phasor(-start_turns * n - quadratic, &wr, &wi);
        /* Match the existing windowed integer input, including its rounding. */
        const float real = (float)(((int64_t)iq[2u * n] * window_q15[n]) >> 11u);
        const float imaginary = (float)(((int64_t)iq[2u * n + 1u] * window_q15[n]) >> 11u);
        bluestein_signal[2u * n] = real * wr - imaginary * wi;
        bluestein_signal[2u * n + 1u] = real * wi + imaginary * wr;

        if (rebuild_kernel) {
            unit_phasor(quadratic, &wr, &wi);
            if (n < points) {
                bluestein_kernel[2u * n] = wr;
                bluestein_kernel[2u * n + 1u] = wi;
            }
            if (n != 0u) {
                bluestein_kernel[2u * (BLUESTEIN_FFT_SIZE - n)] = wr;
                bluestein_kernel[2u * (BLUESTEIN_FFT_SIZE - n) + 1u] = wi;
            }
        }
    }

    fft_2048(bluestein_signal, false);
    if (rebuild_kernel) {
        fft_2048(bluestein_kernel, false);
        kernel_step_turns = step_turns;
        kernel_points = points;
        kernel_ready = true;
    }
    for (uint32_t k = 0u; k < BLUESTEIN_FFT_SIZE; ++k) {
        const float ar = bluestein_signal[2u * k], ai = bluestein_signal[2u * k + 1u];
        const float br = bluestein_kernel[2u * k], bi = bluestein_kernel[2u * k + 1u];
        bluestein_signal[2u * k] = ar * br - ai * bi;
        bluestein_signal[2u * k + 1u] = ar * bi + ai * br;
    }
    fft_2048(bluestein_signal, true);
    for (uint32_t k = 0u; k < points; ++k) {
        float wr, wi;
        unit_phasor(-0.5 * step_turns * k * k, &wr, &wi);
        const float real = bluestein_signal[2u * k], imaginary = bluestein_signal[2u * k + 1u];
        bluestein_signal[2u * k] = real * wr - imaginary * wi;
        bluestein_signal[2u * k + 1u] = real * wi + imaginary * wr;
    }
}

/* Dense-grid neighbours can have nearly equal float powers. A bounded
 * five-point check uses a double oscillator with constant extra storage. */
static double windowed_power(const int16_t *iq, const int16_t *window_q15,
                             double frequency_turns)
{
    const double angle = -TWO_PI * frequency_turns;
    const double step_real = cos(angle), step_imaginary = sin(angle);
    double wr = 1.0, wi = 0.0, sum_real = 0.0, sum_imaginary = 0.0;
    for (uint32_t n = 0u; n < CHIRP_DSP_FFT_SIZE; ++n) {
        const double real = (double)(((int64_t)iq[2u * n] * window_q15[n]) >> 11u);
        const double imaginary = (double)(((int64_t)iq[2u * n + 1u] * window_q15[n]) >> 11u);
        sum_real += real * wr - imaginary * wi;
        sum_imaginary += real * wi + imaginary * wr;
        const double next_real = wr * step_real - wi * step_imaginary;
        wi = wr * step_imaginary + wi * step_real;
        wr = next_real;
    }
    return sum_real * sum_real + sum_imaginary * sum_imaginary;
}

bool chirp_bluestein_peak_with_points_millihz(const int16_t *iq, const int16_t *window_q15,
    uint32_t sample_rate_hz, int32_t signed_bin, uint32_t min_beat_millihz,
    uint32_t max_beat_millihz, uint32_t points, uint32_t *frequency_millihz)
{
    if (iq == NULL || window_q15 == NULL || frequency_millihz == NULL ||
        points < 2u || points > CHIRP_DSP_FFT_SIZE ||
        sample_rate_hz == 0u || sample_rate_hz > 1000000u || signed_bin == 0 ||
        signed_bin <= -(int32_t)(CHIRP_DSP_FFT_SIZE / 2u) ||
        signed_bin >= (int32_t)(CHIRP_DSP_FFT_SIZE / 2u) ||
        min_beat_millihz >= max_beat_millihz) return false;
    const uint32_t bin = (uint32_t)((signed_bin < 0) ? -signed_bin : signed_bin);
    const uint32_t center = (uint32_t)((uint64_t)bin * sample_rate_hz * 1000u / CHIRP_DSP_FFT_SIZE);
    const uint32_t half_bin = sample_rate_hz * 1000u / (2u * CHIRP_DSP_FFT_SIZE);
    uint32_t low = center - half_bin, high = center + half_bin;
    if (low < min_beat_millihz) low = min_beat_millihz;
    if (high > max_beat_millihz) high = max_beat_millihz;
    if (high <= low) return false;

    const double direction = (signed_bin < 0) ? -1.0 : 1.0;
    const double start_turns = direction * low / (1000.0 * sample_rate_hz);
    const double step_turns = direction * (high - low) /
        (1000.0 * sample_rate_hz * (points - 1u));
    bluestein_transform(iq, window_q15, start_turns, step_turns, points);

    float best_power = 0.0f;
    uint32_t best_point = 0u;
    for (uint32_t k = 0u; k < points; ++k) {
        const float real = bluestein_signal[2u * k], imaginary = bluestein_signal[2u * k + 1u];
        const float power = real * real + imaginary * imaginary;
        if (power > best_power) { best_power = power; best_point = k; }
    }
    if (!(best_power > 0.0f) || !isfinite(best_power)) return false;
    if (points == CHIRP_BLUESTEIN_DENSE_POINTS) {
        const uint32_t first = (best_point > 2u) ? best_point - 2u : 0u;
        const uint32_t past_last = (best_point + 3u < points) ? best_point + 3u : points;
        double refined_power = -1.0;
        for (uint32_t k = first; k < past_last; ++k) {
            const double power = windowed_power(iq, window_q15, start_turns + step_turns * k);
            if (power > refined_power) { refined_power = power; best_point = k; }
        }
    }
    *frequency_millihz = low + (uint32_t)(((uint64_t)(high - low) * best_point +
        (points - 1u) / 2u) / (points - 1u));
    return true;
}

bool chirp_bluestein_peak_millihz(const int16_t *iq, const int16_t *window_q15,
    uint32_t sample_rate_hz, int32_t signed_bin, uint32_t min_beat_millihz,
    uint32_t max_beat_millihz, uint32_t *frequency_millihz)
{
    return chirp_bluestein_peak_with_points_millihz(iq, window_q15, sample_rate_hz,
        signed_bin, min_beat_millihz, max_beat_millihz,
        CHIRP_BLUESTEIN_POINTS, frequency_millihz);
}
