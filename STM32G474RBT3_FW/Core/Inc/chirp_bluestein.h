#ifndef CHIRP_BLUESTEIN_H
#define CHIRP_BLUESTEIN_H

#include <stdbool.h>
#include <stdint.h>

#define CHIRP_BLUESTEIN_POINTS 65u
#define CHIRP_BLUESTEIN_33_POINTS 33u
#define CHIRP_BLUESTEIN_DENSE_POINTS 1024u

/* 1024 interleaved I/Q samples and 1024 Q15 window coefficients.
 * Evaluate a unit-circle CZT over the clipped +/-0.5-bin coarse-peak interval.
 * The two static FFT buffers use 32 KiB. Calls are foreground-only and serial.
 * On failure, frequency_millihz is left untouched. */
bool chirp_bluestein_peak_millihz(const int16_t *iq, const int16_t *window_q15,
    uint32_t sample_rate_hz, int32_t signed_bin, uint32_t min_beat_millihz,
    uint32_t max_beat_millihz, uint32_t *frequency_millihz);

/* Select 2..1024 points on the same frequency interval. The 1024-point mode
 * rechecks up to five near-maximum grid powers in double precision. */
bool chirp_bluestein_peak_with_points_millihz(const int16_t *iq, const int16_t *window_q15,
    uint32_t sample_rate_hz, int32_t signed_bin, uint32_t min_beat_millihz,
    uint32_t max_beat_millihz, uint32_t points, uint32_t *frequency_millihz);

#endif
