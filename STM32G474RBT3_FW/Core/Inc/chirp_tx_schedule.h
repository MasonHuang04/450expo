#ifndef CHIRP_TX_SCHEDULE_H
#define CHIRP_TX_SCHEDULE_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Phase-defined linear-in-time FM: phase(t) = f0*t + slope*t*t/2.
   Consecutive whole-cycle crossings have frequencies sqrt(f0^2+2*slope*n).
   The stable crossing interval is 2/(f(n)+f(n+1)), avoiding subtraction of
   nearly equal times. Round to the HRTIM counter grid, not integer Hz. */
static inline uint32_t chirp_tx_period_ticks(uint32_t cycle, uint32_t start_hz,
    uint32_t end_hz, uint32_t duration_us, uint32_t timer_clock_hz)
{
    if ((start_hz == 0u) || (end_hz <= start_hz) || (duration_us == 0u)) return 0u;
    const float slope = (float)(end_hz - start_hz) * (1000000.0f / (float)duration_us);
    const float f0_squared = (float)start_hz * (float)start_hz;
    const float left = sqrtf(f0_squared + 2.0f * slope * (float)cycle);
    const float right = sqrtf(f0_squared + 2.0f * slope * (float)(cycle + 1u));
    return (uint32_t)(2.0f * (float)timer_clock_hz / (left + right) + 0.5f);
}

/* Preserve the positive/negative pulse centres and carrier period while
 * lowering the fundamental drive voltage. Increasing the symmetric edge gap
 * never reduces the original both-low interval. 0 is exactly the old table.
 * This changes excitation duty, not the bridge supply or output voltage rails.
 */
static inline bool chirp_tx_compare_ticks(uint32_t period, uint32_t minimum_edge_gap,
    uint32_t pulse_permille, uint32_t compares[4])
{
    const uint32_t half = period / 2u;
    if (compares == NULL || period > 0xFFDFu || minimum_edge_gap < 32u ||
        minimum_edge_gap >= half || half <= 2u * minimum_edge_gap || pulse_permille > 500u ||
        (pulse_permille != 0u && pulse_permille < 20u)) return false;

    uint32_t edge_gap = minimum_edge_gap;
    if (pulse_permille != 0u) {
        const uint32_t width = (period * pulse_permille) / 1000u;
        if (width == 0u) return false;
        const uint32_t centred_gap = (half - width) / 2u;
        if (centred_gap > edge_gap) edge_gap = centred_gap;
    }
    compares[0] = edge_gap;
    compares[1] = half - edge_gap;
    compares[2] = half + edge_gap;
    compares[3] = period - edge_gap;
    return true;
}

#endif
