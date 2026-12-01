/* Host-only bridge. The included DSP source is copied without edits. */
#include "rx_processing.c"

#if defined(_WIN32)
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

EXPORT int simulation_process(const uint16_t *adc, uint32_t marker,
    uint32_t method, uint32_t *frequencies, uint32_t *ranges, uint32_t *metadata)
{
    ChirpDspResult result;
    bool ok;
    if (method == 6u) {
        ok = chirp_dsp_process_mm_s(adc, 16384u, 500000u, marker,
            38000u, 42000u, 20000u, 343000u, 100u, 1500u, &result);
    } else {
        ok = chirp_dsp_process_method_mm_s(adc, 16384u, 500000u, marker,
            38000u, 42000u, 20000u, 343000u, 100u, 1500u, method, &result);
    }
    for (uint32_t i = 0u; i < 6u; ++i) {
        frequencies[i] = result.method_beat_millihz[i];
        ranges[i] = result.method_range_mm[i];
    }
    metadata[0] = result.clipped_count;
    metadata[1] = result.mean_code;
    metadata[2] = result.valid ? 1u : 0u;
    metadata[3] = result.peak_ratio_x100;
    return ok ? 1 : 0;
}

EXPORT void simulation_copy_iq(int16_t *output)
{
    const int16_t *iq = chirp_dsp_baseband_iq();
    for (uint32_t i = 0u; i < 2048u; ++i) output[i] = iq[i];
}

EXPORT void simulation_window(int32_t *output, uint32_t kaiser)
{
    for (uint32_t i = 0u; i < 1024u; ++i)
        output[i] = chirp_window_q15(i, kaiser != 0u);
}
