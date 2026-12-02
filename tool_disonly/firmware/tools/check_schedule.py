"""Exercise the compiled C scheduling and send paths with a simulated HAL clock."""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory


MOCK_HAL = r"""
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"
#include "rx_processing.h"
#include "temperature_compensation.h"

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { unsigned ISR; } USART_TypeDef;
typedef struct { USART_TypeDef *Instance; } UART_HandleTypeDef;
static USART_TypeDef uart_regs;
static UART_HandleTypeDef huart4 = { &uart_regs };
static struct { uint32_t CYCCNT, CTRL; } dwt = { UINT32_MAX - 170000u, 0 };
static struct { uint32_t DEMCR; } core_debug;
#define DWT (&dwt)
#define CoreDebug (&core_debug)
#define CoreDebug_DEMCR_TRCENA_Msk 1u
#define DWT_CTRL_CYCCNTENA_Msk 1u
#define USART_ISR_ORE 1u
#define USART_ISR_FE 2u
#define USART_ISR_NE 4u
#define USART_ISR_PE 8u
#define UART_CLEAR_OREF 1u
#define UART_CLEAR_FEF 2u
#define UART_CLEAR_NEF 4u
#define UART_CLEAR_PEF 8u
#define UART_RXDATA_FLUSH_REQUEST 1u
#define UART_FLAG_RXNE 1u
#define RESET 0u
#define __HAL_UART_GET_FLAG(u, flags) (input_byte)
#define __HAL_UART_CLEAR_FLAG(u, flags) ((void)(u))
#define __HAL_UART_SEND_REQ(u, req) ((void)(u))
static const uint32_t SystemCoreClock = 170000000u;
static uint32_t now_us, tx_start_us, rx_start_us;
static uint8_t input_byte;
static uint32_t app_temperature_source = 2u;
static bool rx_frame_done, rx_dma_error, acquisition_active;
static uint16_t rx_buffer[RX_SAMPLES];
static bool valid_distance = true;
static uint32_t dsp_us = 47800u;
static uint32_t uart_us = 1042u;
static HAL_StatusTypeDef uart_result = HAL_OK;
static bool temperature_due, temperature_busy;
static uint32_t temperature_done_at, temperature_reads;
static uint32_t temperature_speed_mm_s = 350280u;
static unsigned frames;
static uint32_t packet_start[100], packet_range[100];

static uint32_t HAL_GetTick(void)
{
    return UINT32_MAX - 60u + now_us / 1000u;
}

static HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *uart,
                                         uint8_t *out, unsigned bytes, unsigned timeout)
{
    assert(uart == &huart4 && bytes == 1u && timeout == 0u);
    *out = input_byte;
    input_byte = 0u;
    return HAL_OK;
}

static uint32_t u32_from_le(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
"""

STUBS_AND_TEST = r"""
static void advance(uint32_t microseconds)
{
    now_us += microseconds;
    DWT->CYCCNT += microseconds * 170u;
    if (acquisition_active && now_us - rx_start_us >= 32768u) {
        acquisition_active = false;
        rx_frame_done = true;
    }
    if (app_tx_active && !app_tx_dma_done && now_us - tx_start_us >= 20000u) {
        app_tx_dma_done = 1u;
        tx_dma_finished_tick = HAL_GetTick();
    }
}

static HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart,
                                          const uint8_t *data, size_t length, unsigned timeout)
{
    assert(uart == &huart4 && length == 12u && timeout == 3u);
    assert(frames < sizeof packet_range / sizeof packet_range[0]);
    assert(data[0] == 'D' && data[1] == 'R');
    assert(u32_from_le(data + 2) == app_frame_count);
    assert(protocol_crc16(data, 10u) == (uint16_t)(data[10] | data[11] << 8));
    packet_range[frames] = u32_from_le(data + 6);
    packet_start[frames++] = now_us;
    advance(uart_us);
    return uart_result;
}

static bool FakeDSP(ChirpDspResult *result)
{
    *result = (ChirpDspResult){ .beat_millihz = 354295u, .range_mm = 310u,
                              .valid = valid_distance };
    advance(dsp_us);
    return true;
}
#define chirp_dsp_process_method_mm_s(samples, count, rate, mark, f0, f1, len, c, minr, maxr, method, result) FakeDSP(result)
#define chirp_dsp_synthesize_echo(...) true

const int16_t *chirp_dsp_baseband_iq(void)
{
    return NULL;
}

static bool App_TemperatureProcess(bool may_start)
{
    if (temperature_busy) {
        if (now_us < temperature_done_at) return true;
        temperature_busy = false;
        temperature_speed_mm_s += 606u;
        return false;
    }
    if (temperature_due && may_start) {
        assert(!acquisition_active && !app_tx_active);
        temperature_due = false;
        temperature_busy = true;
        temperature_done_at = now_us + 9500u;
        ++temperature_reads;
        return true;
    }
    return false;
}

static TemperatureSnapshot App_TemperatureSnapshot(uint32_t now)
{
    (void)now;
    return (TemperatureSnapshot){ .sound_speed_mm_s = temperature_speed_mm_s, .valid = true };
}

static HAL_StatusTypeDef BasicConfigureChirp(void)
{
    advance(2300u);
    return HAL_OK;
}

static HAL_StatusTypeDef BasicConfigureTx(uint32_t frequency, uint32_t cycles)
{
    (void)frequency;
    (void)cycles;
    assert(false);
    return HAL_ERROR;
}

static HAL_StatusTypeDef App_StartRxFrame(void)
{
    assert(!acquisition_active && !app_tx_active);
    acquisition_active = true;
    rx_start_us = now_us;
    return HAL_OK;
}

static void App_StopRxFrame(void)
{
    acquisition_active = false;
}

static HAL_StatusTypeDef BasicStartTx(void)
{
    app_tx_active = 1u;
    tx_start_us = now_us;
    tx_started_cycles = DWT->CYCCNT;
    tx_deadline_cycles = 21000u * 170u;
    return HAL_OK;
}

static void BasicStopTx(void)
{
    app_tx_active = 0u;
}

static void BasicSummarizeRx(void)
{
    app_rx_valid = 1u;
}
"""

CHECKS = r"""
static void run_for(uint32_t microseconds)
{
    const uint32_t end = now_us + microseconds;
    while (now_us < end) {
        App_BasicProcess();
        advance(100u);
    }
}

static void command(uint8_t value)
{
    input_byte = value;
    App_BasicProcess();
    assert(input_byte == 0u);
}

int main(void)
{
    app_rx_sample_rate_hz = 500000u;
    dsp_us = 45500u;
    command('D');
    run_for(385000u);
    assert(frames == 4u);
    for (unsigned i = 0; i < 4u; ++i) {
        assert(packet_range[i] == 310256u);
        if (i != 0u) {
            const uint32_t interval = packet_start[i] - packet_start[i - 1u];
            assert(interval >= 99000u && interval <= 101000u);
        }
    }
    /* Launch deadlines use the 1-ms HAL tick; round durations below remain
       checked strictly against 100000 us with the cycle counter. */
    const uint32_t fast_interval_us = packet_start[1] - packet_start[0];
    assert(app_distance_max_us >= 81000u && app_distance_max_us < 83000u);
    assert(app_distance_deadline_misses == 0u);
    valid_distance = false;
    run_for(100000u);
    assert(frames == 5u && packet_range[4] == RX_DISTANCE_INVALID);
    command('s');
    run_for(300000u);
    assert(!distance_streaming && !app_tx_active && frames == 5u);

    /* Slower DSP still completes within its budget and starts at 10 Hz. */
    valid_distance = true;
    dsp_us = 47800u;
    const unsigned slower_origin = frames;
    command('D');
    run_for(400000u);
    assert(frames >= slower_origin + 4u && distance_streaming);
    const uint32_t slower_interval_us = packet_start[slower_origin+1u] - packet_start[slower_origin];
    assert(slower_interval_us >= 99000u && slower_interval_us <= 101000u);
    assert(app_distance_deadline_misses == 0u);
    /* A due ADC5 read may use the remaining slack before 100 ms. */
    temperature_due = true;
    run_for(300000u);
    assert(temperature_reads == 1u && distance_streaming);
    assert(app_distance_deadline_misses == 0u);
    uint32_t longest_interval_us = 0u;
    for (unsigned i = slower_origin + 1u; i < frames; ++i) {
        const uint32_t interval = packet_start[i] - packet_start[i - 1u];
        assert(interval >= 99000u && interval <= 101000u);
        if (interval > longest_interval_us) longest_interval_us = interval;
    }
    assert(longest_interval_us >= 99000u);
    command('s');

    /* Reproduce Kaiser local CZT 33: about 62.29 ms DSP leaves too little
       post-frame slack for the old 10-ms temperature-start guard. */
    dsp_us = 62290u;
    const unsigned near_budget_origin = frames;
    command('D');
    run_for(300000u);
    const uint32_t reads_before = temperature_reads;
    const unsigned frames_before_temperature = frames;
    const uint32_t old_range_um = (uint32_t)(((uint64_t)temperature_speed_mm_s * 354295u + 200000u) / 400000u);
    temperature_due = true;
    run_for(400000u);
    assert(temperature_reads == reads_before + 1u);
    assert(!temperature_busy && distance_streaming);
    assert(app_distance_deadline_misses == 0u && app_distance_max_us < 100000u);
    const uint32_t new_range_um = (uint32_t)(((uint64_t)temperature_speed_mm_s * 354295u + 200000u) / 400000u);
    assert(new_range_um != old_range_um);
    assert(packet_range[frames_before_temperature] == old_range_um);
    assert(packet_range[frames_before_temperature + 1u] == new_range_um);
    for (unsigned i = near_budget_origin + 1u; i < frames; ++i) {
        const uint32_t interval = packet_start[i] - packet_start[i - 1u];
        assert(interval >= 99000u && interval <= 101000u);
    }
    command('s');
    const unsigned before_overrun = frames;

    valid_distance = true;
    dsp_us = 150000u;
    command('D');
    run_for(250000u);
    assert(frames == before_overrun + 1u && packet_range[before_overrun] == RX_DISTANCE_DEADLINE_MISS);
    assert(app_distance_deadline_misses == 1u && !distance_streaming);
    command('K');
    run_for(200000u);
    assert(frames == before_overrun + 1u);

    /* A timeout during transmission stops the stream even if DSP was fast. */
    const unsigned before_uart_error = frames;
    const uint32_t errors_before = app_uart_send_errors;
    dsp_us = 45500u;
    uart_us = 3000u;
    uart_result = HAL_TIMEOUT;
    command('D');
    run_for(250000u);
    assert(frames == before_uart_error + 1u && !distance_streaming);
    assert(app_uart_send_errors == errors_before + 1u);
    assert(app_uart_last_status == HAL_TIMEOUT && app_distance_deadline_misses == 0u);

    /* A delayed but successful send may cross the full-round deadline. */
    const unsigned before_late_send = frames;
    dsp_us = 62290u;
    uart_result = HAL_OK;
    command('D');
    run_for(250000u);
    assert(frames == before_late_send + 1u && !distance_streaming);
    assert(app_distance_frame_us >= 100000u && app_distance_deadline_misses == 1u);
    uart_us = 1042u;

    dsp_us = 47800u;
    command('D');
    run_for(1000000u);
    command('K');
    run_for(1100000u);
    assert(distance_streaming);
    run_for(1000000u);
    assert(!distance_streaming && !app_tx_active && !acquisition_active);
    printf("PASS simulated intervals: fast %.3f ms, slower round %.3f ms, temperature %.3f ms\n",
           fast_interval_us / 1000.0, slower_interval_us / 1000.0, longest_interval_us / 1000.0);
    puts("PASS exactly 12 UART bytes per result, fractional distance, invalid sentinel, stop, budget and keepalive");
    puts("PASS 62.29-ms DSP: due temperature scan completes without starving or changing the active frame's sound speed");
    puts("PASS UART timeout and late successful send stop subsequent measurements");
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc", default="gcc")
    args = parser.parse_args()
    gcc = shutil.which(args.gcc)
    if gcc is None:
        parser.error("Host GCC is required.")
    core = Path(__file__).resolve().parents[3] / "STM32G474RBT3_FW/Core"
    header = (core / "Inc/mcu_acquisition_control.h").read_text(encoding="utf-8")
    source = (core / "Src/mcu_acquisition_control.c").read_text(encoding="utf-8")
    config_names = "RX_SAMPLES|APP_CHIRP_START_HZ|APP_CHIRP_END_HZ|APP_CHIRP_DURATION_US|APP_CHIRP_MAX_RANGE_MM|APP_CHIRP_SIM_TX_MARKER_SAMPLE|APP_CHIRP_SIM_ECHO_PEAK_CODES"
    defines = re.findall(r"^#define (?:" + config_names + r") .+$", header, re.M)
    defines.append(re.search(r"^#define APP_TEMPERATURE_ADC_TIMEOUT_MS .+$",
                   (core / "Inc/temperature_monitor.h").read_text(), re.M)[0])
    enums = header[header.index("enum {"):header.index("/* Public globals")]
    public = source[source.index("volatile uint32_t app_command;"):source.index("static bool uart_pin_test_active;")]
    state = source[source.index("static volatile uint32_t tx_dma_error;"):source.index("static void BasicPollSerialCommand(void)")]
    send = source[source.index("static void BasicPollSerialCommand(void)"):source.index("void App_EmergencyOutputsOff(void)")]
    fail = source[source.index("static void BasicFail("):source.index("static HAL_StatusTypeDef BasicConfigureTx(")]
    foreground = source[source.index("    BasicPollSerialCommand();", source.index("void App_BasicProcess(void)")):]
    program = "\n".join([*defines, "#define APP_CHIRP_METHOD 4u", enums, MOCK_HAL, public,
                         state, STUBS_AND_TEST, send, fail,
                         "void App_BasicProcess(void) {\n" + foreground, CHECKS])
    with TemporaryDirectory(prefix="distance_schedule_") as temporary:
        file = Path(temporary) / "check.c"
        exe = file.with_suffix(".exe")
        file.write_text(program, encoding="utf-8")
        env = dict(os.environ, PATH=str(Path(gcc).parent) + os.pathsep + os.environ["PATH"])
        subprocess.run([gcc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I" + str(core / "Inc"), str(file), str(core / "Src/protocol.c"),
                        "-o", str(exe)], check=True, env=env)
        subprocess.run([str(exe)], check=True, env=env)


if __name__ == "__main__":
    main()
