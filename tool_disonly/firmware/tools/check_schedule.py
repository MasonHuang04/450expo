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
static struct { uint32_t CYCCNT, CTRL; } dwt = { UINT32_MAX - 1700000u, 0 };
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
#define __HAL_UART_GET_FLAG(u, flags) (input_count)
#define __HAL_UART_CLEAR_FLAG(u, flags) ((void)(u))
#define __HAL_UART_SEND_REQ(u, req) ((void)(u))
static const uint32_t SystemCoreClock = 170000000u;
static uint32_t now_us, tx_start_us, rx_start_us;
static uint8_t input_bytes[8];
static unsigned input_count;
static uint32_t app_temperature_source = 2u;
static bool rx_frame_done, rx_dma_error, acquisition_active;
static uint16_t rx_buffer[RX_SAMPLES];
static bool valid_distance = true;
static uint32_t dsp_us = 47800u;
static uint32_t uart_us = 1042u;
static HAL_StatusTypeDef uart_result = HAL_OK;
static HAL_StatusTypeDef timing_result = HAL_OK;
static bool queue_stop_during_dsp;
static bool temperature_due, temperature_busy;
static uint32_t temperature_done_at, temperature_reads;
static uint32_t temperature_speed_mm_s = 350280u;
static unsigned frames, stops, starts;
static uint32_t packet_range[100], packet_tx_start[100], packet_round_us[100], packet_timing_end[100];
static uint32_t last_distance_end_us;

static uint32_t HAL_GetTick(void)
{
    return UINT32_MAX - 60u + now_us / 1000u;
}

static HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *uart,
                                         uint8_t *out, unsigned bytes, unsigned timeout)
{
    assert(uart == &huart4 && bytes == 1u && timeout == 0u);
    assert(input_count);
    *out = input_bytes[0];
    --input_count;
    for (unsigned i = 0; i < input_count; ++i) input_bytes[i] = input_bytes[i + 1];
    return HAL_OK;
}

static uint32_t u32_from_le(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void queue_input(uint8_t value)
{
    assert(input_count < sizeof(input_bytes));
    input_bytes[input_count++] = value;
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
    assert(uart == &huart4 && timeout == 3u);
    assert(!acquisition_active && !app_tx_active);
    assert(u32_from_le(data + 2) == app_frame_count);
    assert(protocol_crc16(data, length - 2u) ==
           (uint16_t)(data[length - 2u] | data[length - 1u] << 8));
    assert(data[0] == 'D');
    if (data[1] == 'R') {
        assert(length == RX_DISTANCE_PACKET_SIZE);
        assert(frames < sizeof packet_range / sizeof packet_range[0]);
        packet_range[frames] = u32_from_le(data + 6);
        packet_tx_start[frames++] = tx_start_us;
        advance(uart_us);
        last_distance_end_us = now_us;
        return uart_result;
    }
    assert(data[1] == 'T' && length == RX_DISTANCE_TIMING_SIZE);
    assert((unsigned)(data[10] | data[11] << 8) == APP_CHIRP_METHOD);
    const uint32_t round_us = u32_from_le(data + 6);
    advance(1216u);
    if (round_us == 0u) {
        assert(!distance_streaming && app_state == APP_STATE_IDLE);
        ++stops;
    } else {
        assert(frames != 0u && round_us == last_distance_end_us - tx_start_us);
        packet_round_us[frames - 1u] = round_us;
        packet_timing_end[frames - 1u] = now_us;
    }
    return timing_result;
}

static bool FakeDSP(ChirpDspResult *result)
{
    *result = (ChirpDspResult){ .beat_millihz = 354295u, .range_mm = 310u,
                              .valid = valid_distance };
    advance(dsp_us);
    if (queue_stop_during_dsp) {
        queue_stop_during_dsp = false;
        queue_input('K');
        queue_input('s');
    }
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
    ++starts;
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
    queue_input(value);
    App_BasicProcess();
    assert(input_count == 0u);
}

static void check_back_to_back(unsigned first)
{
    for (unsigned i = first + 1u; i < frames; ++i) {
        /* Only the next foreground poll (100 us) and setup (2300 us) intervene. */
        assert(packet_tx_start[i] - packet_timing_end[i - 1u] == 2400u);
    }
}

int main(void)
{
    app_rx_sample_rate_hz = 500000u;
    dsp_us = 45500u;
    temperature_due = true;
    command('D');
    run_for(360000u);
    assert(frames >= 4u && distance_streaming);
    assert(temperature_reads == 1u && !temperature_busy);
    assert(packet_range[0] == 310256u);
    uint32_t new_range_um = (uint32_t)(((uint64_t)temperature_speed_mm_s * 354295u + 200000u) / 400000u);
    assert(new_range_um != packet_range[0] && packet_range[1] == new_range_um);
    assert(app_distance_frame_us == 79342u && app_distance_max_us == 79342u);
    assert(app_uart_frame_bytes == RX_DISTANCE_PACKET_SIZE + RX_DISTANCE_TIMING_SIZE);
    check_back_to_back(0u);
    const uint32_t fast_interval = packet_tx_start[1] - packet_tx_start[0];
    assert(fast_interval < 100000u);
    command('s');
    assert(!distance_streaming && !app_tx_active && stops == 1u);

    /* The 100-ms boundary has no effect on the result or the next start. */
    dsp_us = 150000u;
    const unsigned slow = frames;
    command('D');
    run_for(620000u);
    assert(frames >= slow + 3u && distance_streaming);
    check_back_to_back(slow);
    for (unsigned i = slow; i < frames; ++i) {
        assert(packet_range[i] == new_range_um);
        assert(packet_round_us[i] == 183842u);
    }
    assert(app_distance_max_us == 183842u);
    const uint32_t slow_interval = packet_tx_start[slow + 1u] - packet_tx_start[slow];
    command('s');
    assert(stops == 2u);

    /* Invalid ranges still report the time spent in the round. A queued STOP
       behind a keepalive during DSP is consumed before a second TX can start. */
    valid_distance = false;
    queue_stop_during_dsp = true;
    const unsigned invalid = frames, starts_before_stop = starts;
    command('D');
    run_for(250000u);
    assert(frames == invalid + 1u && starts == starts_before_stop + 1u);
    assert(packet_range[invalid] == RX_DISTANCE_INVALID && packet_round_us[invalid] == 183842u);
    assert(!distance_streaming && stops == 3u);

    /* A UART failure still ends the stream, including failure of the timing record. */
    valid_distance = true;
    dsp_us = 45500u;
    for (unsigned packet = 0u; packet < 2u; ++packet) {
        const unsigned failed = frames, errors_before = app_uart_send_errors;
        uart_result = packet == 0u ? HAL_TIMEOUT : HAL_OK;
        timing_result = packet == 1u ? HAL_TIMEOUT : HAL_OK;
        command('D');
        run_for(250000u);
        assert(frames == failed + 1u && !distance_streaming);
        assert(app_uart_send_errors == errors_before + 1u && app_uart_last_status == HAL_TIMEOUT);
        if (packet == 0u) assert(packet_round_us[failed] == 0u);
    }
    uart_result = timing_result = HAL_OK;

    command('D');
    run_for(1000000u);
    command('K');
    run_for(1100000u);
    assert(distance_streaming);
    run_for(1100000u);
    assert(!distance_streaming && !app_tx_active && !acquisition_active && stops == 3u);
    printf("PASS simulated TX spacing: fast %.3f ms, slow %.3f ms\n",
           fast_interval / 1000.0, slow_interval / 1000.0);
    puts("PASS TX-to-distance timing, same sequence and algorithm, invalid ranges, temperature, STOP and UART failures");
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
