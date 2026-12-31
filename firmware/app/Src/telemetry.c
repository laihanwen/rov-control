/**
 * @file    telemetry.c
 * @brief   USART2 non-blocking 24-byte relative Euler-angle telemetry v1
 *
 * Frame format (24 bytes, all multi-byte fields little-endian):
 *   [0..1]   magic      : 0xA5 0x5A
 *   [2]      version    : 0x01
 *   [3]      type       : 0x01 (relative Euler angles)
 *   [4..5]   sequence   : uint16 LE (increments on HAL_OK TX start, wraps 65535 -> 0)
 *   [6..9]   sample_ms  : uint32 LE (HAL_GetTick() at H30 0x40 parse)
 *   [10..13] pitch_deg  : float32 LE (Angle_Measure.pit)
 *   [14..17] roll_deg   : float32 LE (Angle_Measure.rol)
 *   [18..21] yaw_deg    : float32 LE (Angle_Measure.yaw)
 *   [22..23] crc        : uint16 LE (CRC-16/CCITT-FALSE over bytes [2..21])
 */

#include "telemetry.h"
#include "rov_config.h"
#include "usart.h"
#include <string.h>

static uint8_t  tx_frame[TELEMETRY_FRAME_SIZE];
static uint16_t tx_sequence   = 0;
static uint32_t tx_last_ms    = 0;
static uint32_t tx_last_sid   = 0;
static uint8_t  tx_has_sent   = 0;

static void Telemetry_PutU16LE(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static void Telemetry_PutU32LE(uint8_t *p, uint32_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
    p[2] = (uint8_t)(value >> 16);
    p[3] = (uint8_t)(value >> 24);
}

static void Telemetry_PutFloatLE(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    Telemetry_PutU32LE(p, bits);
}

uint16_t Telemetry_CRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint16_t i = 0; i < len; ++i)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0; bit < 8U; ++bit)
        {
            crc = (crc & 0x8000U)
                ? (uint16_t)((crc << 1) ^ 0x1021U)
                : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

void Telemetry_PackAttitudeFrame(uint8_t out[TELEMETRY_FRAME_SIZE],
                                 uint16_t sequence,
                                 uint32_t sample_ms,
                                 const FLOAT_Angle *angle)
{
    uint16_t crc;
    out[0] = TELEMETRY_MAGIC_0;
    out[1] = TELEMETRY_MAGIC_1;
    out[2] = TELEMETRY_VERSION;
    out[3] = TELEMETRY_TYPE_EULER_REL;
    Telemetry_PutU16LE(&out[4], sequence);
    Telemetry_PutU32LE(&out[6], sample_ms);
    Telemetry_PutFloatLE(&out[10], angle->pit);
    Telemetry_PutFloatLE(&out[14], angle->rol);
    Telemetry_PutFloatLE(&out[18], angle->yaw);
    crc = Telemetry_CRC16(&out[2], 20U);
    Telemetry_PutU16LE(&out[22], crc);
}

void Telemetry_Reset(void)
{
    tx_sequence = 0;
    tx_last_ms  = 0;
    tx_last_sid = 0;
    tx_has_sent = 0;
}

void Telemetry_Task(void)
{
    FLOAT_Angle sample;
    uint32_t sample_id = 0;
    uint32_t sample_ms = 0;
    uint8_t  calibrated = 0;
    uint32_t now = HAL_GetTick();
    uint32_t primask;
    int      tx_status = HAL_BUSY;

    if (tx_has_sent && (uint32_t)(now - tx_last_ms) < ROV_TELEMETRY_PERIOD_MS)
        return;

    /* gState tracks TX state; RxState can remain BUSY_RX concurrently. */
    if (huart2.gState != HAL_UART_STATE_READY)
        return;

    IMU_GetSnapshot(&sample, &sample_id, &sample_ms, &calibrated);
    if (!calibrated || sample_id == tx_last_sid)
        return;

    now = HAL_GetTick();
    if ((uint32_t)(now - sample_ms) > ROV_TELEMETRY_MAX_AGE_MS)
        return;

    Telemetry_PackAttitudeFrame(tx_frame, tx_sequence, sample_ms, &sample);

    /*
     * Briefly mask interrupts around gState check + HAL_UART_Transmit_IT()
     * so HAL's huart2.ErrorCode = HAL_UART_ERROR_NONE reset cannot race
     * with USART2's RX callback error check.
     */
    primask = __get_PRIMASK();
    __disable_irq();
    if (huart2.gState == HAL_UART_STATE_READY)
    {
        tx_status = HAL_UART_Transmit_IT(&huart2, tx_frame, sizeof(tx_frame));
    }
    __set_PRIMASK(primask);

    if (tx_status == HAL_OK)
    {
        tx_last_ms  = now;
        tx_last_sid = sample_id;
        tx_has_sent = 1U;
        tx_sequence++;
    }
}
