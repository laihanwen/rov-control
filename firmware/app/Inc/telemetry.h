/**
 * @file    telemetry.h
 * @brief   USART2 24-byte relative Euler-angle telemetry v1 (STM32 -> Orange Pi 5 Max / Companion)
 */

#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include "imu.h"

#define TELEMETRY_FRAME_SIZE     24U
#define TELEMETRY_MAGIC_0        0xA5U
#define TELEMETRY_MAGIC_1        0x5AU
#define TELEMETRY_VERSION        1U
#define TELEMETRY_TYPE_EULER_REL 1U

uint16_t Telemetry_CRC16(const uint8_t *data, uint16_t len);
void     Telemetry_PackAttitudeFrame(uint8_t out[TELEMETRY_FRAME_SIZE],
                                     uint16_t sequence,
                                     uint32_t sample_ms,
                                     const FLOAT_Angle *angle);
void     Telemetry_Reset(void);
void     Telemetry_Task(void);

#endif
