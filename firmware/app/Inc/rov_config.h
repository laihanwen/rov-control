/**
 * @file    rov_config.h
 * @brief   8-thruster ROV hardware & control configuration constants
 */

#ifndef __ROV_CONFIG_H
#define __ROV_CONFIG_H

/* Thruster count: M1-M4 horizontal, M5-M8 vertical */
#define ROV_THRUSTER_COUNT          8U

/* Motor polarities (10-thruster baseline M1-M8 values: +1=forward, -1=reverse) */
#define ROV_MOTOR_1_POLARITY        ( 1)  /* 左前水平  TIM3_CH1  / PA6  */
#define ROV_MOTOR_2_POLARITY        (-1)  /* 右前水平  TIM3_CH4  / PB1  */
#define ROV_MOTOR_3_POLARITY        (-1)  /* 左后水平  TIM3_CH3  / PB0  */
#define ROV_MOTOR_4_POLARITY        ( 1)  /* 右后水平  TIM2_CH3  / PB10 */
#define ROV_MOTOR_5_POLARITY        ( 1)  /* 左前垂直  TIM12_CH2 / PB15 */
#define ROV_MOTOR_6_POLARITY        (-1)  /* 右前垂直  TIM3_CH2  / PA7  */
#define ROV_MOTOR_7_POLARITY        (-1)  /* 左后垂直  TIM4_CH3  / PB8  */
#define ROV_MOTOR_8_POLARITY        (-1)  /* 右后垂直  TIM12_CH1 / PB14 */

/* Thruster PWM neutral & clamp (1 us/tick on APB1 timers @ 50 Hz) */
#define ROV_PWM_NEUTRAL_US          1488.0f
#define ROV_PWM_MAX_DEV_US          450.0f

/* RC link-loss failsafe timeout (ms since last valid 11-byte frame) */
#define ROV_RC_FAILSAFE_TIMEOUT_MS  500U

/* USART2 companion/control UART baud rate (Orange Pi 5 Max; keep 9600 for RC compatibility,
 * can be raised to 115200U once companion fully owns the link) */
#define ROV_CONTROL_UART_BAUD       9600U

/* USART2 uplink Euler-angle telemetry v1 timing */
#define ROV_TELEMETRY_PERIOD_MS     100U
#define ROV_TELEMETRY_MAX_AGE_MS    200U

/* Control loop timing & sensor safety */
#define ROV_CONTROL_PERIOD_MS       10U
#define ROV_CONTROL_NOMINAL_DT_S    0.01f
#define ROV_CONTROL_MIN_DT_S        0.002f
#define ROV_CONTROL_MAX_DT_S        0.050f
#define ROV_IMU_TIMEOUT_MS          300U
#define ROV_RC_DEADZONE             35U

/* H30 gyroscope TLV (0x20: [0]=gx, [1]=gy, [2]=gz in deg/s) -> body rate mapping.
 * Adjust index/sign here if H30 mounting orientation differs from default ENU. */
#define ROV_IMU_GYRO_PITCH_IDX      0U
#define ROV_IMU_GYRO_PITCH_SIGN     ( 1.0f)
#define ROV_IMU_GYRO_ROLL_IDX       1U
#define ROV_IMU_GYRO_ROLL_SIGN      ( 1.0f)
#define ROV_IMU_GYRO_YAW_IDX        2U
#define ROV_IMU_GYRO_YAW_SIGN       ( 1.0f)

#endif
