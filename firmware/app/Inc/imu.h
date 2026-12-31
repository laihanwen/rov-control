#ifndef _IMU229_H
#define _IMU229_H

#include "main.h"

typedef struct {
    float pit;  // 俯仰角（对应H30的pitch，单位：度）
    float rol;  // 横滚角（对应H30的roll，单位：度）
    float yaw;  // 偏航角（对应H30的yaw，单位：度）
} FLOAT_Angle;

typedef struct {
    float gx;       // H30 原始 X 轴角速度 (deg/s)
    float gy;       // H30 原始 Y 轴角速度 (deg/s)
    float gz;       // H30 原始 Z 轴角速度 (deg/s)
    float pit_dps;  // 映射后的俯仰角速度 (deg/s)
    float rol_dps;  // 映射后的横滚角速度 (deg/s)
    float yaw_dps;  // 映射后的偏航角速度 (deg/s)
} FLOAT_Gyro;

#pragma pack(push, 1)
typedef struct {
    uint8_t header1;
    uint8_t header2;
    uint16_t frame_id;
    uint8_t len;
} h30_header_t;

typedef struct {
    uint8_t data_id;
    uint8_t data_len;
    uint8_t data[];
} h30_payload_t;
#pragma pack(pop)

// 全局变量
extern FLOAT_Angle Angle_Measure;
extern FLOAT_Gyro  Gyro_Measure;
extern uint8_t imu_data_ready;

// 陀螺仪相对零点校准
extern FLOAT_Angle imu_offset;
extern uint8_t imu_offset_calibrated;
void imu_reset_offset(void);

// 函数声明
void h30_configure(void);
void h30_reset_parser(void);
uint8_t h30_data_callback(uint8_t byte);
void h30_parse_data(uint8_t *data, uint16_t len);
void IMU_GetSnapshot(FLOAT_Angle *angle, uint32_t *sample_id,
                     uint32_t *sample_ms, uint8_t *calibrated);
void IMU_GetGyroSnapshot(FLOAT_Gyro *gyro, uint32_t *sample_ms, uint8_t *valid);

#endif
