#include "main.h"
#include "imu.h"
#include "usart.h"
#include "rov_config.h"
#include <string.h>

// 主要负责读取和解析 H30 陀螺仪（欧拉角 TLV 0x40 + 三轴角速度 TLV 0x20）

// 全局变量
FLOAT_Angle Angle_Measure;
FLOAT_Angle preangle;
FLOAT_Gyro  Gyro_Measure = {0};
uint8_t imu_data_ready = 0;

// 陀螺仪漂移补偿相关
FLOAT_Angle imu_offset = {0.0f, 0.0f, 0.0f};
uint8_t imu_offset_calibrated = 0;

// 遥测与主循环原子快照元数据
static volatile uint32_t imu_sample_id = 0;
static volatile uint32_t imu_sample_ms = 0;
static volatile uint32_t imu_gyro_sample_ms = 0;
static volatile uint8_t  imu_gyro_valid = 0;

// 最大帧长度 + 安全余量
#define H30_MAX_FRAME_LEN 270

// H30接收状态机
static enum {
    H30_STATE_IDLE,
    H30_STATE_HEADER1,
    H30_STATE_HEADER2,
    H30_STATE_RECEIVING
} h30_state = H30_STATE_IDLE;

static uint8_t h30_rx_buffer[H30_MAX_FRAME_LEN];
static uint16_t h30_rx_index = 0;
static uint16_t h30_expected_len = 0;

typedef struct {
    uint8_t ck1;
    uint8_t ck2;
} h30_checksum_t;

static h30_checksum_t h30_calculate_checksum(const uint8_t *data, uint16_t len)
{
    h30_checksum_t checksum = {0, 0};
    for (uint16_t i = 0; i < len; i++) {
        checksum.ck1 = (uint8_t)(checksum.ck1 + data[i]);
        checksum.ck2 = (uint8_t)(checksum.ck2 + checksum.ck1);
    }
    return checksum;
}

static int32_t h30_read_i32_le(const uint8_t *p)
{
    uint32_t raw = ((uint32_t)p[3] << 24)
                 | ((uint32_t)p[2] << 16)
                 | ((uint32_t)p[1] << 8)
                 |  (uint32_t)p[0];
    return (int32_t)raw;
}

static void h30_send_cmd(uint8_t *frame, uint16_t len, uint32_t delay_ms)
{
    if (len < 6U) return;
    h30_checksum_t ck = h30_calculate_checksum(&frame[2], (uint16_t)(len - 4U));
    frame[len - 2U] = ck.ck1;
    frame[len - 1U] = ck.ck2;
    HAL_UART_Transmit(&huart1, frame, len, 100);
    if (delay_ms > 0U)
        HAL_Delay(delay_ms);
}

void h30_reset_parser(void)
{
    h30_state = H30_STATE_IDLE;
    h30_rx_index = 0;
    h30_expected_len = 0;
}

void h30_configure(void)
{
    // 所有命令统一由 h30_send_cmd() 动态计算 Fletcher (ck1, ck2) 校验和
    // 1. 查询当前输出内容
    uint8_t query_output_cmd[] = {0x59, 0x53, 0x04, 0x00, 0x00, 0x00, 0x00};
    h30_send_cmd(query_output_cmd, sizeof(query_output_cmd), 50U);

    // 2. 配置输出内容（保持既有位图并动态校验）
    uint8_t output_cmd[] = {0x59, 0x53, 0x04, 0x02, 0x00, 0x00, 0x08, 0x00, 0x00};
    h30_send_cmd(output_cmd, sizeof(output_cmd), 50U);

    // 3. 配置波特率 460800
    uint8_t baud_cmd[] = {0x59, 0x53, 0x02, 0x04, 0x00, 0x04, 0x00, 0x00};
    h30_send_cmd(baud_cmd, sizeof(baud_cmd), 100U);

    // 4. 配置输出频率 100Hz
    uint8_t freq_cmd[] = {0x59, 0x53, 0x03, 0x0A, 0x00, 0x08, 0x00, 0x00};
    h30_send_cmd(freq_cmd, sizeof(freq_cmd), 50U);

    // 5. 配置为 VRU 模式
    uint8_t mode_cmd[] = {0x59, 0x53, 0x4D, 0x12, 0x00, 0x02, 0x02, 0x00, 0x00};
    h30_send_cmd(mode_cmd, sizeof(mode_cmd), 50U);
}

void h30_parse_data(uint8_t *data, uint16_t len)
{
    if (len < 7U) return;
    if (data[0] != 0x59U || data[1] != 0x53U) return;

    uint8_t payload_len = data[4];
    uint16_t total_len = (uint16_t)payload_len + 7U;
    if (len < total_len) return;

    uint16_t check_len = (uint16_t)(2U + 1U + payload_len);
    h30_checksum_t checksum = h30_calculate_checksum(&data[2], check_len);
    if (checksum.ck1 != data[total_len - 2U] || checksum.ck2 != data[total_len - 1U])
        return;

    const uint8_t *payload_ptr = &data[5];
    uint16_t pos = 0;

    while (pos < payload_len) {
        if ((uint16_t)(pos + 2U) > payload_len) break;

        uint8_t data_id = payload_ptr[pos];
        uint8_t data_len = payload_ptr[pos + 1U];

        if ((uint16_t)(pos + 2U + data_len) > payload_len) break;

        const uint8_t *packet_data = payload_ptr + pos + 2U;

        if (data_id == 0x20U && data_len >= 12U) {
            float raw_g[3];
            raw_g[0] = (float)h30_read_i32_le(&packet_data[0]) * 0.000001f;
            raw_g[1] = (float)h30_read_i32_le(&packet_data[4]) * 0.000001f;
            raw_g[2] = (float)h30_read_i32_le(&packet_data[8]) * 0.000001f;

            Gyro_Measure.gx = raw_g[0];
            Gyro_Measure.gy = raw_g[1];
            Gyro_Measure.gz = raw_g[2];
            Gyro_Measure.pit_dps = ROV_IMU_GYRO_PITCH_SIGN * raw_g[ROV_IMU_GYRO_PITCH_IDX];
            Gyro_Measure.rol_dps = ROV_IMU_GYRO_ROLL_SIGN  * raw_g[ROV_IMU_GYRO_ROLL_IDX];
            Gyro_Measure.yaw_dps = ROV_IMU_GYRO_YAW_SIGN   * raw_g[ROV_IMU_GYRO_YAW_IDX];

            imu_gyro_sample_ms = HAL_GetTick();
            imu_gyro_valid = 1U;
        } else if (data_id == 0x40U && data_len >= 12U) {
            int32_t pitch_raw = h30_read_i32_le(&packet_data[0]);
            int32_t roll_raw  = h30_read_i32_le(&packet_data[4]);
            int32_t yaw_raw   = h30_read_i32_le(&packet_data[8]);

            preangle = Angle_Measure;

            float pitch_raw_deg = (float)pitch_raw * 0.000001f;
            float roll_raw_deg  = (float)roll_raw  * 0.000001f;
            float yaw_raw_deg   = (float)yaw_raw   * 0.000001f;

            if (!imu_offset_calibrated) {
                imu_offset.pit = pitch_raw_deg;
                imu_offset.rol = roll_raw_deg;
                imu_offset.yaw = yaw_raw_deg;
                imu_offset_calibrated = 1U;
            }

            Angle_Measure.pit = pitch_raw_deg - imu_offset.pit;
            Angle_Measure.yaw = yaw_raw_deg   - imu_offset.yaw;
            Angle_Measure.rol = roll_raw_deg  - imu_offset.rol;

            if (Angle_Measure.rol >= 180.0f && Angle_Measure.rol <= 360.0f)
                Angle_Measure.rol -= 360.0f;
            else if (Angle_Measure.rol <= -180.0f && Angle_Measure.rol >= -360.0f)
                Angle_Measure.rol += 360.0f;

            imu_sample_ms = HAL_GetTick();
            imu_sample_id++;
            imu_data_ready = 1U;
        }

        pos = (uint16_t)(pos + 2U + data_len);
    }
}

uint8_t h30_data_callback(uint8_t byte)
{
    switch (h30_state) {
        case H30_STATE_IDLE:
            if (byte == 0x59U) {
                h30_state = H30_STATE_HEADER1;
                h30_rx_index = 0;
                h30_rx_buffer[h30_rx_index++] = byte;
            }
            break;

        case H30_STATE_HEADER1:
            if (byte == 0x53U) {
                h30_state = H30_STATE_HEADER2;
                h30_rx_buffer[h30_rx_index++] = byte;
            } else if (byte == 0x59U) {
                h30_rx_index = 0;
                h30_rx_buffer[h30_rx_index++] = byte;
            } else {
                h30_state = H30_STATE_IDLE;
            }
            break;

        case H30_STATE_HEADER2:
            h30_rx_buffer[h30_rx_index++] = byte;
            if (h30_rx_index == 5U) {
                const h30_header_t *header = (const h30_header_t *)h30_rx_buffer;
                h30_expected_len = (uint16_t)header->len + 7U;
                h30_state = H30_STATE_RECEIVING;
            }
            break;

        case H30_STATE_RECEIVING:
            h30_rx_buffer[h30_rx_index++] = byte;
            if (h30_rx_index >= h30_expected_len) {
                h30_parse_data(h30_rx_buffer, h30_rx_index);
                h30_reset_parser();
            } else if (h30_rx_index >= H30_MAX_FRAME_LEN) {
                h30_reset_parser();
            }
            break;
    }

    return imu_data_ready;
}

void IMU_GetSnapshot(FLOAT_Angle *angle, uint32_t *sample_id,
                     uint32_t *sample_ms, uint8_t *calibrated)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (angle != NULL)      *angle      = Angle_Measure;
    if (sample_id != NULL)  *sample_id  = imu_sample_id;
    if (sample_ms != NULL)  *sample_ms  = imu_sample_ms;
    if (calibrated != NULL) *calibrated = imu_offset_calibrated;
    __set_PRIMASK(primask);
}

void IMU_GetGyroSnapshot(FLOAT_Gyro *gyro, uint32_t *sample_ms, uint8_t *valid)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (gyro != NULL)      *gyro      = Gyro_Measure;
    if (sample_ms != NULL) *sample_ms = imu_gyro_sample_ms;
    if (valid != NULL)     *valid     = imu_gyro_valid;
    __set_PRIMASK(primask);
}

void imu_reset_offset(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    imu_offset_calibrated = 0;
    imu_offset.pit = 0.0f;
    imu_offset.rol = 0.0f;
    imu_offset.yaw = 0.0f;
    imu_sample_id = 0;
    imu_sample_ms = 0;
    memset(&Gyro_Measure, 0, sizeof(Gyro_Measure));
    imu_gyro_valid = 0;
    imu_gyro_sample_ms = 0;
    __set_PRIMASK(primask);
}
