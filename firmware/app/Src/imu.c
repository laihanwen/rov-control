#include "main.h"
#include "imu.h"
#include "usart.h"
#include <string.h>

// 主要负责读取和解析 H30 陀螺仪

// 全局变量
FLOAT_Angle Angle_Measure;
FLOAT_Angle preangle;
uint8_t imu_data_ready = 0;

// 陀螺仪漂移补偿相关
FLOAT_Angle imu_offset = {0.0f, 0.0f, 0.0f};
uint8_t imu_offset_calibrated = 0;

// 遥测与主循环原子快照元数据
static volatile uint32_t imu_sample_id = 0;
static volatile uint32_t imu_sample_ms = 0;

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

void h30_reset_parser(void)
{
    h30_state = H30_STATE_IDLE;
    h30_rx_index = 0;
    h30_expected_len = 0;
}

void h30_configure(void)
{
    // 1. 查询当前输出内容
    uint8_t query_output_cmd[] = {0x59, 0x53, 0x04, 0x00, 0x00, 0x3B, 0x6E};
    HAL_UART_Transmit(&huart1, query_output_cmd, sizeof(query_output_cmd), 100);
    HAL_Delay(50);

    // 2. 配置输出内容：启用欧拉角(0x40)等必要数据
    uint8_t output_cmd[] = {0x59, 0x53, 0x04, 0x02, 0x00, 0x00, 0x08, 0x00, 0x00};
    uint8_t check_data[] = {0x04, 0x02, 0x00, 0x00, 0x08};
    h30_checksum_t checksum = h30_calculate_checksum(check_data, sizeof(check_data));
    output_cmd[7] = checksum.ck1;
    output_cmd[8] = checksum.ck2;

    HAL_UART_Transmit(&huart1, output_cmd, sizeof(output_cmd), 100);
    HAL_Delay(50);

    // 3. 配置波特率 460800
    uint8_t baud_cmd[] = {0x59, 0x53, 0x02, 0x04, 0x00, 0x04, 0x10, 0x2A};
    HAL_UART_Transmit(&huart1, baud_cmd, sizeof(baud_cmd), 100);
    HAL_Delay(100);

    // 4. 配置输出频率 100Hz
    uint8_t freq_cmd[] = {0x59, 0x53, 0x03, 0x0A, 0x00, 0x08, 0x15, 0x32};
    HAL_UART_Transmit(&huart1, freq_cmd, sizeof(freq_cmd), 100);
    HAL_Delay(50);

    // 5. 配置为 VRU 模式
    uint8_t mode_cmd[] = {0x59, 0x53, 0x4D, 0x12, 0x00, 0x02, 0x02, 0x63, 0xCF};
    HAL_UART_Transmit(&huart1, mode_cmd, sizeof(mode_cmd), 100);
    HAL_Delay(50);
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

        if (data_id == 0x40U && data_len >= 12U) {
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
            break;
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
    __set_PRIMASK(primask);
}
