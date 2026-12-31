/**
 * @file    RC.c
 * @brief   遥控器数据解析与转换
 */

#include "RC.h"
#include "usart.h"
#include "gpio.h"

// 当前帧/上一帧遥控按键值，用于边缘检测
volatile uint8_t MyRCKey[MyRcLength];
volatile uint8_t LastMyRCKey[MyRcLength];

// 遥控器原始帧数据 (11字节)
uint8_t RcData[RC_FRAME_LENGTH];

static uint8_t rc_rx_frame[RC_FRAME_LENGTH];
static uint8_t rc_rx_count = 0;
static uint32_t rc_frame_start_ms = 0;
static uint8_t yaw_candidate = 0;
static uint8_t yaw_confirm_count = 0;
static uint8_t yaw_have_frame = 0;
static uint32_t yaw_last_frame_ms = 0;
static volatile uint8_t rc_has_valid_frame = 0;
static volatile uint32_t rc_last_valid_ms = 0;

// 丢帧、超时或串口错误只打断候选确认，不改变已经确认的YAW状态。
static void RC_ResetYawConfirmation(void)
{
    yaw_confirm_count = 0;
    yaw_have_frame = 0;
}

void RC_ResetReceiver(void)
{
    rc_rx_count = 0;
    rc_frame_start_ms = 0;
    RC_ResetYawConfirmation();
}

void RC_ResetLinkState(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    rc_has_valid_frame = 0;
    rc_last_valid_ms = 0;
    __set_PRIMASK(primask);
}

uint8_t RC_IsLinkAlive(uint32_t now_ms)
{
    uint8_t has_valid;
    uint32_t last_ms;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    has_valid = rc_has_valid_frame;
    last_ms = rc_last_valid_ms;
    __set_PRIMASK(primask);

    if (!has_valid)
        return 0U;
    /* 若快照采样后恰有新帧到达导致 last_ms 略大于 now_ms，视为链路存活 */
    if ((int32_t)(now_ms - last_ms) < 0)
        return 1U;
    return ((uint32_t)(now_ms - last_ms) < ROV_RC_FAILSAFE_TIMEOUT_MS) ? 1U : 0U;
}

static void RC_UpdateYawSwitch(uint8_t raw, uint32_t now_ms)
{
    uint8_t requested = (raw != 0U) ? 1U : 0U;
    if (yaw_have_frame &&
        (uint32_t)(now_ms - yaw_last_frame_ms) > RC_YAW_CONFIRM_MAX_GAP_MS)
        yaw_confirm_count = 0;
    yaw_last_frame_ms = now_ms;
    yaw_have_frame = 1;

    if (requested == MyRCKey[YAW_PID_SWITCH])
    {
        yaw_confirm_count = 0;
    }
    else
    {
        if (yaw_confirm_count == 0U || requested != yaw_candidate)
        {
            yaw_candidate = requested;
            yaw_confirm_count = 1U;
        }
        else
            yaw_confirm_count++;

        if (yaw_confirm_count >= RC_YAW_CONFIRM_FRAMES)
        {
            MyRCKey[YAW_PID_SWITCH] = requested;
            yaw_confirm_count = 0;
        }
    }
}

// USART2逐字节调用。数据区允许出现0xA5，不能见到它就重置帧。
void RC_ReceiveByte(uint8_t byte)
{
    uint32_t now_ms = HAL_GetTick();
    if (rc_rx_count != 0U &&
        (uint32_t)(now_ms - rc_frame_start_ms) >= RC_FRAME_TIMEOUT_MS)
        RC_ResetReceiver();

    if (rc_rx_count == 0U)
    {
        if (byte != RcKey)
        {
            RC_ResetYawConfirmation();
            return;
        }
        rc_frame_start_ms = now_ms;
    }

    rc_rx_frame[rc_rx_count++] = byte;
    if (rc_rx_count == RC_FRAME_LENGTH)
    {
        for (uint8_t i = 0; i < RC_FRAME_LENGTH; i++)
            RcData[i] = rc_rx_frame[i];
        rc_rx_count = 0;
        RC_Translate(RcData);
    }
}

// 主循环只短暂屏蔽中断来复制15字节，后续整轮使用同一份遥控状态。
void RC_GetSnapshot(uint8_t *keys)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint8_t i = 0; i < MyRcLength; i++)
        keys[i] = MyRCKey[i];
    __set_PRIMASK(primask);
}

// SE开关的累积偏移量（用于舵机相对控制）
uint8_t RC_SI_In = 0, RC_SI_Out = 0;

/**
 * @brief   遥控器数据解析：原始帧 → 标准按键值
 * @note    RcData[1~4] 中值=127，偏转时>127或<127
 *          解析后每轴占用 [odd, even] 两个通道，odd为正方向，even为负方向
 *          RcData[5]=SA, [6]=SC, [7]=SB, [8]=SD/PITCH使能, [9]=YAW PID开关
 *          RcData[10]=SI/PITCH累加按键（1=按住，0=松开）
 */
void RC_Translate(uint8_t *raw_frame)
{
    uint32_t now_ms;
    if (raw_frame == NULL || raw_frame[0] != RcKey)
    {
        RC_ResetYawConfirmation();
        return;
    }

    now_ms = HAL_GetTick();
    rc_last_valid_ms = now_ms;
    rc_has_valid_frame = 1U;

    for (int i = 1; i < MyRcLength; i++)
    {
        LastMyRCKey[i] = MyRCKey[i];
    }

    // 摇杆通道1：RC[1] 对应 yaw/左右旋
    if (raw_frame[1] > 127) { MyRCKey[2] = 0; MyRCKey[1] = RC_Matching(Rc2MyRcKey(raw_frame[1])); }
    if (raw_frame[1] <= 127) { MyRCKey[1] = 0; MyRCKey[2] = RC_Matching(Rc2MyRcKey(raw_frame[1])); }

    // 摇杆通道2：RC[3] 对应 前进/后退
    if (raw_frame[2] > 127) { MyRCKey[4] = 0; MyRCKey[3] = RC_Matching(Rc2MyRcKey(raw_frame[2])); }
    if (raw_frame[2] <= 127) { MyRCKey[3] = 0; MyRCKey[4] = RC_Matching(Rc2MyRcKey(raw_frame[2])); }

    // 摇杆通道3：RC[5] 对应 上升/下降
    if (raw_frame[3] > 127) { MyRCKey[6] = 0; MyRCKey[5] = RC_Matching(Rc2MyRcKey(raw_frame[3])); }
    if (raw_frame[3] <= 127) { MyRCKey[6] = RC_Matching(Rc2MyRcKey(raw_frame[3])); MyRCKey[5] = 0; }

    // 摇杆通道4：RC[7] 对应 左右平移
    if (raw_frame[4] > 127) { MyRCKey[8] = 0; MyRCKey[7] = RC_Matching(Rc2MyRcKey(raw_frame[4])); }
    if (raw_frame[4] <= 127) { MyRCKey[7] = 0; MyRCKey[8] = RC_Matching(Rc2MyRcKey(raw_frame[4])); }

    // 按键通道
    MyRCKey[9]  = raw_frame[5];   // 舵机角度 (SA)
    MyRCKey[10] = raw_frame[6];   // 速度档位 (SC: 0=慢, 1=中, 2=快)
    MyRCKey[11] = raw_frame[7];   // 舵机档位 (SB)
    MyRCKey[SD] = raw_frame[8];   // SD/PITCH使能；关闭后目标平滑回零
    RC_UpdateYawSwitch(raw_frame[9], now_ms); // 连续3帧确认后才切换YAW
    MyRCKey[SI] = (raw_frame[10] == 1U) ? 1U : 0U; // SI按住累加PITCH目标

    raw_frame[0] = 0;  // 帧头清零，防止重复解析
}

/**
 * @brief   检测SE开关是否刚刚拨入
 */
uint8_t RC_WhetherSE_IN_JustNow(void)
{
    if (MyRCKey[13] == 1 && LastMyRCKey[13] == 0)
        return FirstTime;
    return NotFirstTime;
}

/**
 * @brief   检测SE开关是否刚刚拨出
 */
uint8_t RC_WhetherSE_OUT_JustNow(void)
{
    if (MyRCKey[13] == 0 && LastMyRCKey[13] == 1)
        return FirstTime;
    return NotFirstTime;
}

/**
 * @brief   遥控器原始值(0~255)转换为标准化按键值(0~255)
 * @note    中值127对应0，左右满偏对应±255
 */
uint8_t Rc2MyRcKey(uint8_t RcNum)
{
    if (RcNum == 127) return 0;
    if (RcNum > 127)  return (uint8_t)((float)(RcNum - 127) / 128.0f * 255.0f);
    if (RcNum < 127)  return (uint8_t)((float)(127 - RcNum) / 127.0f * 255.0f);
    return 0;
}

/**
 * @brief   摇杆死区处理：死区内归零，超出后连续线性重映射至 [1, 255]
 */
uint8_t RC_Matching(uint8_t X)
{
    if (X <= ROV_RC_DEADZONE)
        return 0U;
    return (uint8_t)(((uint16_t)(X - ROV_RC_DEADZONE) * 255U) / (255U - ROV_RC_DEADZONE));
}
