
#define CHECK(c) do { if (!(c)) { \
    printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); \
} } while (0)
#define NEAR(a, b) CHECK(fabsf((a) - (b)) < 0.002f)

static const uint8_t forward_frame[11] = {0xA5,127,255,127,127,127,0,0,0,1,0};

static void reset(void)
{
    int i;
    fake_tick = fake_primask = 0;
    after_irq_restore = NULL;
    abort_count = clear_count = 0;
    usart1_abort_count = usart1_clear_count = h30_parser_reset_count = 0;
    armed_usart1 = NULL;
    for (i = 0; i < MyRcLength; ++i) MyRCKey[i] = LastMyRCKey[i] = 0;
    memset(&Angle_Measure, 0, sizeof Angle_Measure);
    yaw_target = 0;
    last_yaw_pid_state = 0;
    Mate_Init();
    USART2_Receive_IT_Init();
}

static void rx_byte(uint8_t byte)
{
    uint8_t *destination = armed_usart2;
    CHECK(destination != NULL);
    armed_usart2 = NULL;
    *destination = byte;
    fake_tick++;
    HAL_UART_RxCpltCallback(&huart2);
}

static void rx_frame(const uint8_t *frame)
{
    int i;
    for (i = 0; i < 11; ++i) rx_byte(frame[i]);
}

static void yaw_frames(uint8_t raw, int count)
{
    uint8_t frame[11];
    memcpy(frame, forward_frame, sizeof frame);
    frame[9] = raw;
    while (count--) rx_frame(frame);
}

/* A UART interrupt arrives immediately after the main loop copies its input. */
static void finish_off_frame(void) { rx_byte(0); }

int main(void)
{
    uint8_t frame[11], keys[MyRcLength];
    int i, aborted;
    uint32_t start;

    reset();
    yaw_frames(1, 1);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0 && MyRCKey[3] == 255);
    yaw_frames(255, 1);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0);
    yaw_frames(2, 1);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 1);
    Mate_Task();
    Angle_Measure.yaw = 12.0f;
    for (i = 0; i < 20; ++i) {
        yaw_frames(0, 2);
        Mate_Task();
        CHECK(MyRCKey[YAW_PID_SWITCH] == 1 && yaw_xishu == 1.0f);
        NEAR(yaw_target, 0.0f);
        yaw_frames(165, 1);
    }
    yaw_frames(0, 3);
    Mate_Task();
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0 && yaw_xishu == 0.0f);
    yaw_frames(255, 3);
    Mate_Task();
    NEAR(yaw_target, 12.0f);
    Angle_Measure.yaw = 14.0f;
    yaw_frames(1, 5);
    Mate_Task();
    NEAR(yaw_target, 12.0f);
    puts("PASS nonzero compatibility, 3-frame transitions, short glitches, heading lock");

    reset();
    yaw_frames(1, 3);
    Mate_Task();
    Angle_Measure.yaw = 10.0f;
    for (i = 0; i < 11; ++i) if (i != 8) rx_byte(forward_frame[i]);
    rx_byte(RcKey); /* Next header completes one misaligned, apparent OFF frame. */
    CHECK(MyRCKey[YAW_PID_SWITCH] == 1);
    Mate_Task();
    NEAR(yaw_target, 0.0f);
    for (i = 1; i < 11; ++i) rx_byte(forward_frame[i]);
    yaw_frames(1, 3);
    Angle_Measure.yaw = 12.0f;
    Mate_Task();
    CHECK(yaw_xishu == 1.0f);
    NEAR(yaw_target, 0.0f);
    puts("PASS reproduced lost-byte sequence no longer disables/relocks YAW");

    reset();
    CHECK(htim8.started[TIM_CHANNEL_1] && htim8.started[TIM_CHANNEL_2]);
    CHECK(!htim8.started[TIM_CHANNEL_3]);
    CHECK(htim8.ccr[TIM_CHANNEL_1] == 4000U);
    CHECK(htim8.ccr[TIM_CHANNEL_2] == 3000U);
    memcpy(frame, forward_frame, sizeof frame);
    for (i = 1; i < 11; ++i) {
        uint8_t saved = frame[i];
        frame[i] = RcKey;
        rx_frame(frame);
        frame[i] = saved;
    }
    frame[5] = 225; frame[6] = 2; frame[7] = 1; frame[8] = 1; frame[10] = 1;
    rx_frame(frame);
    RC_GetSnapshot(keys);
    CHECK(keys[SA] == 225 && keys[SC] == 2 && keys[SB] == 1);
    CHECK(keys[SD] == 1 && keys[SI] == 1 && keys[3] == 255);
    htim8.ccr[TIM_CHANNEL_3] = 1234U; /* Old PC8 channel must stay untouched. */
    htim8.ccr[TIM_CHANNEL_2] = 3000U;
    RCServo_Calc(keys);
    CHECK(htim8.ccr[TIM_CHANNEL_1] == 5000U);
    CHECK(htim8.ccr[TIM_CHANNEL_2] == 3000U);
    keys[SA] = 0;
    RCServo_Calc(keys);
    CHECK(htim8.ccr[TIM_CHANNEL_1] == 1000U);
    keys[SA] = 255;
    RCServo_Calc(keys);
    CHECK(htim8.ccr[TIM_CHANNEL_1] == 5000U);
    keys[SB] = 0;
    RCServo_Calc(keys);
    CHECK(htim8.ccr[TIM_CHANNEL_1] == 5000U);
    CHECK(htim8.ccr[TIM_CHANNEL_2] == 4000U);
    keys[SB] = 2;
    RCServo_Calc(keys);
    CHECK(htim8.ccr[TIM_CHANNEL_1] == 4000U);
    CHECK(htim8.ccr[TIM_CHANNEL_2] == 3667U);
    CHECK(htim8.ccr[TIM_CHANNEL_3] == 1234U);
    puts("PASS payload/mapping, main-servo CH1 startup/range/hold/preset, SG90, old CH3 unused");

    for (i = 0; i < 2; ++i) {
        reset();
        if (i) fake_tick = UINT32_MAX - 30U;
        yaw_frames(1, 2);
        rx_byte(RcKey);
        start = fake_tick;
        rx_byte(127);
        fake_tick = start + RC_FRAME_TIMEOUT_MS - 1U;
        yaw_frames(1, 1); /* Next header is accepted exactly at the timeout. */
        CHECK(MyRCKey[YAW_PID_SWITCH] == 0 && MyRCKey[3] == 255);
        yaw_frames(1, 1);
        CHECK(MyRCKey[YAW_PID_SWITCH] == 0);
        yaw_frames(1, 1);
        CHECK(MyRCKey[YAW_PID_SWITCH] == 1);
    }
    puts("PASS partial-frame expiry, next-header recovery, tick rollover");

    reset();
    fake_tick = UINT32_MAX - 30U;
    yaw_frames(1, 2);
    fake_tick += RC_YAW_CONFIRM_MAX_GAP_MS;
    yaw_frames(1, 1);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0);
    yaw_frames(1, 2);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 1);
    yaw_frames(0, 2);
    rx_byte(0x42); /* Noise between frames breaks a pending transition. */
    yaw_frames(0, 2);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 1);
    memcpy(frame, forward_frame, sizeof frame);
    frame[0] = 0;
    RC_Translate(frame);
    RC_Translate(NULL);
    yaw_frames(0, 2);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 1);
    yaw_frames(0, 1);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0);
    puts("PASS long gaps, noise and invalid input break consecutive confirmation");

    reset();
    yaw_frames(1, 2);
    for (i = 0; i < 10; ++i) rx_byte(forward_frame[i]);
    huart2.ErrorCode = HAL_UART_ERROR_ORE;
    rx_byte(forward_frame[10]); /* HAL can deliver RxCplt before ErrorCallback. */
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0 && armed_usart2 == NULL);
    HAL_UART_ErrorCallback(&huart2);
    CHECK(abort_count == 1 && clear_count == 1 && armed_usart2 != NULL);
    yaw_frames(1, 2);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0);
    yaw_frames(1, 1);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 1);
    yaw_frames(0, 2);
    huart2.ErrorCode = HAL_UART_ERROR_ORE;
    HAL_UART_ErrorCallback(&huart2); /* Error with no completed byte. */
    yaw_frames(0, 2);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 1);
    aborted = abort_count;
    huart1.ErrorCode = HAL_UART_ERROR_ORE;
    HAL_UART_ErrorCallback(&huart1);
    CHECK(abort_count == aborted);
    CHECK(usart1_abort_count == 1 && usart1_clear_count == 1);
    CHECK(h30_parser_reset_count == 1 && armed_usart1 != NULL);
    yaw_frames(0, 1);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0);
    puts("PASS UART1 and UART2 errors recover cleanly without cross-talk");

    reset();
    for (i = 0; i < MyRcLength; ++i) MyRCKey[i] = (uint8_t)i;
    fake_primask = 1;
    RC_GetSnapshot(keys);
    CHECK(fake_primask == 1);
    for (i = 0; i < MyRcLength; ++i) CHECK(keys[i] == i);
    reset();
    yaw_frames(1, 3);
    Mate_Task();
    yaw_frames(0, 2);
    memcpy(frame, forward_frame, sizeof frame);
    frame[1] = 255; frame[9] = 0;
    for (i = 0; i < 10; ++i) rx_byte(frame[i]);
    after_irq_restore = finish_off_frame;
    Mate_Task();
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0 && MyRCKey[1] == 255);
    CHECK(fake_primask == 0 && yaw_xishu == 1.0f);
    NEAR(yaw_target, 0.0f);
    Mate_Task();
    CHECK(yaw_xishu == 0.0f);
    NEAR(yaw_target, 0.0f);
    puts("PASS complete input snapshot, interrupt-state restoration, consistent task cycle");
    puts("All YAW receiver regression cases passed.");
    return 0;
}
