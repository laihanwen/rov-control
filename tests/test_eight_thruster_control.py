"""Host unit tests for the 8-thruster refactor, mixing fixes, failsafe, anti-saturation, and IMU wrap."""

import argparse
from pathlib import Path
from firmware_host import RC_STUBS, code, control_source, run_c

TESTS_C = r'''
#define CHECK(c) do { if (!(c)) { \
    printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); \
} } while (0)
#define NEAR(a, b, tol) CHECK(fabsf((a) - (b)) < (tol))

static const uint8_t neutral_frame[11] = {0xA5, 127, 127, 127, 127, 127, 0, 0, 0, 0, 0};

static void send_frame(const uint8_t *frame)
{
    uint8_t copy[11];
    memcpy(copy, frame, sizeof(copy));
    RC_Translate(copy);
}

static void reset_all(void)
{
    fake_tick = fake_primask = 0;
    memset(&Angle_Measure, 0, sizeof(Angle_Measure));
    memset(&htim2, 0, sizeof(htim2));
    memset(&htim3, 0, sizeof(htim3));
    memset(&htim4, 0, sizeof(htim4));
    memset(&htim8, 0, sizeof(htim8));
    memset(&htim12, 0, sizeof(htim12));
    for (int i = 0; i < MyRcLength; ++i) MyRCKey[i] = LastMyRCKey[i] = 0;
    yaw_target = 0.0f;
    last_yaw_pid_state = 0;
    Mate_Init();
}

int main(void)
{
    uint8_t keys[MyRcLength];
    uint8_t frame[11];

    /* 1. Only 8 thruster channels + 2 servo channels are started; TIM2 CH1/CH2 untouched. */
    reset_all();
    CHECK(htim3.started[TIM_CHANNEL_1] && htim3.started[TIM_CHANNEL_2] &&
          htim3.started[TIM_CHANNEL_3] && htim3.started[TIM_CHANNEL_4]);
    CHECK(htim2.started[TIM_CHANNEL_3]);
    CHECK(!htim2.started[TIM_CHANNEL_1] && !htim2.started[TIM_CHANNEL_2] && !htim2.started[TIM_CHANNEL_4]);
    CHECK(htim4.started[TIM_CHANNEL_3]);
    CHECK(htim12.started[TIM_CHANNEL_1] && htim12.started[TIM_CHANNEL_2]);
    CHECK(htim8.started[TIM_CHANNEL_1] && htim8.started[TIM_CHANNEL_2]);
    puts("PASS 8-thruster + 2-servo PWM channel init");

    /* 2. Gear mapping: SC=0 slow(200), SC=1 mid(300), SC=2 fast(450), invalid->slow. */
    memset(keys, 0, sizeof(keys));
    keys[3] = 255; /* full forward */
    keys[SC] = 0;
    RCPower_Calc(&RCPower, keys);
    NEAR(RCStep, 200.0f / 255.0f, 1e-5f);
    NEAR(RCPower.MotorPow_1, 160.0f, 0.01f);
    keys[SC] = 1;
    RCPower_Calc(&RCPower, keys);
    NEAR(RCStep, 300.0f / 255.0f, 1e-5f);
    NEAR(RCPower.MotorPow_1, 300.0f, 0.01f);
    keys[SC] = 2;
    RCPower_Calc(&RCPower, keys);
    NEAR(RCStep, 450.0f / 255.0f, 1e-5f);
    NEAR(RCPower.MotorPow_1, 450.0f, 0.01f);
    keys[SC] = 9; /* unknown falls back safely to slow */
    RCPower_Calc(&RCPower, keys);
    NEAR(RCStep, 200.0f / 255.0f, 1e-5f);
    NEAR(RCPower.MotorPow_1, 160.0f, 0.01f);
    puts("PASS SC gear mapping (0=slow, 1=mid, 2=fast, invalid=slow)");

    /* 3. Symmetric sway (double-negation fixed): command_left_right > 0 -> M1<0, M2>0, M3<0, M4>0. */
    memset(keys, 0, sizeof(keys));
    keys[8] = 255; /* RC[8] - RC[7] > 0 */
    keys[SC] = 1;  /* mid: matrix sway col = [-1, +1, -1, +1] */
    RCPower_Calc(&RCPower, keys);
    NEAR(RCPower.MotorPow_1, -300.0f, 0.01f);
    NEAR(RCPower.MotorPow_2,  300.0f, 0.01f);
    NEAR(RCPower.MotorPow_3, -300.0f, 0.01f);
    NEAR(RCPower.MotorPow_4,  300.0f, 0.01f);
    puts("PASS symmetric horizontal sway mixing");

    /* 4. Heave & Yaw mixing + polarity check. */
    memset(keys, 0, sizeof(keys));
    keys[5] = 255; /* up */
    keys[SC] = 1;
    RCPower_Calc(&RCPower, keys);
    NEAR(RCPower.MotorPow_5, -300.0f, 0.01f);
    NEAR(RCPower.MotorPow_6, -300.0f, 0.01f);
    NEAR(RCPower.MotorPow_7, -300.0f, 0.01f);
    NEAR(RCPower.MotorPow_8, -300.0f, 0.01f);
    memset(keys, 0, sizeof(keys));
    keys[1] = 255; /* yaw */
    keys[SC] = 1;
    RCPower_Calc(&RCPower, keys);
    NEAR(RCPower.MotorPow_1,  180.0f, 0.01f);
    NEAR(RCPower.MotorPow_2, -180.0f, 0.01f);
    NEAR(RCPower.MotorPow_3, -180.0f, 0.01f);
    NEAR(RCPower.MotorPow_4,  180.0f, 0.01f);
    puts("PASS heave and yaw mixing");

    /* 5. Decoupled anti-saturation: vertical PID saturation must NOT kill horizontal RC thrust. */
    reset_all();
    memcpy(frame, neutral_frame, sizeof(frame));
    frame[2] = 255; /* full surge forward */
    frame[3] = 255; /* full heave up */
    frame[6] = 1;   /* SC=1 mid -> 300 thrust */
    send_frame(frame);
    Angle_Measure.pit = -90.0f; /* huge pitch error -> pit_xishu*400 = 800 >= 450 */
    Mate_Task();
    /* Horizontal motors (t1..t4) keep full 300 surge thrust! */
    CHECK(htim3.ccr[TIM_CHANNEL_1] == (uint32_t)(1488 + ROV_MOTOR_1_POLARITY * 300));
    CHECK(htim3.ccr[TIM_CHANNEL_4] == (uint32_t)(1488 + ROV_MOTOR_2_POLARITY * 300));
    CHECK(htim3.ccr[TIM_CHANNEL_3] == (uint32_t)(1488 - ROV_MOTOR_3_POLARITY * 300));
    CHECK(htim2.ccr[TIM_CHANNEL_3] == (uint32_t)(1488 - ROV_MOTOR_4_POLARITY * 300));
    /* Vertical motors (t5..t8) are clamped purely to PID extremes (rc_scale_vert == 0). */
    CHECK(htim12.ccr[TIM_CHANNEL_2] == 1938U);
    CHECK(htim3.ccr[TIM_CHANNEL_2]  == 1038U);
    puts("PASS decoupled horizontal/vertical anti-saturation");

    /* 6. RC failsafe: before first valid frame, all 8 thrusters stay neutral. */
    reset_all();
    Mate_Task();
    CHECK(htim3.ccr[TIM_CHANNEL_1] == 1488U);
    CHECK(htim3.ccr[TIM_CHANNEL_4] == 1488U);
    CHECK(htim3.ccr[TIM_CHANNEL_3] == 1488U);
    CHECK(htim2.ccr[TIM_CHANNEL_3] == 1488U);
    CHECK(htim12.ccr[TIM_CHANNEL_2] == 1488U);
    CHECK(htim3.ccr[TIM_CHANNEL_2] == 1488U);
    CHECK(htim4.ccr[TIM_CHANNEL_3] == 1488U);
    CHECK(htim12.ccr[TIM_CHANNEL_1] == 1488U);

    /* Activate RC + YAW PID, then let link expire (>=500ms silence) across tick rollover. */
    fake_tick = UINT32_MAX - 100U;
    memcpy(frame, neutral_frame, sizeof(frame));
    frame[2] = 255; frame[6] = 1; frame[9] = 1;
    send_frame(frame); send_frame(frame); send_frame(frame);
    Mate_Task();
    CHECK(yaw_xishu == 1.0f);
    CHECK(htim3.ccr[TIM_CHANNEL_1] == (uint32_t)(1488 + 300));
    /* Advance past ROV_RC_FAILSAFE_TIMEOUT_MS wrapping uint32_t. */
    fake_tick += ROV_RC_FAILSAFE_TIMEOUT_MS;
    Mate_Task();
    CHECK(yaw_xishu == 0.0f);
    CHECK(htim3.ccr[TIM_CHANNEL_1] == 1488U);
    CHECK(htim3.ccr[TIM_CHANNEL_4] == 1488U);
    /* Recover when a new valid frame arrives. */
    send_frame(frame);
    Mate_Task();
    CHECK(htim3.ccr[TIM_CHANNEL_1] == (uint32_t)(1488 + 300));
    puts("PASS RC failsafe neutral/timeout/rollover/recovery");

    puts("All 8-thruster control regression cases passed.");
    return 0;
}
'''

IMU_WRAP_TESTS_C = r'''
#define CHECK(c) do { if (!(c)) { \
    printf("FAIL imu line %d: %s\n", __LINE__, #c); exit(1); \
} } while (0)
#define NEAR(a, b, tol) CHECK(fabsf((a) - (b)) < (tol))

static void build_h30_euler_packet(uint8_t *out, uint16_t *out_len,
                                   int32_t pit_udeg, int32_t rol_udeg, int32_t yaw_udeg)
{
    uint8_t *p = out;
    p[0] = 0x59; p[1] = 0x53;
    p[2] = 0x01; p[3] = 0x00; /* TID */
    p[4] = 14;                /* payload len: id(1)+len(1)+12 */
    p[5] = 0x40; p[6] = 12;
    int32_t vals[3] = {pit_udeg, rol_udeg, yaw_udeg};
    for (int i = 0; i < 3; ++i) {
        uint32_t u = (uint32_t)vals[i];
        p[7 + i * 4]     = (uint8_t)u;
        p[7 + i * 4 + 1] = (uint8_t)(u >> 8);
        p[7 + i * 4 + 2] = (uint8_t)(u >> 16);
        p[7 + i * 4 + 3] = (uint8_t)(u >> 24);
    }
    h30_checksum_t ck = h30_calculate_checksum(&p[2], 17);
    p[19] = ck.ck1;
    p[20] = ck.ck2;
    *out_len = 21;
}

int main(void)
{
    uint8_t pkt[32];
    uint16_t pkt_len = 0;
    FLOAT_Angle snap;
    uint32_t sid = 0, sms = 0;
    uint8_t cal = 0;

    fake_tick = 100;
    imu_reset_offset();
    build_h30_euler_packet(pkt, &pkt_len, 0, 170000000, 0);
    h30_parse_data(pkt, pkt_len);
    IMU_GetSnapshot(&snap, &sid, &sms, &cal);
    CHECK(cal == 1 && sid == 1 && sms == 100);
    NEAR(snap.rol, 0.0f, 0.001f);

    /* Negative roll wrap: raw=-170, offset=+170 -> -340 -> +20 deg */
    fake_tick = 110;
    build_h30_euler_packet(pkt, &pkt_len, 0, -170000000, 0);
    h30_parse_data(pkt, pkt_len);
    IMU_GetSnapshot(&snap, &sid, &sms, &cal);
    CHECK(sid == 2 && sms == 110);
    NEAR(snap.rol, 20.0f, 0.001f);

    /* Positive roll wrap: raw=+170, offset=-170 -> +340 -> -20 deg */
    imu_reset_offset();
    build_h30_euler_packet(pkt, &pkt_len, 0, -170000000, 0);
    h30_parse_data(pkt, pkt_len);
    build_h30_euler_packet(pkt, &pkt_len, 0, 170000000, 0);
    h30_parse_data(pkt, pkt_len);
    IMU_GetSnapshot(&snap, &sid, &sms, &cal);
    NEAR(snap.rol, -20.0f, 0.001f);

    puts("PASS IMU bidirectional roll wrap and atomic snapshot metadata");
    return 0;
}
'''


def imu_source():
    stubs = RC_STUBS + "\nUART_HandleTypeDef huart1;\nint HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *d, uint16_t n, uint32_t t){(void)h;(void)d;(void)n;(void)t;return 0;}\nvoid HAL_Delay(uint32_t ms){fake_tick+=ms;}\n"
    return stubs + code("firmware/app/Inc/imu.h") + code("firmware/app/Src/imu.c") + IMU_WRAP_TESTS_C


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vcvars", type=Path, default=None)
    parser.add_argument("--gcc", type=str, default=None)
    args = parser.parse_args()
    run_c(control_source(include_telemetry=True) + TESTS_C, vcvars=args.vcvars,
          name="eight-thruster", strict=True, compiler=args.gcc)
    run_c(imu_source(), vcvars=args.vcvars,
          name="imu-wrap", strict=True, compiler=args.gcc)


if __name__ == "__main__":
    main()
