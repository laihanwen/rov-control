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
    imu_offset_calibrated = 1U;
    mock_imu_use_fake_tick = 1U;
    mock_imu_sample_ms = 0U;
    mock_gyro_valid = 0U;
    mock_gyro_use_fake_tick = 1U;
    mock_gyro_sample_ms = 0U;
    memset(&Angle_Measure, 0, sizeof(Angle_Measure));
    memset(&Gyro_Measure, 0, sizeof(Gyro_Measure));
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

    /* 7. Continuous joystick deadband (no 36/255 step jump). */
    CHECK(RC_Matching(0) == 0U);
    CHECK(RC_Matching(35) == 0U);
    CHECK(RC_Matching(36) == 1U);
    CHECK(RC_Matching(255) == 255U);
    puts("PASS continuous joystick deadband remapping");

    /* 8. PID smooth integral separation + conditional anti-windup. */
    PID_TYPE pid;
    PID_Init(&pid, 2.0f, 1.0f, 0.5f, -50.0f, 50.0f);
    PID_Update(&pid, 5.0f, 0.0f, 0.01f); /* inside Ilimit=10 -> integrates +5 */
    NEAR(pid.Integral, 5.0f, 1e-4f);
    NEAR(pid.Iout, 5.0f, 1e-4f);
    PID_Update(&pid, 20.0f, 0.0f, 0.01f); /* outside Ilimit -> pauses accumulation, keeps Iout smooth! */
    NEAR(pid.Integral, 5.0f, 1e-4f);
    NEAR(pid.Iout, 5.0f, 1e-4f);
    NEAR(pid.Dout, 0.0f, 1e-4f); /* derivative-on-measurement: zero kick on target step! */
    /* dt scaling: 2x period -> 2x integral, 0.5x derivative */
    PID_Update(&pid, 20.0f, 18.0f, 0.02f); /* err=2 inside band, dt_ratio=2, d_meas=+18 */
    NEAR(pid.Integral, 9.0f, 1e-4f);       /* 5 + 2*2 */
    NEAR(pid.Differ, -9.0f, 1e-4f);        /* -18 / 2 */
    /* Wrapped YAW derivative: +179 -> -179 is +2 deg, NOT -358 deg */
    PID_Init(&pid, 1.0f, 0.0f, 1.0f, -100.0f, 100.0f);
    PID_UpdateWrapped(&pid, 0.0f, 179.0f, 0.01f);
    PID_UpdateWrapped(&pid, 0.0f, -179.0f, 0.01f);
    NEAR(pid.Differ, -2.0f, 1e-4f);
    puts("PASS PID smooth integral separation, derivative-on-measurement, dt scaling, YAW wrap");

    /* 9. IMU uncalibrated & timeout (>300ms) safety degrades cleanly to manual RC. */
    reset_all();
    Angle_Measure.pit = -45.0f;
    imu_offset_calibrated = 0U;
    memcpy(frame, neutral_frame, sizeof(frame));
    frame[2] = 255; frame[6] = 1; /* surge forward mid (300) */
    send_frame(frame);
    Mate_Task();
    CHECK(htim3.ccr[TIM_CHANNEL_1] == (uint32_t)(1488 + 300)); /* manual horizontal OK */
    CHECK(htim12.ccr[TIM_CHANNEL_2] == 1488U);                 /* vertical PID zeroed */
    CHECK(htim3.ccr[TIM_CHANNEL_2] == 1488U);
    /* Calibrated but stale sample (>= 300ms old) also disables PID */
    imu_offset_calibrated = 1U;
    mock_imu_use_fake_tick = 0U;
    fake_tick = 1000U;
    mock_imu_sample_ms = 600U; /* 400ms stale */
    send_frame(frame);
    Mate_Task();
    CHECK(htim12.ccr[TIM_CHANNEL_2] == 1488U);
    CHECK(htim3.ccr[TIM_CHANNEL_2] == 1488U);
    puts("PASS IMU uncalibrated and timeout safety gating");

    /* 10. Two-stage proportional desaturation (pure RC diagonal & Roll+Pitch PID). */
    float pid_g[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float rc_g[4]  = {600.0f, 300.0f, -600.0f, -300.0f};
    float out_g[4] = {0};
    Mix_Thruster_Group(pid_g, rc_g, out_g, 0, 4);
    NEAR(out_g[0],  450.0f, 0.01f);
    NEAR(out_g[1],  225.0f, 0.01f); /* ratio preserved: 300 * (450/600) = 225 */
    NEAR(out_g[2], -450.0f, 0.01f);
    NEAR(out_g[3], -225.0f, 0.01f);
    float pid_v[4] = {900.0f, 450.0f, -900.0f, -450.0f};
    float rc_v[4]  = {100.0f, 100.0f, 100.0f, 100.0f};
    float out_v[4] = {0};
    Mix_Thruster_Group(pid_v, rc_v, out_v, 0, 4);
    NEAR(out_v[0],  450.0f, 0.01f); /* PID scaled by 0.5, RC headroom=0 -> rc_scale=0 */
    NEAR(out_v[1],  225.0f, 0.01f); /* Roll/Pitch ratio 2:1 preserved! */
    NEAR(out_v[2], -450.0f, 0.01f);
    NEAR(out_v[3], -225.0f, 0.01f);
    puts("PASS two-stage proportional desaturation");

    /* 11. External H30 gyro-rate damping & graceful fallback. */
    PID_Init(&pid, 2.0f, 0.0f, 1.0f, -100.0f, 100.0f);
    PID_UpdateWithRate(&pid, 10.0f, 0.0f, 250.0f, 0.01f);
    NEAR(pid.Differ, -2.5f, 1e-4f);
    NEAR(pid.Dout,   -2.5f, 1e-4f);
    PID_UpdateWrappedWithRate(&pid, 0.0f, 179.0f, -120.0f, 0.01f);
    NEAR(pid.Differ,  1.2f, 1e-4f);

    reset_all();
    mock_gyro_valid = 1U;
    mock_gyro_use_fake_tick = 1U;
    Angle_Measure.pit = 0.0f;
    Gyro_Measure.pit_dps = 5000.0f; /* huge positive rate -> Differ=-50, Dout=-0.5, pit_xishu=-1.0 */
    Mate_Task();
    NEAR(PID_pit.Differ, -50.0f, 1e-3f);
    /* Stale gyro (>=300ms) falls back to angle derivative (0 since pit unchanged) */
    mock_gyro_use_fake_tick = 0U;
    fake_tick = 1000U;
    mock_gyro_sample_ms = 600U;
    Mate_Task();
    NEAR(PID_pit.Differ, 0.0f, 1e-3f);
    puts("PASS H30 gyro-rate damping and stale-gyro fallback");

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

static void put_i32_le(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
    p[2] = (uint8_t)(u >> 16);
    p[3] = (uint8_t)(u >> 24);
}

static void build_h30_combined_packet(uint8_t *out, uint16_t *out_len,
                                      uint8_t euler_first,
                                      int32_t pit_udeg, int32_t rol_udeg, int32_t yaw_udeg,
                                      int32_t gx_udps, int32_t gy_udps, int32_t gz_udps)
{
    uint8_t *p = out;
    p[0] = 0x59; p[1] = 0x53;
    p[2] = 0x02; p[3] = 0x00; /* TID */
    p[4] = 28;                /* two TLVs: (1+1+12)*2 */
    uint8_t *t1 = &p[5];
    uint8_t *t2 = &p[19];
    uint8_t *eu = euler_first ? t1 : t2;
    uint8_t *gy = euler_first ? t2 : t1;
    eu[0] = 0x40; eu[1] = 12;
    put_i32_le(&eu[2], pit_udeg);
    put_i32_le(&eu[6], rol_udeg);
    put_i32_le(&eu[10], yaw_udeg);
    gy[0] = 0x20; gy[1] = 12;
    put_i32_le(&gy[2], gx_udps);
    put_i32_le(&gy[6], gy_udps);
    put_i32_le(&gy[10], gz_udps);
    h30_checksum_t ck = h30_calculate_checksum(&p[2], 31);
    p[33] = ck.ck1;
    p[34] = ck.ck2;
    *out_len = 35;
}

uint8_t tx_cmds[8][16];
uint16_t tx_cmd_lens[8];
int tx_cmd_count = 0;

int main(void)
{
    uint8_t pkt[48];
    uint16_t pkt_len = 0;
    FLOAT_Angle snap;
    FLOAT_Gyro gsnap;
    uint32_t sid = 0, sms = 0, gms = 0;
    uint8_t cal = 0, gvalid = 0;

    fake_tick = 100;
    imu_reset_offset();
    build_h30_euler_packet(pkt, &pkt_len, 0, 170000000, 0);
    h30_parse_data(pkt, pkt_len);
    IMU_GetSnapshot(&snap, &sid, &sms, &cal);
    IMU_GetGyroSnapshot(&gsnap, &gms, &gvalid);
    CHECK(cal == 1 && sid == 1 && sms == 100 && gvalid == 0);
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

    /* Combined TLV: 0x40 before 0x20 */
    imu_reset_offset();
    fake_tick = 200;
    build_h30_combined_packet(pkt, &pkt_len, 1, 1000000, 2000000, 3000000,
                              12500000, -6250000, 25000000);
    h30_parse_data(pkt, pkt_len);
    IMU_GetSnapshot(&snap, &sid, &sms, &cal);
    IMU_GetGyroSnapshot(&gsnap, &gms, &gvalid);
    CHECK(cal == 1 && gvalid == 1 && gms == 200);
    NEAR(gsnap.pit_dps, 12.5f, 0.001f);
    NEAR(gsnap.rol_dps, -6.25f, 0.001f);
    NEAR(gsnap.yaw_dps, 25.0f, 0.001f);

    /* Combined TLV: 0x20 before 0x40 */
    imu_reset_offset();
    fake_tick = 210;
    build_h30_combined_packet(pkt, &pkt_len, 0, 5000000, 0, 0,
                              -3500000, 4250000, -1000000);
    h30_parse_data(pkt, pkt_len);
    IMU_GetSnapshot(&snap, &sid, &sms, &cal);
    IMU_GetGyroSnapshot(&gsnap, &gms, &gvalid);
    CHECK(cal == 1 && gvalid == 1 && gms == 210);
    NEAR(gsnap.pit_dps, -3.5f, 0.001f);
    NEAR(gsnap.rol_dps,  4.25f, 0.001f);
    NEAR(gsnap.yaw_dps, -1.0f, 0.001f);

    /* Verify all 5 h30_configure() commands have valid Fletcher checksums */
    tx_cmd_count = 0;
    h30_configure();
    CHECK(tx_cmd_count == 5);
    for (int i = 0; i < tx_cmd_count; ++i) {
        uint16_t n = tx_cmd_lens[i];
        CHECK(n >= 6U && tx_cmds[i][0] == 0x59U && tx_cmds[i][1] == 0x53U);
        h30_checksum_t ck = h30_calculate_checksum(&tx_cmds[i][2], (uint16_t)(n - 4U));
        CHECK(ck.ck1 == tx_cmds[i][n - 2U] && ck.ck2 == tx_cmds[i][n - 1U]);
    }

    puts("PASS IMU bidirectional roll wrap, 0x20+0x40 TLV parsing, and h30_configure checksums");
    return 0;
}
'''


def imu_source():
    stubs = (
        RC_STUBS
        + "\nextern uint8_t tx_cmds[8][16];\nextern uint16_t tx_cmd_lens[8];\nextern int tx_cmd_count;\n"
        + "UART_HandleTypeDef huart1;\n"
        + "int HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *d, uint16_t n, uint32_t t){"
        + "(void)h;(void)t; if (tx_cmd_count < 8 && n <= 16) { memcpy(tx_cmds[tx_cmd_count], d, n); tx_cmd_lens[tx_cmd_count] = n; tx_cmd_count++; } return 0;}\n"
        + "void HAL_Delay(uint32_t ms){fake_tick+=ms;}\n"
    )
    return stubs + code("firmware/app/Inc/rov_config.h") + code("firmware/app/Inc/imu.h") + code("firmware/app/Src/imu.c") + IMU_WRAP_TESTS_C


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
