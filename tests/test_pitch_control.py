"""Run the production PITCH target and RC decoder code with MinGW GCC (default) or MSVC.

Usage:
  python tests/test_pitch_control.py
  python tests/test_pitch_control.py --gcc path/to/gcc
  python tests/test_pitch_control.py --vcvars "path/to/vcvars64.bat"
The C functions are extracted from the firmware; no control algorithm is copied.
"""

import argparse
from pathlib import Path
from firmware_host import rc_source, run_c


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vcvars", type=Path, default=None)
    parser.add_argument("--gcc", type=str, default=None)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    mate = (root / "firmware/app/Src/Mate.c").read_text(encoding="utf-8-sig")
    pitch = mate[mate.index("// PITCH："):mate.index("// 外部引用")]
    source = rc_source() + "\n" + pitch
    source += r'''
#define CHECK(condition) do { if (!(condition)) { \
    printf("FAIL line %d: %s\n", __LINE__, #condition); return 1; \
} } while (0)
#define NEAR(actual, expected) CHECK(fabsf((actual) - (expected)) < 0.002f)

static void reset_pitch(uint32_t now)
{
    pit_target = 0.0f;
    pit_target_cmd = 0.0f;
    pit_last_tick = now;
    pit_increase_active = 0;
}

int main(void)
{
    uint8_t frame[11] = {0xA5, 127, 127, 127, 127, 127, 0, 0, 1, 1, 1};
    uint32_t now;
    float held, before;
    int i;

    /* SI uses the existing final byte; SD and YAW remain independent. */
    RC_Translate(frame);
    CHECK(MyRCKey[SI] == 1 && MyRCKey[SD] == 1);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0);
    frame[0] = RcKey;
    RC_Translate(frame);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 0);
    frame[0] = RcKey;
    RC_Translate(frame);
    CHECK(MyRCKey[YAW_PID_SWITCH] == 1 && frame[0] == 0);
    frame[0] = RcKey;
    frame[10] = 0;
    RC_Translate(frame);
    CHECK(MyRCKey[SI] == 0 && LastMyRCKey[SI] == 1);
    CHECK(MyRCKey[SD] == 1 && MyRCKey[YAW_PID_SWITCH] == 1);
    frame[0] = RcKey;
    frame[10] = 2;
    RC_Translate(frame);
    CHECK(MyRCKey[SI] == 0);
    puts("PASS RC frame SI mapping and switch independence");

    /* User-selected rate: 1 second -> 5, 4 seconds -> 20, 9 seconds -> 45. */
    reset_pitch(0);
    Pitch_Target_Update(0, 1, 1);
    Pitch_Target_Update(1000, 1, 1);
    NEAR(pit_target_cmd, 5.0f);
    NEAR(pit_target, 5.0f);
    Pitch_Target_Update(4000, 1, 1);
    NEAR(pit_target_cmd, 20.0f);
    NEAR(pit_target, 20.0f);
    Pitch_Target_Update(9000, 1, 0);
    NEAR(pit_target_cmd, 45.0f);
    NEAR(pit_target, 45.0f);
    puts("PASS selected 5 deg/s rate at 1, 4, and 9 seconds");

    /* A press during SD=0 must neither move nor preload the next session. */
    reset_pitch(0);
    Pitch_Target_Update(5000, 0, 1);
    NEAR(pit_target_cmd, 0.0f);
    NEAR(pit_target, 0.0f);
    Pitch_Target_Update(6000, 1, 0);
    NEAR(pit_target_cmd, 0.0f);
    Pitch_Target_Update(7000, 1, 1);
    NEAR(pit_target_cmd, 0.0f);
    puts("PASS SD gating and no idle-time accumulation");

    /* Irregular task periods use actual elapsed hold time, including release. */
    Pitch_Target_Update(7070, 1, 1);
    Pitch_Target_Update(7230, 1, 1);
    Pitch_Target_Update(7500, 1, 0);
    held = PIT_INCREASE_DPS * 0.5f;
    if (held > PIT_MAX_DEG) held = PIT_MAX_DEG;
    NEAR(pit_target_cmd, held);
    NEAR(pit_target, held);
    Pitch_Target_Update(9500, 1, 0);
    NEAR(pit_target_cmd, held);
    NEAR(pit_target, held);
    puts("PASS elapsed-time ramp and release hold");

    /* A second press resumes from the held command and clamps at +45 degrees. */
    Pitch_Target_Update(9600, 1, 1);
    NEAR(pit_target_cmd, held);
    Pitch_Target_Update(10100, 1, 0);
    held = PIT_INCREASE_DPS;
    if (held > PIT_MAX_DEG) held = PIT_MAX_DEG;
    NEAR(pit_target_cmd, held);
    Pitch_Target_Update(10200, 1, 1);
    Pitch_Target_Update(30200, 1, 1);
    NEAR(pit_target_cmd, 45.0f);
    NEAR(pit_target, 45.0f);
    Pitch_Target_Update(50200, 1, 0);
    NEAR(pit_target_cmd, 45.0f);
    puts("PASS repeated presses and 45-degree saturation");

    /* SD reset has priority over SI and returns the PID target smoothly. */
    Pitch_Target_Update(50210, 0, 1);
    NEAR(pit_target_cmd, 0.0f);
    NEAR(pit_target, 45.0f - PIT_SLEW_DPS * 0.01f);
    CHECK(pit_increase_active == 0);
    before = pit_target;
    Pitch_Target_Update(50220, 1, 0);
    NEAR(pit_target_cmd, 0.0f);
    NEAR(pit_target, before - PIT_SLEW_DPS * 0.01f);
    Pitch_Target_Update(60220, 0, 0);
    NEAR(pit_target, 0.0f);
    Pitch_Target_Update(60230, 1, 1);
    NEAR(pit_target_cmd, 0.0f);
    Pitch_Target_Update(60330, 1, 0);
    NEAR(pit_target_cmd, PIT_INCREASE_DPS * 0.1f);
    puts("PASS smooth reset, re-enable during return, fresh accumulation");

    /* Unsigned elapsed time remains correct across the HAL tick rollover. */
    reset_pitch(UINT32_MAX - 49U);
    Pitch_Target_Update(UINT32_MAX - 49U, 1, 1);
    Pitch_Target_Update(50U, 1, 0);
    NEAR(pit_target_cmd, PIT_INCREASE_DPS * 0.1f);
    puts("PASS millisecond counter rollover");

    /* Check continuity and bounds over many press/hold/reset transitions. */
    reset_pitch(0);
    now = 0;
    for (i = 0; i < 6000; ++i) {
        uint32_t elapsed = (uint32_t)(7 + i % 19);
        uint8_t sd = (i % 311 < 230) ? 1U : 0U;
        uint8_t si = (i % 79 < 31) ? 1U : 0U;
        before = pit_target;
        now += elapsed;
        Pitch_Target_Update(now, sd, si);
        CHECK(pit_target_cmd >= 0.0f && pit_target_cmd <= 45.0f);
        CHECK(pit_target >= 0.0f && pit_target <= 45.0f);
        CHECK(fabsf(pit_target - before) <= PIT_SLEW_DPS * elapsed * 0.001f + 0.002f);
        if (!sd) NEAR(pit_target_cmd, 0.0f);
    }
    puts("PASS 6000 transitions: target bounds and slew limit");
    return 0;
}
'''
    run_c(source, vcvars=args.vcvars, name="pitch", strict=True, compiler=args.gcc)


if __name__ == "__main__":
    main()
