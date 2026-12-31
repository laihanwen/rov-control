"""Unit & Python→C downlink interoperability tests for Orange Pi 5 Max companion link."""

from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from companion import (  # noqa: E402
    ControlCommand,
    RovSerialLink,
    axis_to_byte,
    encode_command,
    neutral_command,
)
from firmware_host import control_source, run_c  # noqa: E402

GOLDEN_TELEMETRY = bytes.fromhex(
    "A5 5A 01 01 00 00 E8 03 00 00 00 00 48 41 00 00 50 C0 00 00 87 43 D6 18"
)


class MockSerial:
    def __init__(self, rx_bytes=b""):
        self.tx = bytearray()
        self._rx = bytearray(rx_bytes)
        self.closed = False

    def write(self, data):
        self.tx.extend(data)
        return len(data)

    def read(self, size):
        chunk = bytes(self._rx[:size])
        del self._rx[:size]
        return chunk

    def close(self):
        self.closed = True


class CompanionLinkTests(unittest.TestCase):
    def test_neutral_and_axis_encoding(self):
        self.assertEqual(
            encode_command(neutral_command()),
            bytes.fromhex("A5 7F 7F 7F 7F 7F 00 00 00 00 00"),
        )
        self.assertEqual(axis_to_byte(-1.0), 0)
        self.assertEqual(axis_to_byte(-2.5), 0)
        self.assertEqual(axis_to_byte(0.0), 127)
        self.assertEqual(axis_to_byte(1.0), 255)
        self.assertEqual(axis_to_byte(2.5), 255)
        with self.assertRaises(ValueError):
            axis_to_byte(float("nan"))
        with self.assertRaises(ValueError):
            encode_command(ControlCommand(speed_gear=3))

    def test_full_duplex_mock_link(self):
        now = 10.0
        mock = MockSerial(rx_bytes=GOLDEN_TELEMETRY[:10])
        link = RovSerialLink(serial_obj=mock, clock=lambda: now)

        self.assertTrue(link.is_telemetry_stale(1.0))
        sent = link.send_command(ControlCommand(surge=1.0, speed_gear=1, yaw_pid=True))
        self.assertEqual(bytes(mock.tx), sent)
        self.assertEqual(link.poll_attitude(), [])
        self.assertTrue(link.is_telemetry_stale(1.0))

        mock._rx.extend(GOLDEN_TELEMETRY[10:])
        frames = link.poll_attitude()
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].pitch_deg, 12.5)
        self.assertFalse(link.is_telemetry_stale(1.0))

        now = 11.5
        self.assertTrue(link.is_telemetry_stale(1.0))

        link.send_neutral()
        self.assertEqual(bytes(mock.tx[-11:]), encode_command(neutral_command()))

    def test_python_to_c_firmware_downlink_interop(self):
        f_neutral = encode_command(neutral_command())
        f_surge_mid = encode_command(
            ControlCommand(
                surge=1.0,
                speed_gear=1,
                servo_select=1,
                servo_dial=225,
                pitch_enable=True,
                yaw_pid=True,
                pitch_increase=True,
            )
        )
        f_sway_fast = encode_command(
            ControlCommand(
                sway=1.0,
                speed_gear=2,
            )
        )

        def c_array(name, data):
            elems = ", ".join(f"0x{b:02X}U" for b in data)
            return f"static const uint8_t {name}[11] = {{{elems}}};"

        harness = (
            c_array("py_neutral", f_neutral) + "\n"
            + c_array("py_surge_mid", f_surge_mid) + "\n"
            + c_array("py_sway_fast", f_sway_fast) + "\n"
            + r'''
#define CHECK(c) do { if (!(c)) { \
    printf("FAIL line %d: %s\n", __LINE__, #c); exit(1); \
} } while (0)

static void rx_frame(const uint8_t *frame)
{
    for (int i = 0; i < 11; ++i) {
        uint8_t *dst = armed_usart2;
        CHECK(dst != NULL);
        armed_usart2 = NULL;
        *dst = frame[i];
        fake_tick++;
        HAL_UART_RxCpltCallback(&huart2);
    }
}

int main(void)
{
    fake_tick = 0;
    Mate_Init();
    USART2_Receive_IT_Init();

    /* 1. Neutral frame from Python -> all 8 thrusters at 1488 */
    rx_frame(py_neutral);
    Mate_Task();
    CHECK(htim3.ccr[TIM_CHANNEL_1] == 1488U);
    CHECK(htim3.ccr[TIM_CHANNEL_4] == 1488U);
    CHECK(htim3.ccr[TIM_CHANNEL_3] == 1488U);
    CHECK(htim2.ccr[TIM_CHANNEL_3] == 1488U);
    CHECK(htim12.ccr[TIM_CHANNEL_2] == 1488U);
    CHECK(htim3.ccr[TIM_CHANNEL_2] == 1488U);
    CHECK(htim4.ccr[TIM_CHANNEL_3] == 1488U);
    CHECK(htim12.ccr[TIM_CHANNEL_1] == 1488U);

    /* 2. Mid-gear surge + main servo + pitch enable + 3x yaw_pid frames */
    rx_frame(py_surge_mid);
    rx_frame(py_surge_mid);
    rx_frame(py_surge_mid);
    Mate_Task();
    CHECK(yaw_xishu == 1.0f);
    CHECK(MyRCKey[SD] == 1U && MyRCKey[SI] == 1U);
    CHECK(htim8.ccr[TIM_CHANNEL_1] == 5000U);
    CHECK(htim3.ccr[TIM_CHANNEL_1] == (uint32_t)(1488 + ROV_MOTOR_1_POLARITY * 300));
    CHECK(htim3.ccr[TIM_CHANNEL_4] == (uint32_t)(1488 + ROV_MOTOR_2_POLARITY * 300));
    CHECK(htim3.ccr[TIM_CHANNEL_3] == (uint32_t)(1488 - ROV_MOTOR_3_POLARITY * 300));
    CHECK(htim2.ccr[TIM_CHANNEL_3] == (uint32_t)(1488 - ROV_MOTOR_4_POLARITY * 300));

    /* 3. Fast-gear sway from Python (3 frames turn yaw_pid off) */
    rx_frame(py_sway_fast);
    rx_frame(py_sway_fast);
    rx_frame(py_sway_fast);
    Mate_Task();
    CHECK(yaw_xishu == 0.0f);
    /* sway = RC[8]-RC[7] = -255 (since sway=+1 -> byte 255 -> MyRCKey[7]=255, [8]=0)
     * matrix fast sway col = [-0.30, +0.30, -0.30, +0.30], RCStep = 450/255
     * -> MotorPow = [+135, -135, +135, -135] */
    CHECK(htim3.ccr[TIM_CHANNEL_1] == (uint32_t)(1488 + ROV_MOTOR_1_POLARITY * 135));
    CHECK(htim3.ccr[TIM_CHANNEL_4] == (uint32_t)(1488 - ROV_MOTOR_2_POLARITY * 135));
    CHECK(htim3.ccr[TIM_CHANNEL_3] == (uint32_t)(1488 + ROV_MOTOR_3_POLARITY * 135));
    CHECK(htim2.ccr[TIM_CHANNEL_3] == (uint32_t)(1488 - ROV_MOTOR_4_POLARITY * 135));

    puts("PASS Python -> C Orange Pi 5 Max downlink interop");
    return 0;
}
'''
        )
        run_c(control_source(include_telemetry=True) + harness,
              name="companion-link", strict=True)


if __name__ == "__main__":
    unittest.main()
