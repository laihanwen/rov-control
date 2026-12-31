"""Unit & C↔Python interoperability tests for 24-byte Euler-angle telemetry v1."""

from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "companion"))
sys.path.insert(0, str(ROOT / "tests"))

from auv_telemetry import Decoder, crc16  # noqa: E402
from firmware_host import RC_STUBS, code, run_c  # noqa: E402


def make_frame(seq=0, ms=1000, pitch=12.5, roll=-3.25, yaw=270.0):
    body = struct.pack("<BBHIfff", 1, 1, seq, ms, pitch, roll, yaw)
    return b"\xa5\x5a" + body + struct.pack("<H", crc16(body))


TELEMETRY_TEST_C = r'''
#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); exit(1); \
} } while (0)

#define USART2 2
UART_HandleTypeDef huart2 = {USART2, 0, HAL_UART_STATE_READY};
static uint8_t  mock_calibrated = 0;
static uint32_t mock_sid = 0;
static uint32_t mock_sms = 0;
static FLOAT_Angle mock_angle = {0.0f, 0.0f, 0.0f};
static uint8_t  last_tx[TELEMETRY_FRAME_SIZE];
static int      tx_count = 0;

void IMU_GetSnapshot(FLOAT_Angle *angle, uint32_t *sample_id,
                     uint32_t *sample_ms, uint8_t *calibrated)
{
    if (angle != NULL)      *angle      = mock_angle;
    if (sample_id != NULL)  *sample_id  = mock_sid;
    if (sample_ms != NULL)  *sample_ms  = mock_sms;
    if (calibrated != NULL) *calibrated = mock_calibrated;
}

int HAL_UART_Transmit_IT(UART_HandleTypeDef *h, uint8_t *data, uint16_t size)
{
    CHECK(h == &huart2);
    CHECK(size == TELEMETRY_FRAME_SIZE);
    CHECK(fake_primask == 1); /* Must be called with IRQs masked */
    memcpy(last_tx, data, size);
    tx_count++;
    return HAL_OK;
}

static void emit_hex(const uint8_t *buf, size_t n)
{
    for (size_t i = 0; i < n; ++i)
        printf("%02X", buf[i]);
    putchar('\n');
}

int main(void)
{
    uint8_t golden[TELEMETRY_FRAME_SIZE];
    FLOAT_Angle g_angle = {12.5f, -3.25f, 270.0f};

    CHECK(Telemetry_CRC16((const uint8_t *)"123456789", 9U) == 0x29B1U);

    /* 1. Exact golden frame emitted directly by C packer */
    Telemetry_PackAttitudeFrame(golden, 0U, 1000U, &g_angle);
    emit_hex(golden, sizeof(golden));

    /* 2. Telemetry_Task gating: uncalibrated, rate limit, staleness, busy TX */
    Telemetry_Reset();
    fake_tick = 1000U;
    Telemetry_Task();
    CHECK(tx_count == 0); /* uncalibrated */

    mock_calibrated = 1U;
    mock_sid = 1U;
    mock_sms = 1000U;
    mock_angle = g_angle;
    Telemetry_Task();
    CHECK(tx_count == 1);
    emit_hex(last_tx, sizeof(last_tx));

    /* Same sample_id skipped */
    fake_tick = 1200U;
    mock_sms = 1200U;
    Telemetry_Task();
    CHECK(tx_count == 1);

    /* Within 100ms period skipped */
    mock_sid = 2U;
    fake_tick = 1050U;
    mock_sms = 1050U;
    Telemetry_Task();
    CHECK(tx_count == 1);

    /* Stale sample (>200ms old) skipped */
    fake_tick = 1500U;
    mock_sms = 1200U;
    Telemetry_Task();
    CHECK(tx_count == 1);

    /* Busy gState skipped */
    huart2.gState = HAL_UART_STATE_BUSY_TX;
    mock_sms = 1490U;
    Telemetry_Task();
    CHECK(tx_count == 1);

    /* Ready & fresh -> sends seq=1 */
    huart2.gState = HAL_UART_STATE_READY;
    mock_angle.pit = -15.5f;
    mock_angle.rol = 22.25f;
    mock_angle.yaw = -395.0f; /* Unwrapped yaw preserved */
    Telemetry_Task();
    CHECK(tx_count == 2);
    emit_hex(last_tx, sizeof(last_tx));

    /* Sequence wrap 65535 -> 0 */
    tx_sequence = 65535U;
    mock_sid = 3U;
    fake_tick = 1600U;
    mock_sms = 1590U;
    Telemetry_Task();
    CHECK(tx_count == 3);
    emit_hex(last_tx, sizeof(last_tx));

    mock_sid = 4U;
    fake_tick = 1700U;
    mock_sms = 1690U;
    Telemetry_Task();
    CHECK(tx_count == 4);
    emit_hex(last_tx, sizeof(last_tx));

    return 0;
}
'''


def build_telemetry_test_c():
    return (
        RC_STUBS
        + "\nextern UART_HandleTypeDef huart2;\n"
        + "int HAL_UART_Transmit_IT(UART_HandleTypeDef *h, uint8_t *d, uint16_t n);\n"
        + code("firmware/app/Inc/rov_config.h")
        + code("firmware/app/Inc/imu.h")
        + code("firmware/app/Inc/telemetry.h")
        + code("firmware/app/Src/telemetry.c")
        + TELEMETRY_TEST_C
    )


class ProtocolTests(unittest.TestCase):
    def test_standard_crc(self):
        self.assertEqual(crc16(b"123456789"), 0x29B1)

    def test_documented_golden_frame(self):
        raw = bytes.fromhex(
            "A5 5A 01 01 00 00 E8 03 00 00 00 00 48 41 00 00 50 C0 00 00 87 43 D6 18"
        )
        self.assertEqual(make_frame(), raw)
        attitude = Decoder().feed(raw)[0]
        self.assertEqual(
            (attitude.sample_ms, attitude.pitch_deg, attitude.roll_deg, attitude.yaw_deg),
            (1000, 12.5, -3.25, 270.0),
        )

    def test_every_split(self):
        raw = make_frame()
        for split in range(25):
            decoder = Decoder()
            values = decoder.feed(raw[:split]) + decoder.feed(raw[split:])
            self.assertEqual(len(values), 1)
            self.assertEqual(values[0].yaw_deg, 270.0)
            self.assertEqual(values[0].roll_deg, -3.25)

    def test_corruption_noise_and_multiple_frames(self):
        bad = bytearray(make_frame())
        bad[12] ^= 1
        decoder = Decoder()
        values = decoder.feed(b"noise\xa5" + bad + make_frame(65535) + make_frame(0, 0))
        self.assertEqual([v.sequence for v in values], [65535, 0])
        self.assertEqual(decoder.bad_frames, 1)

    def test_nan_and_version(self):
        bad_version = bytearray(make_frame())
        bad_version[2] = 2
        self.assertEqual(
            Decoder().feed(make_frame(pitch=float("nan")) + bad_version), []
        )

    def test_noise_is_bounded(self):
        decoder = Decoder()
        decoder.feed(b"x" * 10000 + b"\xa5")
        self.assertEqual(decoder.buffer, b"\xa5")

    def test_c_firmware_to_python_decoder_interop(self):
        res = run_c(
            build_telemetry_test_c(),
            name="telemetry-interop",
            strict=True,
            capture_output=True,
        )
        hex_lines = [line.strip() for line in res.stdout.splitlines() if line.strip()]
        self.assertEqual(len(hex_lines), 5)

        golden_hex = "A55A01010000E803000000004841000050C000008743D618"
        self.assertEqual(hex_lines[0], golden_hex)
        self.assertEqual(hex_lines[1], golden_hex)

        decoder = Decoder()
        stream = b"".join(bytes.fromhex(h) for h in hex_lines[1:])
        decoded = decoder.feed(stream)
        self.assertEqual(decoder.bad_frames, 0)
        self.assertEqual(len(decoded), 4)

        self.assertEqual(decoded[0].sequence, 0)
        self.assertEqual(decoded[0].sample_ms, 1000)
        self.assertEqual((decoded[0].pitch_deg, decoded[0].roll_deg, decoded[0].yaw_deg),
                         (12.5, -3.25, 270.0))

        self.assertEqual(decoded[1].sequence, 1)
        self.assertEqual(decoded[1].sample_ms, 1490)
        self.assertEqual((decoded[1].pitch_deg, decoded[1].roll_deg, decoded[1].yaw_deg),
                         (-15.5, 22.25, -395.0))

        self.assertEqual([d.sequence for d in decoded[2:]], [65535, 0])


if __name__ == "__main__":
    unittest.main()
