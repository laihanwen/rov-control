"""Compile production C with hardware-only stubs using MinGW GCC (default) or MSVC."""

from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def code(path):
    text = (ROOT / path).read_text(encoding="utf-8-sig")
    return re.sub(r'^\s*#include[^\n]*', '', text, flags=re.MULTILINE)


RC_STUBS = r'''
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#define HAL_OK 0
#define HAL_BUSY 2
#define HAL_UART_STATE_READY 0x20U
#define HAL_UART_STATE_BUSY_TX 0x21U
typedef struct { int Instance; uint32_t ErrorCode; uint32_t gState; } UART_HandleTypeDef;
static uint32_t fake_tick, fake_primask;
static void (*after_irq_restore)(void);
uint32_t HAL_GetTick(void) { return fake_tick; }
uint32_t __get_PRIMASK(void) { return fake_primask; }
void __disable_irq(void) { fake_primask = 1; }
void __set_PRIMASK(uint32_t value)
{
    void (*hook)(void) = after_irq_restore;
    fake_primask = value;
    if (!value && hook) {
        after_irq_restore = NULL;
        hook();
    }
}
'''

CONTROL_STUBS = r'''
typedef struct { uint32_t ccr[4]; uint8_t started[4]; } TIM_HandleTypeDef;
typedef struct { int unused; } IWDG_HandleTypeDef;
TIM_HandleTypeDef htim2, htim3, htim4, htim8, htim12;
IWDG_HandleTypeDef hiwdg;
#define USART1 1
#define USART2 2
#define HAL_UART_ERROR_NONE 0U
#define HAL_UART_ERROR_ORE 8U
UART_HandleTypeDef huart1 = {USART1, 0, HAL_UART_STATE_READY};
UART_HandleTypeDef huart2 = {USART2, 0, HAL_UART_STATE_READY};
#define TIM_CHANNEL_1 0
#define TIM_CHANNEL_2 1
#define TIM_CHANNEL_3 2
#define TIM_CHANNEL_4 3
#define __HAL_TIM_SET_COMPARE(t, c, v) ((t)->ccr[(c)] = (uint32_t)(v))
static uint8_t *armed_usart1;
static uint8_t *armed_usart2;
static int abort_count, clear_count;
static int usart1_abort_count, usart1_clear_count, h30_parser_reset_count;
void HAL_Delay(uint32_t ms) { fake_tick += ms; }
void HAL_IWDG_Refresh(IWDG_HandleTypeDef *h) { (void)h; }
void MX_IWDG_Init(void) {}
void HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, int c) { h->started[c] = 1; }
int HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *b, uint16_t n)
{
    (void)n;
    if (h->Instance == USART1) armed_usart1 = b;
    if (h->Instance == USART2) armed_usart2 = b;
    h->ErrorCode = HAL_UART_ERROR_NONE;
    return 0;
}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h, uint8_t *b, uint16_t n)
{
    (void)h;
    (void)b;
    (void)n;
    return HAL_OK;
}
int HAL_UART_AbortReceive(UART_HandleTypeDef *h)
{
    if (h->Instance == USART1) {
        usart1_abort_count++;
        armed_usart1 = NULL;
    } else if (h->Instance == USART2) {
        abort_count++;
        armed_usart2 = NULL;
    }
    return 0;
}
#define __HAL_UART_CLEAR_OREFLAG(h) do { \
    if ((h)->Instance == USART1) ++usart1_clear_count; \
    else if ((h)->Instance == USART2) ++clear_count; \
} while (0)
/* IMU input is supplied by each test; parsing/configuration is outside scope. */
FLOAT_Angle Angle_Measure;
FLOAT_Gyro Gyro_Measure;
uint8_t imu_data_ready;
uint8_t imu_offset_calibrated = 1U;
static uint8_t mock_imu_use_fake_tick = 1U;
static uint32_t mock_imu_sample_ms = 0U;
static uint8_t mock_gyro_valid = 0U;
static uint8_t mock_gyro_use_fake_tick = 1U;
static uint32_t mock_gyro_sample_ms = 0U;
void h30_configure(void) {}
void h30_reset_parser(void) { h30_parser_reset_count++; }
uint8_t h30_data_callback(uint8_t byte) { (void)byte; return 0; }
void IMU_GetSnapshot(FLOAT_Angle *angle, uint32_t *sample_id,
                     uint32_t *sample_ms, uint8_t *calibrated)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (angle != NULL)      *angle      = Angle_Measure;
    if (sample_id != NULL)  *sample_id  = 0;
    if (sample_ms != NULL)  *sample_ms  = mock_imu_use_fake_tick ? fake_tick : mock_imu_sample_ms;
    if (calibrated != NULL) *calibrated = imu_offset_calibrated;
    __set_PRIMASK(primask);
}
void IMU_GetGyroSnapshot(FLOAT_Gyro *gyro, uint32_t *sample_ms, uint8_t *valid)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (gyro != NULL)      *gyro      = Gyro_Measure;
    if (sample_ms != NULL) *sample_ms = mock_gyro_use_fake_tick ? fake_tick : mock_gyro_sample_ms;
    if (valid != NULL)     *valid     = mock_gyro_valid;
    __set_PRIMASK(primask);
}
'''


def rc_source():
    return (RC_STUBS
            + code("firmware/app/Inc/rov_config.h")
            + code("firmware/app/Inc/RC.h")
            + code("firmware/app/Src/RC.c"))


def control_source(include_telemetry=False):
    source = RC_STUBS
    for name in ("rov_config.h", "PID.h", "RC.h", "Move.h", "imu.h"):
        source += code("firmware/app/Inc/" + name)
    if include_telemetry:
        source += code("firmware/app/Inc/telemetry.h")
    source += CONTROL_STUBS
    for name in ("PID.c", "RC.c", "Move.c"):
        source += code("firmware/app/Src/" + name)
    if include_telemetry:
        source += code("firmware/app/Src/telemetry.c")
    source += code("firmware/app/Src/Mate.c")
    usart = (ROOT / "firmware/core/Src/usart.c").read_text(encoding="utf-8-sig")
    source += usart[usart.index("#define IMU229_MAX_FRAME_LEN"):
                    usart.index("void USART1_SetBaudRate_460800")]
    return source


def run_c(source, vcvars=None, name="test", strict=False, compiler=None,
          capture_output=False):
    tmp_dir = os.environ.get("ROV_TMP_DIR")
    if tmp_dir:
        Path(tmp_dir).mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=f"rov-{name}-", dir=tmp_dir or None) as temp:
        path = Path(temp)
        (path / "test.c").write_text(source, encoding="utf-8")
        exe = path / ("test.exe" if os.name == "nt" else "test")
        if vcvars is not None:
            flags = "/W4 /WX" if strict else "/W3"
            batch = path / "run.cmd"
            batch.write_text(
                f'@echo off\ncall "{Path(vcvars).resolve()}" >nul\n'
                'if errorlevel 1 exit /b 1\n'
                f'cl /nologo {flags} /std:c11 /utf-8 /TC test.c /Fe:test.exe\n'
                'if errorlevel 1 exit /b 1\ntest.exe\n', encoding="utf-8")
            return subprocess.run(
                ["cmd.exe", "/d", "/c", str(batch)],
                cwd=temp, check=True, text=True, capture_output=capture_output,
            )
        gcc = compiler or shutil.which("gcc")
        if not gcc:
            raise RuntimeError("gcc not found on PATH and --vcvars was not provided")
        cmd = [
            str(gcc),
            "-std=c11",
            "-Wall",
            "-Wextra",
            *(["-Werror"] if strict else []),
            "-finput-charset=UTF-8",
            "-fexec-charset=UTF-8",
            "-x",
            "c",
            "test.c",
            "-o",
            str(exe),
            "-lm",
        ]
        subprocess.run(cmd, cwd=temp, check=True)
        return subprocess.run(
            [str(exe)], cwd=temp, check=True, text=True, capture_output=capture_output,
        )
