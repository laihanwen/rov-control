"""Exercise production RC, UART callbacks and control cycle with synthetic input.

Usage:
  python tests/test_yaw_receiver.py
  python tests/test_yaw_receiver.py --gcc path/to/gcc
  python tests/test_yaw_receiver.py --vcvars path/to/vcvars64.bat
Hardware is stubbed; this cannot establish the cause of an observed vehicle jerk.
"""

import argparse
from pathlib import Path
from firmware_host import control_source, run_c


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--vcvars", type=Path, default=None)
    parser.add_argument("--gcc", type=str, default=None)
    args = parser.parse_args()
    tests = Path(__file__).with_name("yaw_receiver_cases.c").read_text(encoding="utf-8")
    run_c(control_source(include_telemetry=True) + tests, vcvars=args.vcvars, name="yaw-receiver", compiler=args.gcc)


if __name__ == "__main__":
    main()
