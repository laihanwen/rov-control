#!/usr/bin/env python3
"""Print received relative attitude as JSON lines. Does not transmit commands."""
import argparse
import json
import sys
import time
from auv_telemetry import Decoder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyUSB0',
                        help='Serial device (e.g. /dev/ttyUSB0 or Orange Pi 5 Max 40-pin /dev/ttyS*)')
    parser.add_argument('--baud', type=int, default=9600)
    parser.add_argument('--stale-seconds', type=float, default=1.0)
    args = parser.parse_args()
    if args.stale_seconds <= 0:
        parser.error('--stale-seconds must be positive')
    import serial
    decoder = Decoder()
    last_received = time.monotonic()
    stale_reported = False
    try:
        with serial.Serial(args.port, args.baud, timeout=0.1,
                           bytesize=8, parity='N', stopbits=1,
                           xonxoff=False, rtscts=False, dsrdtr=False,
                           exclusive=True) as port:
            while True:
                for attitude in decoder.feed(port.read(256)):
                    last_received = time.monotonic()
                    stale_reported = False
                    print(json.dumps(attitude.to_dict(), allow_nan=False), flush=True)
                if time.monotonic() - last_received > args.stale_seconds and not stale_reported:
                    print('Telemetry stale: no valid attitude received; do not reuse old data as fresh.',
                          file=sys.stderr, flush=True)
                    stale_reported = True
    except KeyboardInterrupt:
        return 0
    except serial.SerialException as exc:
        print(f'Serial error: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
