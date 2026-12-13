import argparse
import math
import time

import serial

from rs485_protocol import describe_payload, read_frame


def main() -> None:
    parser = argparse.ArgumentParser(description="THVD1450 RS-485 frame monitor")
    parser.add_argument("--port", required=True, help="serial port, e.g. COM7")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=0.2)
    args = parser.parse_args()
    if args.baud <= 0:
        parser.error("--baud must be positive")
    if not math.isfinite(args.timeout) or args.timeout <= 0.0:
        parser.error("--timeout must be a finite positive value")

    with serial.Serial(args.port, args.baud, timeout=0.02) as port:
        port.reset_input_buffer()
        while True:
            payload = read_frame(port, args.timeout)
            if payload is not None:
                now = time.strftime("%H:%M:%S")
                print(f"[{now}] len={len(payload)} {describe_payload(payload)}")


if __name__ == "__main__":
    main()
