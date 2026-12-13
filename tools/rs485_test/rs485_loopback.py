import argparse
import math
import time

import serial

from rs485_protocol import (
    FLOAT_COUNT_MAX,
    build_float_payload,
    build_hex_payload,
    build_u32_payload,
    encode_frame,
    read_frame,
)


def validate_args(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    if args.baud <= 0:
        parser.error("--baud must be positive")
    if args.count < 0:
        parser.error("--count must be non-negative")
    if not math.isfinite(args.timeout) or args.timeout <= 0.0:
        parser.error("--timeout must be a finite positive value")
    if not math.isfinite(args.interval) or args.interval < 0.0:
        parser.error("--interval must be a finite non-negative value")
    if args.hex is not None and args.float is not None:
        parser.error("--hex and --float are mutually exclusive")
    if args.hex is not None:
        try:
            build_hex_payload(args.hex)
        except ValueError as exc:
            parser.error(str(exc))
    if args.float is not None and not 1 <= len(args.float) <= FLOAT_COUNT_MAX:
        parser.error("--float requires 1 to 4 values")
    if args.hex is None and args.float is None and args.count > 0x100000000:
        parser.error("index payload mode supports at most 4294967296 frames")


def build_payload(args: argparse.Namespace, index: int) -> bytes:
    if args.hex is not None:
        return build_hex_payload(args.hex)
    if args.float is not None:
        return build_float_payload(args.float)
    return build_u32_payload(index)


def main() -> None:
    parser = argparse.ArgumentParser(description="THVD1450 RS-485 loopback tester")
    parser.add_argument("--port", required=True, help="serial port, e.g. COM7")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--timeout", type=float, default=0.5)
    parser.add_argument("--interval", type=float, default=0.02)
    parser.add_argument("--hex", help="payload hex string, e.g. '01020304'")
    parser.add_argument("--float", type=float, nargs="*", help="1 to 4 float values")
    args = parser.parse_args()
    validate_args(parser, args)

    ok_count = 0
    timeout_count = 0
    mismatch_count = 0

    with serial.Serial(args.port, args.baud, timeout=0.02) as port:
        port.reset_input_buffer()
        port.reset_output_buffer()
        for index in range(args.count):
            payload = build_payload(args, index)
            port.write(encode_frame(payload))
            port.flush()

            echoed = read_frame(port, args.timeout)
            if echoed is None:
                timeout_count += 1
                print(f"[{index}] timeout")
            elif echoed != payload:
                mismatch_count += 1
                print(f"[{index}] mismatch tx={payload.hex()} rx={echoed.hex()}")
            else:
                ok_count += 1
                print(f"[{index}] ok payload={payload.hex()}")

            if args.interval > 0.0:
                time.sleep(args.interval)

    print(f"summary ok={ok_count} timeout={timeout_count} mismatch={mismatch_count}")


if __name__ == "__main__":
    main()
