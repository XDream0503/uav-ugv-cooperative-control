#!/usr/bin/env python3
"""Raw TCP diagnostic for the coreT3 WiFi SPI stream.

Listens like the recorder, but instead of rendering it prints exactly what the
board sends: bytes/sec, a hex dump of the first bytes, and any seekfree camera
header (0xAA 0x02 ... width height) it can locate. Use this to isolate whether
"connected but black" is a no-data problem (board side) or a parse problem (PC side).

Run (Windows):  python tcp_probe.py            # port 8086
                python tcp_probe.py 8086
"""

from __future__ import annotations

import socket
import sys
import time

from capture import SeekfreeCameraParser


def main() -> int:
    host = "0.0.0.0"
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8086

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    print(f"[probe] listening {host}:{port} — power the board now (Ctrl+C to quit)")

    conn, peer = srv.accept()
    print(f"[probe] TCP connected from {peer}")
    conn.settimeout(1.0)

    parser = SeekfreeCameraParser()
    total = 0
    window = 0
    dumped = False
    t = time.time()
    try:
        while True:
            try:
                chunk = conn.recv(65536)
                if not chunk:
                    print("[probe] board closed the connection")
                    break
            except socket.timeout:
                chunk = b""

            if chunk:
                total += len(chunk)
                window += len(chunk)
                if not dumped:
                    print(f"[probe] first {min(48, len(chunk))} bytes: {chunk[:48].hex(' ')}")
                    print("[probe] expect it to start with 'aa 02 40 08 bc 00 78 00' (=MT9V03X 188x120)")
                    dumped = True
                for f in parser.feed(chunk):
                    print(f"[probe] FRAME seq={f.seq} {f.width}x{f.height} type={f.camera_type} payload={len(f.payload)}")

            now = time.time()
            if now - t >= 1.0:
                print(
                    f"[probe] bytes/s={window} total={total} ok={parser.frames_ok} "
                    f"bad_hdr={parser.bad_header} resync={parser.resync_bytes} buffered={len(parser.buffer)}"
                )
                window = 0
                t = now
    except KeyboardInterrupt:
        print("\n[probe] quit")
    finally:
        conn.close()
        srv.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
