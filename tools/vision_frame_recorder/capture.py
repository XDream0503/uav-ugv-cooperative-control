#!/usr/bin/env python3
"""Receive coreT3 MT9V03X frames over WiFi SPI (TCP) and record controllable video.

coreT3 cm_7_0 runs the SeekFree WiFi SPI module and streams images with the
逐飞助手 (seekfree_assistant) camera protocol. The board acts as a TCP *client*
and connects to this PC, so this tool acts as a TCP *server* the board dials in to.

Protocol on the wire (little-endian), produced by seekfree_assistant_camera_data_send():
  byte 0      head          0xAA
  byte 1      function      0x02 (camera)
  byte 2      camera_type   bits[7:5]=type(1=OV7725bin,2=MT9V03X,3=SCC8660)
                            bit4=no-image, bits[3:0]=boundary count
  byte 3      length        8 (protocol header size)
  byte 4..5   image_width   u16
  byte 6..7   image_height  u16
  then        image data    type=MT9V03X -> width*height bytes gray8 row-major
coreT3 sends no boundaries, so no dot packet follows. TCP is reliable/ordered,
so framing only needs head/function resync (the protocol carries no image CRC).
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import os
import select
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional

SEND_HEAD = 0xAA
CAMERA_FUNCTION = 0x02
CAMERA_DOT_FUNCTION = 0x03
CAMERA_HEADER_SIZE = 8
CAMERA_HEADER = struct.Struct("<BBBBHH")  # head, function, camera_type, length, width, height

# camera_type high bits -> bytes per pixel-ish size formula
CAM_TYPE_OV7725_BIN = 1
CAM_TYPE_MT9V03X = 2
CAM_TYPE_SCC8660 = 3

# Sanity bounds so a desync cannot allocate a huge phantom frame.
MAX_DIM = 1024
MAX_IMAGE_BYTES = 4 * 1024 * 1024

DEFAULT_HOST = "0.0.0.0"
DEFAULT_PORT = 8086
DEFAULT_VIDEO_FPS = 30.0


@dataclass(frozen=True)
class Frame:
    seq: int
    width: int
    height: int
    camera_type: int
    payload: bytes
    host_time: float


def image_bytes_for(camera_type: int, width: int, height: int) -> int:
    if camera_type == CAM_TYPE_OV7725_BIN:
        return width * height // 8
    if camera_type == CAM_TYPE_SCC8660:
        return width * height * 2
    # default / MT9V03X: 1 byte per pixel gray8
    return width * height


class SeekfreeCameraParser:
    """Streaming parser for the seekfree_assistant camera protocol over TCP."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.bytes_in = 0
        self.frames_ok = 0
        self.bad_header = 0
        self.skipped_boundary = 0
        self.resync_bytes = 0

    def feed(self, chunk: bytes) -> list[Frame]:
        if chunk:
            self.buffer.extend(chunk)
            self.bytes_in += len(chunk)
        frames: list[Frame] = []
        while True:
            idx = self.buffer.find(SEND_HEAD)
            if idx < 0:
                # No head byte at all; keep nothing.
                self.resync_bytes += len(self.buffer)
                self.buffer.clear()
                break
            if idx:
                del self.buffer[:idx]
                self.resync_bytes += idx
            if len(self.buffer) < CAMERA_HEADER_SIZE:
                break

            head, function, camera_type_byte, length, width, height = CAMERA_HEADER.unpack(
                self.buffer[:CAMERA_HEADER_SIZE]
            )
            if function != CAMERA_FUNCTION:
                # Not a camera header (could be a dot/oscilloscope frame we do not
                # record). Drop this head byte and resync.
                if function == CAMERA_DOT_FUNCTION:
                    self.skipped_boundary += 1
                del self.buffer[0]
                self.bad_header += 1
                self.resync_bytes += 1
                continue

            camera_type = (camera_type_byte >> 5) & 0x07
            no_image = (camera_type_byte >> 4) & 0x01
            boundary_num = camera_type_byte & 0x0F

            if not self._valid_header(head, length, camera_type, width, height):
                del self.buffer[0]
                self.bad_header += 1
                self.resync_bytes += 1
                continue

            image_size = 0 if no_image else image_bytes_for(camera_type, width, height)
            if image_size > MAX_IMAGE_BYTES:
                del self.buffer[0]
                self.bad_header += 1
                self.resync_bytes += 1
                continue

            total = CAMERA_HEADER_SIZE + image_size
            if len(self.buffer) < total:
                break  # wait for the rest of the image

            payload = bytes(self.buffer[CAMERA_HEADER_SIZE:total])
            del self.buffer[:total]

            if boundary_num:
                # coreT3 does not send boundaries; if some other firmware does, the
                # trailing dot packet is left in the stream and will be resynced away.
                self.skipped_boundary += 1

            if no_image:
                continue  # nothing to record for a boundary-only packet

            self.frames_ok += 1
            frames.append(Frame(
                seq=self.frames_ok,
                width=width,
                height=height,
                camera_type=camera_type,
                payload=payload,
                host_time=time.time(),
            ))
        return frames

    @staticmethod
    def _valid_header(head: int, length: int, camera_type: int, width: int, height: int) -> bool:
        if head != SEND_HEAD:
            return False
        if length != CAMERA_HEADER_SIZE:
            return False
        if camera_type not in (CAM_TYPE_OV7725_BIN, CAM_TYPE_MT9V03X, CAM_TYPE_SCC8660):
            return False
        if width < 1 or width > MAX_DIM or height < 1 or height > MAX_DIM:
            return False
        return True


class RecordingSession:
    def __init__(self, out_dir: Path, prefix: str, codec: str, fps: Optional[float], save_pgm: bool, no_video: bool) -> None:
        self.out_dir = out_dir
        self.prefix = prefix
        self.codec = codec
        self.fps = fps
        self.save_pgm = save_pgm
        self.no_video = no_video
        self.session_dir: Optional[Path] = None
        self.frame_dir: Optional[Path] = None
        self.writer = None
        self.csv_file = None
        self.csv_writer = None
        self.frame_count = 0

    @property
    def active(self) -> bool:
        return self.session_dir is not None

    def start(self, frame: Frame) -> None:
        if self.active:
            return
        stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
        self.session_dir = self.out_dir / f"{self.prefix}_{stamp}"
        self.session_dir.mkdir(parents=True, exist_ok=False)
        self.frame_dir = self.session_dir / "frames"
        if self.save_pgm:
            self.frame_dir.mkdir(parents=True, exist_ok=True)

        meta_path = self.session_dir / "frames.csv"
        self.csv_file = meta_path.open("w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(["host_time", "seq", "width", "height", "camera_type", "file"])
        (self.session_dir / "protocol.txt").write_text(
            "source=coreT3 WiFi SPI (seekfree_assistant camera protocol over TCP)\n"
            "header=8 bytes: head=0xAA function=0x02 camera_type length=8 width_u16 height_u16\n"
            "payload=raw gray8 row-major (MT9V03X)\n",
            encoding="utf-8",
        )

        if not self.no_video:
            cv2, np = import_cv2_np()
            video_path = self.session_dir / "capture.avi"
            video_fps = self.fps or DEFAULT_VIDEO_FPS
            fourcc = cv2.VideoWriter_fourcc(*self.codec[:4].ljust(4))
            self.writer = cv2.VideoWriter(str(video_path), fourcc, video_fps, (frame.width, frame.height), True)
            if not self.writer.isOpened():
                raise RuntimeError(f"cannot open video writer: {video_path}")
        self.frame_count = 0
        print(f"[REC] start {self.session_dir}")

    def stop(self) -> None:
        if not self.active:
            return
        if self.writer is not None:
            self.writer.release()
            self.writer = None
        if self.csv_file is not None:
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
        print(f"[REC] stop {self.session_dir}, frames={self.frame_count}")
        self.session_dir = None
        self.frame_dir = None
        self.frame_count = 0

    def write(self, frame: Frame) -> None:
        if not self.active:
            return
        file_name = ""
        if self.save_pgm and self.frame_dir is not None:
            file_name = f"frame_{frame.seq:08d}.pgm"
            write_pgm(self.frame_dir / file_name, frame)
        if self.writer is not None:
            cv2, np = import_cv2_np()
            gray = np.frombuffer(frame.payload, dtype=np.uint8).reshape((frame.height, frame.width))
            bgr = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            self.writer.write(bgr)
        if self.csv_writer is not None:
            self.csv_writer.writerow([
                f"{frame.host_time:.6f}", frame.seq, frame.width, frame.height, frame.camera_type, file_name,
            ])
        self.frame_count += 1


def import_cv2_np():
    import cv2
    import numpy as np
    return cv2, np


def write_pgm(path: Path, frame: Frame) -> None:
    with path.open("wb") as f:
        f.write(f"P5\n{frame.width} {frame.height}\n255\n".encode("ascii"))
        f.write(frame.payload)


def read_key(preview: bool) -> Optional[str]:
    if preview:
        cv2, _np = import_cv2_np()
        key = cv2.waitKey(1) & 0xFF
        if key == 255:
            return None
        return chr(key).lower()
    if os.name == "nt":
        import msvcrt
        if msvcrt.kbhit():
            ch = msvcrt.getwch()
            return ch.lower()
        return None
    dr, _dw, _de = select.select([sys.stdin], [], [], 0)
    if dr:
        return sys.stdin.read(1).lower()
    return None


def show_preview(frame: Frame) -> None:
    cv2, np = import_cv2_np()
    gray = np.frombuffer(frame.payload, dtype=np.uint8).reshape((frame.height, frame.width))
    cv2.imshow("coreT3 raw", gray)


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=DEFAULT_HOST, help="TCP listen address, default 0.0.0.0")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="TCP listen port, must match board target port (default 8086)")
    parser.add_argument("--out-dir", type=Path, default=Path("captures"), help="recording output directory")
    parser.add_argument("--prefix", default="coreT3", help="session directory prefix")
    parser.add_argument("--codec", default="MJPG", help="OpenCV AVI codec, default MJPG")
    parser.add_argument("--fps", type=float, default=None, help=f"video FPS, default {DEFAULT_VIDEO_FPS}")
    parser.add_argument("--preview", action="store_true", help="show live OpenCV preview")
    parser.add_argument("--record-on-start", action="store_true", help="start recording on first valid frame")
    parser.add_argument("--save-pgm", action="store_true", help="also save lossless PGM frames for simulation")
    parser.add_argument("--no-video", action="store_true", help="do not write AVI, useful with --save-pgm")
    parser.add_argument("--recv-size", type=int, default=65536, help="TCP recv chunk size")
    return parser


def main(argv: Optional[Iterable[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)

    args.out_dir.mkdir(parents=True, exist_ok=True)
    parser = SeekfreeCameraParser()
    recorder = RecordingSession(args.out_dir, args.prefix, args.codec, args.fps, args.save_pgm, args.no_video)
    record_pending = bool(args.record_on_start)
    last_frame: Optional[Frame] = None
    last_log = time.time()

    print(f"listen {args.host}:{args.port} (board connects here as TCP client)")
    print("keys: r=start/stop record, s=snapshot pgm, q=quit")

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((args.host, args.port))
        srv.listen(1)
        srv.settimeout(0.2)
        conn: Optional[socket.socket] = None
        peer = None
        try:
            while True:
                if conn is None:
                    try:
                        conn, peer = srv.accept()
                        conn.settimeout(0.05)
                        parser.buffer.clear()
                        print(f"[TCP] board connected: {peer}")
                    except socket.timeout:
                        conn = None
                else:
                    try:
                        chunk = conn.recv(args.recv_size)
                        if not chunk:
                            print(f"[TCP] board disconnected: {peer}")
                            conn.close()
                            conn = None
                            chunk = b""
                    except socket.timeout:
                        chunk = b""
                    for frame in parser.feed(chunk):
                        last_frame = frame
                        if args.preview:
                            show_preview(frame)
                        if record_pending and not recorder.active:
                            recorder.start(frame)
                            record_pending = False
                        recorder.write(frame)

                key = read_key(args.preview)
                if key == "q":
                    break
                if key == "r":
                    if recorder.active:
                        recorder.stop()
                        record_pending = False
                    elif last_frame is None:
                        print("[REC] waiting first frame")
                        record_pending = True
                    else:
                        recorder.start(last_frame)
                if key == "s":
                    if last_frame is None:
                        print("[SNAP] no frame yet")
                    else:
                        snap_dir = args.out_dir / "snapshots"
                        snap_dir.mkdir(parents=True, exist_ok=True)
                        path = snap_dir / f"snapshot_{last_frame.seq:08d}.pgm"
                        write_pgm(path, last_frame)
                        print(f"[SNAP] {path}")

                now = time.time()
                if now - last_log >= 1.0:
                    print(
                        f"ok={parser.frames_ok} bad_hdr={parser.bad_header} "
                        f"skip_boundary={parser.skipped_boundary} resync={parser.resync_bytes} "
                        f"buffered={len(parser.buffer)} rec={'on' if recorder.active else 'off'}"
                    )
                    last_log = now
        finally:
            recorder.stop()
            if conn is not None:
                conn.close()
            if args.preview:
                cv2, _np = import_cv2_np()
                cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
