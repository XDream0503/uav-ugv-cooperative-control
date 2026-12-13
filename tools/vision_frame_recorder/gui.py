#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tk GUI for receiving and recording coreT3 WiFi SPI (seekfree) image frames.

The board runs the SeekFree WiFi SPI module as a TCP client and dials into this
PC, so the GUI opens a TCP server (default 0.0.0.0:8086) and records what the
board streams with the seekfree_assistant camera protocol.
"""

from __future__ import annotations

import base64
import queue
import socket
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk
from typing import Optional

from capture import (
    DEFAULT_HOST,
    DEFAULT_PORT,
    Frame,
    RecordingSession,
    SeekfreeCameraParser,
    import_cv2_np,
    write_pgm,
)

DEFAULT_OUT_DIR = "captures"
DEFAULT_PREFIX = "coreT3"
DEFAULT_CODEC = "MJPG"
RECV_SIZE = 65536


class TcpServerWorker(threading.Thread):
    """Listen for the board's TCP connection and stream parsed frames to the UI."""

    def __init__(self, host: str, port: int, events: "queue.Queue[tuple]") -> None:
        super().__init__(daemon=True)
        self.host = host
        self.port = port
        self.events = events
        self.stop_event = threading.Event()
        self.parser = SeekfreeCameraParser()

    def stop(self) -> None:
        self.stop_event.set()

    def run(self) -> None:
        last_stats = 0.0
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as srv:
                srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                srv.bind((self.host, self.port))
                srv.listen(1)
                srv.settimeout(0.3)
                self.events.put(("listening", self.host, self.port))
                conn: Optional[socket.socket] = None
                while not self.stop_event.is_set():
                    if conn is None:
                        try:
                            conn, peer = srv.accept()
                            conn.settimeout(0.1)
                            self.parser.buffer.clear()
                            self.events.put(("connected", peer))
                        except socket.timeout:
                            continue
                    try:
                        chunk = conn.recv(RECV_SIZE)
                        if not chunk:
                            conn.close()
                            conn = None
                            self.events.put(("peer_closed", None))
                            continue
                    except socket.timeout:
                        chunk = b""
                    for frame in self.parser.feed(chunk):
                        self.events.put(("frame", frame))
                    now = time.time()
                    if now - last_stats >= 0.25:
                        self.events.put(("stats", self._stats()))
                        last_stats = now
                if conn is not None:
                    conn.close()
        except Exception as exc:
            self.events.put(("error", str(exc)))
        finally:
            self.events.put(("stopped", self._stats()))

    def _stats(self) -> dict[str, int]:
        return {
            "ok": self.parser.frames_ok,
            "bad_header": self.parser.bad_header,
            "skip_boundary": self.parser.skipped_boundary,
            "resync": self.parser.resync_bytes,
            "buffered": len(self.parser.buffer),
            "bytes_in": self.parser.bytes_in,
        }


class RecorderGui(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("coreT3 图像录制上位机 (WiFi SPI / TCP)")
        self.geometry("980x680")
        self.minsize(860, 560)

        self.events: "queue.Queue[tuple]" = queue.Queue()
        self.worker: Optional[TcpServerWorker] = None
        self.recorder: Optional[RecordingSession] = None
        self.record_pending = False
        self.last_frame: Optional[Frame] = None
        self.preview_photo: Optional[tk.PhotoImage] = None
        self.last_ui_fps_time = time.time()
        self.ui_frames = 0
        self.ui_fps = 0

        self.host_var = tk.StringVar(value=DEFAULT_HOST)
        self.port_var = tk.StringVar(value=str(DEFAULT_PORT))
        self.out_dir_var = tk.StringVar(value=DEFAULT_OUT_DIR)
        self.prefix_var = tk.StringVar(value=DEFAULT_PREFIX)
        self.codec_var = tk.StringVar(value=DEFAULT_CODEC)
        self.fps_var = tk.StringVar(value="")
        self.save_pgm_var = tk.BooleanVar(value=True)
        self.no_video_var = tk.BooleanVar(value=False)
        self.status_var = tk.StringVar(value="未监听")
        self.frame_var = tk.StringVar(value="seq=- size=-")
        self.stats_var = tk.StringVar(value="ok=0 bad_hdr=0 skip=0 resync=0 buffered=0")
        self.record_var = tk.StringVar(value="未录制")

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(30, self.poll_events)

    def _build_ui(self) -> None:
        root = ttk.Frame(self, padding=10)
        root.pack(fill=tk.BOTH, expand=True)

        conn = ttk.LabelFrame(root, text="TCP 监听 (板端作为 TCP 客户端接入)", padding=10)
        conn.pack(fill=tk.X)
        conn.columnconfigure(1, weight=1)

        ttk.Label(conn, text="监听地址").grid(row=0, column=0, sticky=tk.W)
        ttk.Entry(conn, textvariable=self.host_var, width=18).grid(row=0, column=1, sticky=tk.W, padx=(8, 8))
        ttk.Label(conn, text="端口").grid(row=0, column=2, sticky=tk.W)
        ttk.Entry(conn, textvariable=self.port_var, width=10).grid(row=0, column=3, padx=(8, 8))
        self.connect_btn = ttk.Button(conn, text="启动监听", command=self.start_listen)
        self.connect_btn.grid(row=0, column=4, padx=(0, 8))
        self.disconnect_btn = ttk.Button(conn, text="停止监听", command=self.stop_listen, state=tk.DISABLED)
        self.disconnect_btn.grid(row=0, column=5)

        rec = ttk.LabelFrame(root, text="录制设置", padding=10)
        rec.pack(fill=tk.X, pady=(10, 0))
        rec.columnconfigure(1, weight=1)
        ttk.Label(rec, text="输出目录").grid(row=0, column=0, sticky=tk.W)
        ttk.Entry(rec, textvariable=self.out_dir_var).grid(row=0, column=1, sticky=tk.EW, padx=(8, 8))
        ttk.Button(rec, text="选择", command=self.browse_out_dir).grid(row=0, column=2, padx=(0, 8))
        ttk.Label(rec, text="前缀").grid(row=0, column=3, sticky=tk.W)
        ttk.Entry(rec, textvariable=self.prefix_var, width=12).grid(row=0, column=4, padx=(8, 8))
        self.record_btn = ttk.Button(rec, text="开始录制", command=self.toggle_recording)
        self.record_btn.grid(row=0, column=5, padx=(0, 8))
        ttk.Button(rec, text="保存单帧", command=self.save_snapshot).grid(row=0, column=6)

        ttk.Label(rec, text="Codec").grid(row=1, column=0, sticky=tk.W, pady=(8, 0))
        ttk.Entry(rec, textvariable=self.codec_var, width=8).grid(row=1, column=1, sticky=tk.W, padx=(8, 8), pady=(8, 0))
        ttk.Label(rec, text="视频 FPS(空=默认30)").grid(row=1, column=1, sticky=tk.E, padx=(8, 120), pady=(8, 0))
        ttk.Entry(rec, textvariable=self.fps_var, width=10).grid(row=1, column=1, sticky=tk.E, padx=(8, 8), pady=(8, 0))
        ttk.Checkbutton(rec, text="保存无损 PGM", variable=self.save_pgm_var).grid(row=1, column=3, columnspan=2, sticky=tk.W, pady=(8, 0))
        ttk.Checkbutton(rec, text="不写视频", variable=self.no_video_var).grid(row=1, column=5, columnspan=2, sticky=tk.W, pady=(8, 0))

        main = ttk.Frame(root)
        main.pack(fill=tk.BOTH, expand=True, pady=(10, 0))
        main.columnconfigure(0, weight=3)
        main.columnconfigure(1, weight=1)
        main.rowconfigure(0, weight=1)

        preview_box = ttk.LabelFrame(main, text="实时预览", padding=10)
        preview_box.grid(row=0, column=0, sticky=tk.NSEW, padx=(0, 10))
        preview_box.rowconfigure(0, weight=1)
        preview_box.columnconfigure(0, weight=1)
        self.preview_label = ttk.Label(preview_box, text="等待图像帧", anchor=tk.CENTER)
        self.preview_label.grid(row=0, column=0, sticky=tk.NSEW)

        side = ttk.LabelFrame(main, text="状态", padding=10)
        side.grid(row=0, column=1, sticky=tk.NSEW)
        side.columnconfigure(0, weight=1)
        ttk.Label(side, textvariable=self.status_var, font=("Segoe UI", 11, "bold")).grid(row=0, column=0, sticky=tk.W)
        ttk.Separator(side).grid(row=1, column=0, sticky=tk.EW, pady=8)
        ttk.Label(side, textvariable=self.record_var).grid(row=2, column=0, sticky=tk.W)
        ttk.Label(side, textvariable=self.frame_var).grid(row=3, column=0, sticky=tk.W, pady=(8, 0))
        ttk.Label(side, textvariable=self.stats_var, wraplength=260).grid(row=4, column=0, sticky=tk.W, pady=(8, 0))
        ttk.Separator(side).grid(row=5, column=0, sticky=tk.EW, pady=8)
        ttk.Label(side, text="操作").grid(row=6, column=0, sticky=tk.W)
        ttk.Label(side, text="1. 设监听端口(默认8086)\n2. 启动监听\n3. 上电板端连入后看到图像\n4. 开始/停止录制", justify=tk.LEFT).grid(row=7, column=0, sticky=tk.W, pady=(4, 0))

        log_box = ttk.LabelFrame(root, text="日志", padding=6)
        log_box.pack(fill=tk.X, pady=(10, 0))
        self.log_text = tk.Text(log_box, height=5, wrap=tk.WORD)
        self.log_text.pack(fill=tk.X)
        self.log_text.configure(state=tk.DISABLED)

    def browse_out_dir(self) -> None:
        path = filedialog.askdirectory(initialdir=self.out_dir_var.get() or ".")
        if path:
            self.out_dir_var.set(path)

    def start_listen(self) -> None:
        if self.worker is not None:
            return
        host = self.host_var.get().strip() or DEFAULT_HOST
        try:
            port = int(self.port_var.get())
            if not (0 < port < 65536):
                raise ValueError
        except ValueError:
            messagebox.showerror("端口错误", "端口必须是 1..65535 的整数。")
            return

        self.worker = TcpServerWorker(host, port, self.events)
        self.worker.start()
        self.connect_btn.configure(state=tk.DISABLED)
        self.disconnect_btn.configure(state=tk.NORMAL)
        self.status_var.set(f"监听中 {host}:{port}")
        self.log(f"启动监听 {host}:{port}")

    def stop_listen(self) -> None:
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self.stop_recording()
        self.connect_btn.configure(state=tk.NORMAL)
        self.disconnect_btn.configure(state=tk.DISABLED)
        self.status_var.set("已停止")
        self.log("停止监听")

    def toggle_recording(self) -> None:
        if self.recorder is not None and self.recorder.active:
            self.stop_recording()
            return
        if self.last_frame is None:
            self.record_pending = True
            self.record_var.set("等待首帧后开始录制")
            self.log("等待首帧后开始录制")
            return
        self.start_recording(self.last_frame)

    def start_recording(self, frame: Frame) -> None:
        try:
            fps_text = self.fps_var.get().strip()
            fps = float(fps_text) if fps_text else None
            if fps is not None and fps <= 0:
                raise ValueError("FPS must be > 0")
            recorder = RecordingSession(
                out_dir=Path(self.out_dir_var.get() or DEFAULT_OUT_DIR),
                prefix=self.prefix_var.get().strip() or DEFAULT_PREFIX,
                codec=self.codec_var.get().strip() or DEFAULT_CODEC,
                fps=fps,
                save_pgm=self.save_pgm_var.get(),
                no_video=self.no_video_var.get(),
            )
            recorder.start(frame)
            self.recorder = recorder
            self.record_pending = False
            self.record_btn.configure(text="停止录制")
            self.record_var.set(f"录制中: {recorder.session_dir}")
            self.log(f"开始录制: {recorder.session_dir}")
        except Exception as exc:
            self.record_pending = False
            messagebox.showerror("无法开始录制", str(exc))
            self.log(f"录制启动失败: {exc}")

    def stop_recording(self) -> None:
        self.record_pending = False
        if self.recorder is not None and self.recorder.active:
            session_dir = self.recorder.session_dir
            self.recorder.stop()
            self.log(f"停止录制: {session_dir}")
        self.recorder = None
        self.record_btn.configure(text="开始录制")
        self.record_var.set("未录制")

    def save_snapshot(self) -> None:
        if self.last_frame is None:
            messagebox.showinfo("没有图像", "还没有收到有效帧。")
            return
        snap_dir = Path(self.out_dir_var.get() or DEFAULT_OUT_DIR) / "snapshots"
        snap_dir.mkdir(parents=True, exist_ok=True)
        path = snap_dir / f"snapshot_{self.last_frame.seq:08d}.pgm"
        write_pgm(path, self.last_frame)
        self.log(f"保存单帧: {path}")

    def poll_events(self) -> None:
        try:
            while True:
                event = self.events.get_nowait()
                self.handle_event(event)
        except queue.Empty:
            pass
        self.after(30, self.poll_events)

    def handle_event(self, event: tuple) -> None:
        kind = event[0]
        if kind == "listening":
            _kind, host, port = event
            self.status_var.set(f"监听中 {host}:{port}")
            self.log(f"已监听: {host}:{port}，等待板端接入")
        elif kind == "connected":
            self.status_var.set(f"板端已接入 {event[1]}")
            self.log(f"板端接入: {event[1]}")
        elif kind == "peer_closed":
            self.status_var.set("板端断开，继续监听")
            self.log("板端断开，继续监听")
        elif kind == "stopped":
            self.worker = None
            self.connect_btn.configure(state=tk.NORMAL)
            self.disconnect_btn.configure(state=tk.DISABLED)
            self.status_var.set("已停止")
            self.update_stats(event[1])
        elif kind == "error":
            self.worker = None
            self.connect_btn.configure(state=tk.NORMAL)
            self.disconnect_btn.configure(state=tk.DISABLED)
            self.status_var.set("监听错误")
            self.log(f"监听错误: {event[1]}")
            messagebox.showerror("监听错误", event[1])
        elif kind == "stats":
            self.update_stats(event[1])
        elif kind == "frame":
            frame = event[1]
            self.last_frame = frame
            self.ui_frames += 1
            now = time.time()
            if now - self.last_ui_fps_time >= 1.0:
                self.ui_fps = self.ui_frames
                self.ui_frames = 0
                self.last_ui_fps_time = now
            self.frame_var.set(f"seq={frame.seq} size={frame.width}x{frame.height} ui_fps={self.ui_fps}")
            self.update_preview(frame)
            if self.record_pending and (self.recorder is None or not self.recorder.active):
                self.start_recording(frame)
            if self.recorder is not None and self.recorder.active:
                try:
                    self.recorder.write(frame)
                except Exception as exc:
                    self.stop_recording()
                    messagebox.showerror("录制错误", str(exc))
                    self.log(f"录制错误: {exc}")

    def update_stats(self, stats: dict[str, int]) -> None:
        self.stats_var.set(
            f"ok={stats['ok']} bad_hdr={stats['bad_header']} skip={stats['skip_boundary']} "
            f"resync={stats['resync']} buffered={stats['buffered']} bytes={stats['bytes_in']}"
        )

    def update_preview(self, frame: Frame) -> None:
        try:
            cv2, np = import_cv2_np()
            gray = np.frombuffer(frame.payload, dtype=np.uint8).reshape((frame.height, frame.width))
            scale = max(1, min(4, 720 // max(1, frame.width), 430 // max(1, frame.height)))
            if scale > 1:
                gray = cv2.resize(gray, (frame.width * scale, frame.height * scale), interpolation=cv2.INTER_NEAREST)
            ok, png = cv2.imencode(".png", gray)
            if not ok:
                return
            data = base64.b64encode(png.tobytes())
            self.preview_photo = tk.PhotoImage(data=data)
            self.preview_label.configure(image=self.preview_photo, text="")
        except Exception as exc:
            self.preview_label.configure(text=f"预览失败: {exc}", image="")

    def log(self, message: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state=tk.NORMAL)
        self.log_text.insert(tk.END, f"[{stamp}] {message}\n")
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    def on_close(self) -> None:
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self.stop_recording()
        self.destroy()


def main() -> int:
    app = RecorderGui()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
