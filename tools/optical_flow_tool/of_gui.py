"""优象光流模块上位机 —— 数据帧解析 + 方向映射辨别 GUI。

用途：把光流传感器输出的 flow_x / flow_y 与你手动移动传感器的真实物理方向对应起来，
辨别硬件的轴向与符号映射（哪个轴对应前后、哪个对应左右、正负方向）。

运行：
    pip install -r requirements.txt
    python of_gui.py

串口：默认 19200 8N1（模块上电即输出，无需初始化）。
"""
from __future__ import annotations

from queue import Empty, Queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Any, Optional

import serial
import serial.tools.list_ports

from of_protocol import FlowFrame, FlowFrameParser

PORT_READ_TIMEOUT_S = 0.02
QUEUE_POLL_MS = 30
FPS_WINDOW_S = 1.0
TRAIL_MAX = 400
CANVAS_SIZE = 360
ARROW_GAIN = 0.25  # 即时箭头像素增益（像素/flow 单位）


class OpticalFlowGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("优象光流模块上位机 — 方向映射辨别")
        self.root.geometry("960x600")

        self.port: Optional[serial.Serial] = None
        self.worker_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()
        self.events: "Queue[dict[str, Any]]" = Queue()
        self.parser = FlowFrameParser()

        # 累积位移（仅 valid 帧累加），用于轨迹绘制
        self.accum_x = 0.0
        self.accum_y = 0.0
        self.trail: list[tuple[float, float]] = []

        # 帧率统计（滑动窗口）
        self._fps_stamps: list[float] = []
        self.last_frame: Optional[FlowFrame] = None

        # 控件变量
        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="19200")
        self.status_var = tk.StringVar(value="未连接")
        self.fps_var = tk.StringVar(value="0.0")
        self.framecount_var = tk.StringVar(value="0")
        self.errcount_var = tk.StringVar(value="0")
        self.flowx_var = tk.StringVar(value="0")
        self.flowy_var = tk.StringVar(value="0")
        self.dt_var = tk.StringVar(value="0")
        self.dist_var = tk.StringVar(value="0")
        self.valid_var = tk.StringVar(value="-")
        self.invert_x_var = tk.BooleanVar(value=False)
        self.invert_y_var = tk.BooleanVar(value=False)
        self.swap_xy_var = tk.BooleanVar(value=False)
        self.serial_ports: dict[str, str] = {}

        self._build_ui()
        self.refresh_ports()
        self._poll_events()
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    # ---- UI 构建 ----
    def _build_ui(self) -> None:
        left = ttk.Frame(self.root, padding=10)
        left.pack(side=tk.LEFT, fill=tk.Y)
        right = ttk.Frame(self.root, padding=10)
        right.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self._build_conn(left)
        self._build_readout(left)
        self._build_mapping(left)
        self._build_canvas(right)

    def _build_conn(self, parent: ttk.Frame) -> None:
        box = ttk.LabelFrame(parent, text="串口连接", padding=8)
        box.pack(fill=tk.X, pady=(0, 8))

        ttk.Label(box, text="端口").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.port_combo = ttk.Combobox(
            box, textvariable=self.port_var, width=16, state="readonly"
        )
        self.port_combo.grid(row=0, column=1, sticky=tk.W, pady=2)
        ttk.Button(box, text="刷新", width=6, command=self.refresh_ports).grid(
            row=0, column=2, padx=4
        )

        ttk.Label(box, text="波特率").grid(row=1, column=0, sticky=tk.W, pady=2)
        ttk.Combobox(
            box,
            textvariable=self.baud_var,
            width=16,
            values=["19200", "9600", "38400", "57600", "115200"],
        ).grid(row=1, column=1, sticky=tk.W, pady=2)

        self.connect_btn = ttk.Button(box, text="连接", command=self.toggle_connect)
        self.connect_btn.grid(row=2, column=0, columnspan=2, sticky=tk.EW, pady=(6, 0))
        ttk.Button(box, text="清零轨迹", command=self.reset_trail).grid(
            row=2, column=2, padx=4, pady=(6, 0)
        )
        ttk.Label(box, textvariable=self.status_var, foreground="#0a0").grid(
            row=3, column=0, columnspan=3, sticky=tk.W, pady=(6, 0)
        )

    def _build_readout(self, parent: ttk.Frame) -> None:
        box = ttk.LabelFrame(parent, text="实时数据", padding=8)
        box.pack(fill=tk.X, pady=(0, 8))
        rows = [
            ("flow_x", self.flowx_var),
            ("flow_y", self.flowy_var),
            ("dt (us)", self.dt_var),
            ("dist (mm)", self.dist_var),
            ("valid", self.valid_var),
            ("帧率 (Hz)", self.fps_var),
            ("总帧数", self.framecount_var),
            ("校验错误", self.errcount_var),
        ]
        for i, (label, var) in enumerate(rows):
            ttk.Label(box, text=label).grid(row=i, column=0, sticky=tk.W, pady=1)
            ttk.Label(
                box, textvariable=var, font=("Consolas", 11, "bold"), width=12
            ).grid(row=i, column=1, sticky=tk.E, pady=1)

    def _build_mapping(self, parent: ttk.Frame) -> None:
        box = ttk.LabelFrame(parent, text="方向映射（仅影响显示）", padding=8)
        box.pack(fill=tk.X)
        ttk.Checkbutton(box, text="反转 X 符号", variable=self.invert_x_var).pack(
            anchor=tk.W
        )
        ttk.Checkbutton(box, text="反转 Y 符号", variable=self.invert_y_var).pack(
            anchor=tk.W
        )
        ttk.Checkbutton(box, text="交换 X/Y 轴", variable=self.swap_xy_var).pack(
            anchor=tk.W
        )
        ttk.Label(
            box,
            text="移动传感器，观察箭头/轨迹方向\n与真实运动是否一致，定出板端映射。",
            foreground="#666",
            justify=tk.LEFT,
        ).pack(anchor=tk.W, pady=(4, 0))

    def _build_canvas(self, parent: ttk.Frame) -> None:
        box = ttk.LabelFrame(parent, text="方向可视化", padding=8)
        box.pack(fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(
            box, width=CANVAS_SIZE, height=CANVAS_SIZE, bg="#101418", highlightthickness=0
        )
        self.canvas.pack(pady=4)
        legend = (
            "绿箭头 = 即时光流方向    青线 = 累积轨迹\n"
            "画布坐标：右=+X  上=+Y（屏幕约定，用映射开关对齐真实方向）"
        )
        ttk.Label(box, text=legend, foreground="#888", justify=tk.LEFT).pack(anchor=tk.W)
        self._draw_static()

    def _draw_static(self) -> None:
        c = self.canvas
        mid = CANVAS_SIZE / 2
        c.delete("axis")
        c.create_line(0, mid, CANVAS_SIZE, mid, fill="#2a3138", tags="axis")
        c.create_line(mid, 0, mid, CANVAS_SIZE, fill="#2a3138", tags="axis")
        c.create_text(
            CANVAS_SIZE - 14, mid - 10, text="+X", fill="#557", tags="axis"
        )
        c.create_text(mid + 14, 12, text="+Y", fill="#557", tags="axis")

    # ---- 串口 ----
    def refresh_ports(self) -> None:
        ports = serial.tools.list_ports.comports()
        self.serial_ports = {f"{p.device} ({p.description})": p.device for p in ports}
        labels = list(self.serial_ports.keys())
        self.port_combo["values"] = labels
        if labels and not self.port_var.get():
            self.port_combo.current(0)

    def _selected_device(self) -> Optional[str]:
        label = self.port_var.get()
        if label in self.serial_ports:
            return self.serial_ports[label]
        return label or None

    def toggle_connect(self) -> None:
        if self.port is not None:
            self.disconnect()
        else:
            self.connect()

    def connect(self) -> None:
        device = self._selected_device()
        if not device:
            messagebox.showwarning("提示", "请先选择串口端口")
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            messagebox.showerror("错误", "波特率必须是整数")
            return
        try:
            self.port = serial.Serial(
                device, baud, timeout=PORT_READ_TIMEOUT_S
            )
        except serial.SerialException as exc:
            messagebox.showerror("打开串口失败", str(exc))
            self.port = None
            return
        self.parser = FlowFrameParser()
        self.stop_event.clear()
        self.worker_thread = threading.Thread(target=self._worker, daemon=True)
        self.worker_thread.start()
        self.connect_btn.config(text="断开")
        self.status_var.set(f"已连接 {device} @ {baud}")

    def disconnect(self) -> None:
        self.stop_event.set()
        if self.worker_thread is not None:
            self.worker_thread.join(timeout=1.0)
            self.worker_thread = None
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass
            self.port = None
        self.connect_btn.config(text="连接")
        self.status_var.set("未连接")

    def _worker(self) -> None:
        """后台线程：持续读串口字节，解析成帧后投递到事件队列。"""
        assert self.port is not None
        while not self.stop_event.is_set():
            try:
                data = self.port.read(64)
            except serial.SerialException as exc:
                self.events.put({"type": "error", "msg": str(exc)})
                break
            if not data:
                continue
            for frame in self.parser.feed(data):
                self.events.put({"type": "frame", "frame": frame})

    # ---- 事件轮询（主线程）----
    def _poll_events(self) -> None:
        dirty = False
        try:
            while True:
                ev = self.events.get_nowait()
                if ev["type"] == "frame":
                    self._on_frame(ev["frame"])
                    dirty = True
                elif ev["type"] == "error":
                    self.status_var.set(f"串口错误：{ev['msg']}")
                    self.disconnect()
        except Empty:
            pass
        if dirty:
            self._update_readout()
            self._redraw()
        self._update_fps()
        self.root.after(QUEUE_POLL_MS, self._poll_events)

    def _on_frame(self, frame: FlowFrame) -> None:
        self.last_frame = frame
        self._fps_stamps.append(time.monotonic())
        if frame.valid:
            mx, my = self._map_flow(frame.flow_x, frame.flow_y)
            self.accum_x += mx
            self.accum_y += my
            self.trail.append((self.accum_x, self.accum_y))
            if len(self.trail) > TRAIL_MAX:
                self.trail.pop(0)

    def _map_flow(self, fx: int, fy: int) -> tuple[float, float]:
        """应用显示映射（反转/交换），不改原始数据。"""
        x, y = float(fx), float(fy)
        if self.swap_xy_var.get():
            x, y = y, x
        if self.invert_x_var.get():
            x = -x
        if self.invert_y_var.get():
            y = -y
        return x, y

    def _update_readout(self) -> None:
        f = self.last_frame
        if f is None:
            return
        self.flowx_var.set(f"{f.flow_x:+d}")
        self.flowy_var.set(f"{f.flow_y:+d}")
        self.dt_var.set(str(f.dt_us))
        self.dist_var.set(str(f.dist_mm))
        self.valid_var.set("有效" if f.valid else f"无效({f.valid_raw:#04x})")
        self.framecount_var.set(str(self.parser.frame_count))
        self.errcount_var.set(str(self.parser.error_count))

    def _update_fps(self) -> None:
        now = time.monotonic()
        cutoff = now - FPS_WINDOW_S
        self._fps_stamps = [t for t in self._fps_stamps if t >= cutoff]
        self.fps_var.set(f"{len(self._fps_stamps) / FPS_WINDOW_S:.1f}")

    # ---- 绘制 ----
    def _redraw(self) -> None:
        c = self.canvas
        mid = CANVAS_SIZE / 2
        c.delete("dyn")

        # 累积轨迹（自适应缩放到画布内）
        if len(self.trail) >= 2:
            span = max(
                (abs(px) for px, _ in self.trail), default=1.0
            )
            span = max(span, max((abs(py) for _, py in self.trail), default=1.0), 1.0)
            scale = (mid - 16) / span
            pts: list[float] = []
            for px, py in self.trail:
                pts.append(mid + px * scale)
                pts.append(mid - py * scale)  # 屏幕 y 向下，翻转使 +Y 朝上
            c.create_line(*pts, fill="#1fb6c9", width=2, tags="dyn")
            lx, ly = pts[-2], pts[-1]
            c.create_oval(lx - 4, ly - 4, lx + 4, ly + 4, fill="#1fb6c9", tags="dyn")

        # 即时方向箭头
        f = self.last_frame
        if f is not None and f.valid:
            mx, my = self._map_flow(f.flow_x, f.flow_y)
            ex = mid + mx * ARROW_GAIN
            ey = mid - my * ARROW_GAIN
            ex = max(6, min(CANVAS_SIZE - 6, ex))
            ey = max(6, min(CANVAS_SIZE - 6, ey))
            c.create_line(
                mid, mid, ex, ey, fill="#3cff7a", width=3, arrow=tk.LAST, tags="dyn"
            )

    def reset_trail(self) -> None:
        self.accum_x = 0.0
        self.accum_y = 0.0
        self.trail.clear()
        self._redraw()

    def close(self) -> None:
        self.disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    OpticalFlowGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
