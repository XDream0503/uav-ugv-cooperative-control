from queue import Empty, Queue
import math
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Any, Optional

import serial
import serial.tools.list_ports

from rs485_protocol import (
    build_float_payload,
    build_hex_payload,
    build_u32_payload,
    describe_payload,
    encode_frame,
    parse_float_values,
    read_frame,
)

LOG_LINE_MAX = 2000
PORT_READ_TIMEOUT_S = 0.02
QUEUE_POLL_MS = 50


class Rs485GuiApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("THVD1450 RS-485 上位机")
        self.root.geometry("980x680")

        self.port: Optional[serial.Serial] = None
        self.worker_thread: Optional[threading.Thread] = None
        self.stop_event = threading.Event()
        self.task_id = 0
        self.events: Queue[dict[str, Any]] = Queue()
        self.task_mode = "idle"
        self.stats = {"tx": 0, "rx": 0, "ok": 0, "timeout": 0, "mismatch": 0}
        self.serial_ports: dict[str, str] = {}

        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")
        self.timeout_var = tk.StringVar(value="0.5")
        self.interval_var = tk.StringVar(value="0.02")
        self.payload_mode_var = tk.StringVar(value="u32")
        self.hex_var = tk.StringVar(value="01020304")
        self.float_var = tk.StringVar(value="1.0, 2.0, 3.0, 4.0")
        self.u32_var = tk.StringVar(value="0")
        self.count_var = tk.StringVar(value="100")
        self.auto_scroll_var = tk.BooleanVar(value=True)
        self.status_var = tk.StringVar(value="未连接")
        self.progress_var = tk.DoubleVar(value=0.0)
        self.progress_label_var = tk.StringVar(value="0 / 0")
        self.stat_vars = {name: tk.StringVar(value="0") for name in self.stats}

        self._build_ui()
        self.refresh_ports()
        self._poll_events()
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(4, weight=1)

        self._build_connection_frame()
        self._build_payload_frame()
        self._build_test_frame()
        self._build_stats_frame()
        self._build_log_frame()
        self._build_status_frame()
        self._update_controls()

    def _build_connection_frame(self) -> None:
        frame = ttk.LabelFrame(self.root, text="串口连接")
        frame.grid(row=0, column=0, sticky="ew", padx=8, pady=(8, 4))
        frame.columnconfigure(1, weight=1)

        ttk.Label(frame, text="串口").grid(row=0, column=0, padx=4, pady=6)
        self.port_combo = ttk.Combobox(frame, textvariable=self.port_var, state="readonly", width=38)
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=4, pady=6)
        ttk.Button(frame, text="刷新", command=self.refresh_ports).grid(row=0, column=2, padx=4, pady=6)

        ttk.Label(frame, text="波特率").grid(row=0, column=3, padx=4, pady=6)
        self.baud_combo = ttk.Combobox(
            frame,
            textvariable=self.baud_var,
            values=("9600", "57600", "115200", "230400", "460800", "921600"),
            width=10,
        )
        self.baud_combo.grid(row=0, column=4, padx=4, pady=6)

        ttk.Label(frame, text="超时(s)").grid(row=0, column=5, padx=4, pady=6)
        ttk.Entry(frame, textvariable=self.timeout_var, width=8).grid(row=0, column=6, padx=4, pady=6)

        self.connect_button = ttk.Button(frame, text="连接", command=self.connect)
        self.connect_button.grid(row=0, column=7, padx=4, pady=6)
        self.disconnect_button = ttk.Button(frame, text="断开", command=self.disconnect)
        self.disconnect_button.grid(row=0, column=8, padx=4, pady=6)

    def _build_payload_frame(self) -> None:
        frame = ttk.LabelFrame(self.root, text="发送 Payload")
        frame.grid(row=1, column=0, sticky="ew", padx=8, pady=4)
        frame.columnconfigure(2, weight=1)

        ttk.Radiobutton(frame, text="U32", value="u32", variable=self.payload_mode_var).grid(row=0, column=0, padx=4)
        ttk.Entry(frame, textvariable=self.u32_var, width=14).grid(row=0, column=1, padx=4, pady=6)

        ttk.Radiobutton(frame, text="HEX", value="hex", variable=self.payload_mode_var).grid(row=0, column=2, sticky="e", padx=4)
        ttk.Entry(frame, textvariable=self.hex_var).grid(row=0, column=3, sticky="ew", padx=4, pady=6)

        ttk.Radiobutton(frame, text="Float", value="float", variable=self.payload_mode_var).grid(row=0, column=4, padx=4)
        ttk.Entry(frame, textvariable=self.float_var, width=28).grid(row=0, column=5, padx=4, pady=6)

        self.send_button = ttk.Button(frame, text="发送一次并等待回显", command=self.send_once)
        self.send_button.grid(row=0, column=6, padx=4, pady=6)

    def _build_test_frame(self) -> None:
        frame = ttk.LabelFrame(self.root, text="测试模式")
        frame.grid(row=2, column=0, sticky="ew", padx=8, pady=4)
        frame.columnconfigure(8, weight=1)

        ttk.Label(frame, text="Count").grid(row=0, column=0, padx=4, pady=6)
        ttk.Entry(frame, textvariable=self.count_var, width=8).grid(row=0, column=1, padx=4, pady=6)
        ttk.Label(frame, text="Interval(s)").grid(row=0, column=2, padx=4, pady=6)
        ttk.Entry(frame, textvariable=self.interval_var, width=8).grid(row=0, column=3, padx=4, pady=6)

        self.loopback_button = ttk.Button(frame, text="开始 Loopback", command=self.start_loopback)
        self.loopback_button.grid(row=0, column=4, padx=4, pady=6)
        self.monitor_button = ttk.Button(frame, text="开始 Monitor", command=self.start_monitor)
        self.monitor_button.grid(row=0, column=5, padx=4, pady=6)
        self.stop_button = ttk.Button(frame, text="停止", command=self.stop_task)
        self.stop_button.grid(row=0, column=6, padx=4, pady=6)
        ttk.Button(frame, text="清空统计", command=self.clear_stats).grid(row=0, column=7, padx=4, pady=6)

        self.progress = ttk.Progressbar(frame, variable=self.progress_var, maximum=100.0)
        self.progress.grid(row=0, column=8, sticky="ew", padx=4, pady=6)
        ttk.Label(frame, textvariable=self.progress_label_var, width=12).grid(row=0, column=9, padx=4, pady=6)

    def _build_stats_frame(self) -> None:
        frame = ttk.LabelFrame(self.root, text="统计")
        frame.grid(row=3, column=0, sticky="ew", padx=8, pady=4)

        for column, name in enumerate(("tx", "rx", "ok", "timeout", "mismatch")):
            ttk.Label(frame, text=name.upper()).grid(row=0, column=column * 2, padx=(8, 2), pady=6)
            ttk.Label(frame, textvariable=self.stat_vars[name], width=8).grid(row=0, column=column * 2 + 1, padx=(2, 8), pady=6)

        ttk.Checkbutton(frame, text="自动滚动", variable=self.auto_scroll_var).grid(row=0, column=10, padx=8, pady=6)
        ttk.Button(frame, text="清空日志", command=self.clear_log).grid(row=0, column=11, padx=8, pady=6)

    def _build_log_frame(self) -> None:
        frame = ttk.LabelFrame(self.root, text="日志")
        frame.grid(row=4, column=0, sticky="nsew", padx=8, pady=4)
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(0, weight=1)

        self.log_text = tk.Text(frame, height=20, wrap="none")
        self.log_text.grid(row=0, column=0, sticky="nsew")
        y_scroll = ttk.Scrollbar(frame, orient="vertical", command=self.log_text.yview)
        y_scroll.grid(row=0, column=1, sticky="ns")
        x_scroll = ttk.Scrollbar(frame, orient="horizontal", command=self.log_text.xview)
        x_scroll.grid(row=1, column=0, sticky="ew")
        self.log_text.configure(yscrollcommand=y_scroll.set, xscrollcommand=x_scroll.set)

    def _build_status_frame(self) -> None:
        frame = ttk.Frame(self.root)
        frame.grid(row=5, column=0, sticky="ew", padx=8, pady=(2, 8))
        frame.columnconfigure(0, weight=1)
        ttk.Label(frame, textvariable=self.status_var).grid(row=0, column=0, sticky="w")

    def refresh_ports(self) -> None:
        current = self.port_var.get()
        self.serial_ports.clear()
        labels = []
        for item in serial.tools.list_ports.comports():
            label = f"{item.device} - {item.description}" if item.description else item.device
            labels.append(label)
            self.serial_ports[label] = item.device
        self.port_combo.configure(values=labels)
        if current in labels:
            self.port_var.set(current)
        elif labels:
            self.port_var.set(labels[0])
        else:
            self.port_var.set("")
            self.status_var.set("未发现串口")

    def connect(self) -> None:
        if self.port is not None:
            return
        label = self.port_var.get()
        if not label:
            messagebox.showerror("串口错误", "未选择串口")
            return
        try:
            baud = self._get_positive_int(self.baud_var.get(), "波特率")
            device = self.serial_ports.get(label, label.split(" - ")[0])
            self.port = serial.Serial(device, baud, timeout=PORT_READ_TIMEOUT_S)
            self.port.reset_input_buffer()
            self.port.reset_output_buffer()
            self.status_var.set(f"已连接 {device} @ {baud}")
            self._log("INFO", f"connected {device} @ {baud}")
        except (ValueError, serial.SerialException) as exc:
            self.port = None
            messagebox.showerror("串口错误", f"无法打开串口：{exc}")
            self.status_var.set("连接失败")
        self._update_controls()

    def disconnect(self) -> None:
        self.stop_task()
        if self.worker_thread is not None and self.worker_thread.is_alive():
            self.worker_thread.join(timeout=1.0)
            if self.worker_thread.is_alive():
                self.task_id += 1
                self.worker_thread = None
        if self.port is not None:
            try:
                self.port.close()
            except serial.SerialException as exc:
                self._log("ERROR", str(exc))
            self.port = None
        self.task_mode = "idle"
        self.status_var.set("未连接")
        self._log("INFO", "disconnected")
        self._update_controls()

    def send_once(self) -> None:
        try:
            payload = self._build_payload(0)
            timeout_s = self._get_positive_float(self.timeout_var.get(), "超时")
        except ValueError as exc:
            messagebox.showerror("输入错误", str(exc))
            return
        self._start_task("send", self._send_once_worker, payload, timeout_s)

    def start_loopback(self) -> None:
        try:
            count = self._get_non_negative_int(self.count_var.get(), "Count")
            interval_s = self._get_non_negative_float(self.interval_var.get(), "Interval")
            timeout_s = self._get_positive_float(self.timeout_var.get(), "超时")
            payload_mode = self.payload_mode_var.get()
            if payload_mode == "u32" and count > 0x100000000:
                raise ValueError("U32 自动递增模式最多支持 4294967296 帧")
            fixed_payload = None if payload_mode == "u32" else self._build_payload(0)
        except ValueError as exc:
            messagebox.showerror("输入错误", str(exc))
            return
        self.clear_stats()
        self.progress_var.set(0.0)
        self.progress_label_var.set(f"0 / {count}")
        self._start_task("loopback", self._loopback_worker, count, interval_s, timeout_s, fixed_payload)

    def start_monitor(self) -> None:
        try:
            timeout_s = self._get_positive_float(self.timeout_var.get(), "超时")
        except ValueError as exc:
            messagebox.showerror("输入错误", str(exc))
            return
        self._start_task("monitor", self._monitor_worker, timeout_s)

    def stop_task(self) -> None:
        self.stop_event.set()
        self._update_controls()

    def clear_stats(self) -> None:
        for name in self.stats:
            self.stats[name] = 0
            self.stat_vars[name].set("0")
        self.progress_var.set(0.0)
        self.progress_label_var.set("0 / 0")

    def clear_log(self) -> None:
        self.log_text.delete("1.0", "end")

    def close(self) -> None:
        self.disconnect()
        self.root.destroy()

    def _start_task(self, mode: str, target: Any, *args: Any) -> None:
        if self.port is None:
            messagebox.showerror("串口错误", "请先连接串口")
            return
        if self.task_mode != "idle":
            messagebox.showwarning("任务运行中", "请先停止当前任务")
            return
        self.stop_event.clear()
        self.task_mode = mode
        self.task_id += 1
        task_id = self.task_id
        port = self.port
        self.worker_thread = threading.Thread(target=target, args=(task_id, port, *args), daemon=True)
        self.worker_thread.start()
        self._update_controls()

    def _send_once_worker(self, task_id: int, port: serial.Serial, payload: bytes, timeout_s: float) -> None:
        try:
            started = time.perf_counter()
            self._send_and_wait(task_id, port, payload, timeout_s, 0, started)
        except Exception as exc:
            self._put_event(task_id, "error", message=str(exc))
        finally:
            self._put_event(task_id, "done", mode="send")

    def _loopback_worker(
        self,
        task_id: int,
        port: serial.Serial,
        count: int,
        interval_s: float,
        timeout_s: float,
        fixed_payload: Optional[bytes],
    ) -> None:
        try:
            for index in range(count):
                if self.stop_event.is_set():
                    break
                payload = build_u32_payload(index) if fixed_payload is None else fixed_payload
                started = time.perf_counter()
                self._send_and_wait(task_id, port, payload, timeout_s, index, started)
                progress = 100.0 if count == 0 else ((index + 1) * 100.0 / count)
                self._put_event(task_id, "progress", current=index + 1, total=count, percent=progress)
                if interval_s > 0.0 and self.stop_event.wait(interval_s):
                    break
        except Exception as exc:
            self._put_event(task_id, "error", message=str(exc))
        finally:
            self._put_event(task_id, "done", mode="loopback")

    def _monitor_worker(self, task_id: int, port: serial.Serial, timeout_s: float) -> None:
        try:
            while not self.stop_event.is_set():
                payload = read_frame(port, timeout_s)
                if payload is None:
                    continue
                self._put_event(task_id, "stats", rx=1)
                self._put_event(task_id, "log", level="RX", message=f"len={len(payload)} {describe_payload(payload)}")
        except Exception as exc:
            self._put_event(task_id, "error", message=str(exc))
        finally:
            self._put_event(task_id, "done", mode="monitor")

    def _send_and_wait(
        self,
        task_id: int,
        port: serial.Serial,
        payload: bytes,
        timeout_s: float,
        index: int,
        started: float,
    ) -> None:
        try:
            port.reset_input_buffer()
            port.write(encode_frame(payload))
            port.flush()
            self._put_event(task_id, "stats", tx=1)
            self._put_event(task_id, "log", level="TX", message=f"#{index} payload={payload.hex()}")
            echoed = read_frame(port, timeout_s)
        except (serial.SerialException, OSError) as exc:
            self._put_event(task_id, "error", message=str(exc))
            return

        elapsed_ms = (time.perf_counter() - started) * 1000.0
        if echoed is None:
            self._put_event(task_id, "stats", timeout=1)
            self._put_event(task_id, "log", level="TIMEOUT", message=f"#{index} tx={payload.hex()}")
        elif echoed == payload:
            self._put_event(task_id, "stats", rx=1, ok=1)
            self._put_event(task_id, "log", level="OK", message=f"#{index} rx={echoed.hex()} rtt={elapsed_ms:.1f}ms")
        else:
            self._put_event(task_id, "stats", rx=1, mismatch=1)
            self._put_event(task_id, "log", level="MISMATCH", message=f"#{index} tx={payload.hex()} rx={echoed.hex()}")

    def _put_event(self, task_id: int, event_type: str, **data: Any) -> None:
        data["task_id"] = task_id
        data["type"] = event_type
        self.events.put(data)

    def _build_payload(self, index: int) -> bytes:
        mode = self.payload_mode_var.get()
        if mode == "hex":
            return build_hex_payload(self.hex_var.get())
        if mode == "float":
            return build_float_payload(parse_float_values(self.float_var.get()))
        value_text = self.u32_var.get().strip()
        value = index if value_text == "" else int(value_text, 0)
        if self.task_mode == "loopback":
            value = index
        return build_u32_payload(value)

    def _poll_events(self) -> None:
        while True:
            try:
                event = self.events.get_nowait()
            except Empty:
                break
            self._handle_event(event)
        self.root.after(QUEUE_POLL_MS, self._poll_events)

    def _handle_event(self, event: dict[str, Any]) -> None:
        task_id = event.get("task_id")
        if task_id is not None and int(task_id) != self.task_id:
            return
        event_type = event.get("type")
        if event_type == "log":
            self._log(str(event.get("level", "INFO")), str(event.get("message", "")))
        elif event_type == "stats":
            for name in self.stats:
                self.stats[name] += int(event.get(name, 0))
                self.stat_vars[name].set(str(self.stats[name]))
        elif event_type == "progress":
            current = int(event.get("current", 0))
            total = int(event.get("total", 0))
            self.progress_var.set(float(event.get("percent", 0.0)))
            self.progress_label_var.set(f"{current} / {total}")
        elif event_type == "error":
            self._log("ERROR", str(event.get("message", "")))
            self.stop_event.set()
        elif event_type == "done":
            self.task_mode = "idle"
            self.stop_event.clear()
            self._update_controls()

    def _log(self, level: str, message: str) -> None:
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.insert("end", f"[{timestamp}] {level}: {message}\n")
        line_count = int(float(self.log_text.index("end-1c")))
        if line_count > LOG_LINE_MAX:
            self.log_text.delete("1.0", f"{line_count - LOG_LINE_MAX + 1}.0")
        if self.auto_scroll_var.get():
            self.log_text.see("end")

    def _update_controls(self) -> None:
        connected = self.port is not None
        idle = self.task_mode == "idle"
        port_state = "disabled" if connected else "readonly"
        entry_state = "normal" if not connected else "disabled"
        action_state = "normal" if connected and idle else "disabled"
        stop_state = "normal" if connected and not idle else "disabled"

        self.port_combo.configure(state=port_state)
        self.baud_combo.configure(state=entry_state)
        self.connect_button.configure(state="normal" if not connected else "disabled")
        self.disconnect_button.configure(state="normal" if connected else "disabled")
        self.send_button.configure(state=action_state)
        self.loopback_button.configure(state=action_state)
        self.monitor_button.configure(state=action_state)
        self.stop_button.configure(state=stop_state)

    @staticmethod
    def _get_positive_int(text: str, name: str) -> int:
        value = int(text.strip(), 0)
        if value <= 0:
            raise ValueError(f"{name}必须为正整数")
        return value

    @staticmethod
    def _get_non_negative_int(text: str, name: str) -> int:
        value = int(text.strip(), 0)
        if value < 0:
            raise ValueError(f"{name}不能为负数")
        return value

    @staticmethod
    def _get_positive_float(text: str, name: str) -> float:
        value = float(text.strip())
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name}必须为有限正数")
        return value

    @staticmethod
    def _get_non_negative_float(text: str, name: str) -> float:
        value = float(text.strip())
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{name}必须为有限非负数")
        return value


def main() -> None:
    root = tk.Tk()
    Rs485GuiApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
