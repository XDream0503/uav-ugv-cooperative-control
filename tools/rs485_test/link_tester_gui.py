"""core1 <-> core2 RS-485 链路双向连通性测试 GUI（PC 经 485转TTL 接总线）。

不改板端固件，严格按 chassisLink/THVD1450 现有协议（115200 8N1）。三种模式：

  嗅探 Sniff            被动监听总线，解码 core1 的 COMMAND 与 core2 的 TELEMETRY/LORA_MOTION，
                        看双方是否在线（断开各自电源/线即对应指示灯变灰）。
  扮 core1 → 测 core2   PC 当总线主，周期发 MSG_COMMAND；core2 收到应回 TELEMETRY/LORA_MOTION。
                        收到应答即证 core2 双向通（RX 命令 + TX 应答）。需 core1 不在总线（防双主冲突）。
  扮 core2 → 测 core1   PC 当从，监听 core1 的 MSG_COMMAND 并自动回 TELEMETRY。
                        收到命令即证 core1 在发；core1 收到应答后其屏应显示 core2 在线。需 core2 不在总线。

运行：pip install -r requirements.txt && python link_tester_gui.py
"""

from __future__ import annotations

import queue
import sys
import threading
import time
import tkinter as tk
from dataclasses import dataclass
from pathlib import Path
from tkinter import ttk
from typing import Optional

import serial
import serial.tools.list_ports

sys.path.insert(0, str(Path(__file__).resolve().parent))
import chassis_link as cl  # noqa: E402

DEFAULT_BAUD = 115200
POLL_MS = 30          # GUI 轮询接收队列周期
RATE_MS = 1000        # 速率统计周期
LINK_TIMEOUT_S = 1.5  # 指示灯：超过此时长没收到对应方帧 → 判离线
LOG_MAX_LINES = 2000

MODE_SNIFF = "sniff"
MODE_MASTER = "master"  # 扮 core1 测 core2
MODE_SLAVE = "slave"    # 扮 core2 测 core1


@dataclass
class RxEvent:
    payload: bytes
    t: float


class SerialReader(threading.Thread):
    """后台串口读取线程：读字节 → 增量解析 → 完整帧入队。只读不写。"""

    def __init__(self, port: serial.Serial, parser: cl.FrameParser, out: "queue.Queue[RxEvent]") -> None:
        super().__init__(daemon=True)
        self._port = port
        self._parser = parser
        self._out = out
        self._stop = threading.Event()
        self.raw_bytes = 0

    def stop(self) -> None:
        self._stop.set()

    def run(self) -> None:
        while not self._stop.is_set():
            try:
                data = self._port.read(256)
            except (serial.SerialException, OSError):
                break
            if not data:
                continue
            self.raw_bytes += len(data)
            now = time.monotonic()
            for payload in self._parser.feed(data):
                self._out.put(RxEvent(payload, now))


class LinkTesterApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        root.title("core1<->core2 RS-485 链路测试")
        root.minsize(960, 620)

        self.serial: Optional[serial.Serial] = None
        self.reader: Optional[SerialReader] = None
        self.parser = cl.FrameParser()
        self.rx_queue: "queue.Queue[RxEvent]" = queue.Queue()

        self.mode = tk.StringVar(value=MODE_SNIFF)
        self.paused = tk.BooleanVar(value=False)
        self.autoscroll = tk.BooleanVar(value=True)

        # 计数 / 速率
        self.tx_count = 0
        self.rx_count = 0
        self._cmd_count = 0
        self._resp_count = 0
        self._prev_cmd = 0
        self._prev_resp = 0
        self._prev_tx = 0
        self.cmd_rate = 0
        self.resp_rate = 0
        self.tx_rate = 0
        self.last_core1_t = 0.0
        self.last_core2_t = 0.0
        self.last_tx_t = 0.0
        self.last_latency_ms: Optional[float] = None
        self._master_after: Optional[str] = None

        self._build_ui()
        self._refresh_ports()
        self.root.after(POLL_MS, self._poll_rx)
        self.root.after(RATE_MS, self._tick_rate)
        self.root.after(500, self._tick_links)
        root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ---------------- UI ----------------
    def _build_ui(self) -> None:
        pad = {"padx": 4, "pady": 3}

        conn = ttk.LabelFrame(self.root, text="连接")
        conn.pack(fill="x", **pad)
        ttk.Label(conn, text="端口").pack(side="left", padx=3)
        self.port_cb = ttk.Combobox(conn, width=16, state="readonly")
        self.port_cb.pack(side="left", padx=3)
        ttk.Button(conn, text="刷新", command=self._refresh_ports).pack(side="left", padx=3)
        ttk.Label(conn, text="波特率").pack(side="left", padx=3)
        self.baud_entry = ttk.Entry(conn, width=8)
        self.baud_entry.insert(0, str(DEFAULT_BAUD))
        self.baud_entry.pack(side="left", padx=3)
        self.connect_btn = ttk.Button(conn, text="连接", command=self._toggle_connect)
        self.connect_btn.pack(side="left", padx=6)
        self.conn_status = ttk.Label(conn, text="未连接", foreground="gray")
        self.conn_status.pack(side="left", padx=6)

        # 链路指示灯
        ind = ttk.Frame(conn)
        ind.pack(side="right", padx=6)
        self.core1_led = tk.Label(ind, text=" core1 ", bg="#555", fg="white", width=8)
        self.core1_led.pack(side="left", padx=3)
        self.core2_led = tk.Label(ind, text=" core2 ", bg="#555", fg="white", width=8)
        self.core2_led.pack(side="left", padx=3)

        mode = ttk.LabelFrame(self.root, text="模式")
        mode.pack(fill="x", **pad)
        ttk.Radiobutton(mode, text="嗅探 Sniff（被动看双方在线）", value=MODE_SNIFF,
                        variable=self.mode, command=self._on_mode).pack(side="left", padx=8)
        ttk.Radiobutton(mode, text="扮 core1 → 测 core2（发命令收应答）", value=MODE_MASTER,
                        variable=self.mode, command=self._on_mode).pack(side="left", padx=8)
        ttk.Radiobutton(mode, text="扮 core2 → 测 core1（收命令回遥测）", value=MODE_SLAVE,
                        variable=self.mode, command=self._on_mode).pack(side="left", padx=8)

        # 主模式参数
        self.master_frame = ttk.LabelFrame(self.root, text="扮 core1（主）发送参数 — MSG_COMMAND")
        self._build_master_params(self.master_frame)
        # 从模式参数
        self.slave_frame = ttk.LabelFrame(self.root, text="扮 core2（从）应答参数 — MSG_TELEMETRY")
        self._build_slave_params(self.slave_frame)

        # 统计
        self.stat_frame = ttk.LabelFrame(self.root, text="统计")
        stat = self.stat_frame
        stat.pack(fill="x", **pad)
        self.stat_label = ttk.Label(stat, text="", font=("Consolas", 10))
        self.stat_label.pack(side="left", padx=6, pady=2)

        # 最新解码
        latest = ttk.LabelFrame(self.root, text="最新收到帧（解码）")
        latest.pack(fill="x", **pad)
        self.latest_label = ttk.Label(latest, text="-", font=("Consolas", 10), anchor="w")
        self.latest_label.pack(fill="x", padx=6, pady=2)

        # 日志
        logf = ttk.LabelFrame(self.root, text="帧日志（时间 方向 类型 hex 解码）")
        logf.pack(fill="both", expand=True, **pad)
        bar = ttk.Frame(logf)
        bar.pack(fill="x")
        ttk.Checkbutton(bar, text="暂停", variable=self.paused).pack(side="left", padx=4)
        ttk.Checkbutton(bar, text="自动滚动", variable=self.autoscroll).pack(side="left", padx=4)
        ttk.Button(bar, text="清空", command=self._clear_log).pack(side="left", padx=4)
        self.log = tk.Text(logf, height=16, font=("Consolas", 9), wrap="none")
        ysb = ttk.Scrollbar(logf, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=ysb.set)
        ysb.pack(side="right", fill="y")
        self.log.pack(side="left", fill="both", expand=True)
        self.log.tag_config("tx", foreground="#0a58ca")
        self.log.tag_config("rx1", foreground="#198754")
        self.log.tag_config("rx2", foreground="#b8860b")
        self.log.tag_config("err", foreground="#dc3545")

        self._on_mode()

    def _build_master_params(self, parent: ttk.LabelFrame) -> None:
        row = ttk.Frame(parent)
        row.pack(fill="x", padx=4, pady=2)
        ttk.Label(row, text="周期ms").pack(side="left")
        self.period = ttk.Spinbox(row, from_=5, to=1000, width=6)
        self.period.set(50)
        self.period.pack(side="left", padx=3)
        for label, var_name, default in (("vx", "m_vx", "0"), ("vy", "m_vy", "0"), ("wz", "m_wz", "0")):
            ttk.Label(row, text=label).pack(side="left", padx=(8, 1))
            e = ttk.Entry(row, width=6)
            e.insert(0, default)
            e.pack(side="left")
            setattr(self, var_name, e)
        row2 = ttk.Frame(parent)
        row2.pack(fill="x", padx=4, pady=2)
        ttk.Label(row2, text="cmd:").pack(side="left")
        self.cmd_vars: dict[str, tk.BooleanVar] = {}
        for name, _mask in cl.CMD_BITS:
            v = tk.BooleanVar(value=(name in ("ENABLE", "CORE0_ALIVE")))
            self.cmd_vars[name] = v
            ttk.Checkbutton(row2, text=name, variable=v).pack(side="left", padx=2)
        ttk.Label(row2, text="  源:").pack(side="left")
        self.m_source = tk.StringVar(value="485")
        ttk.Radiobutton(row2, text="485", value="485", variable=self.m_source).pack(side="left")
        ttk.Radiobutton(row2, text="LoRa", value="LoRa", variable=self.m_source).pack(side="left")
        ttk.Label(row2, text="蜂鸣码:").pack(side="left", padx=(6, 1))
        self.m_buzzer = ttk.Spinbox(row2, from_=0, to=7, width=4)
        self.m_buzzer.set(0)
        self.m_buzzer.pack(side="left")
        self.master_run = tk.BooleanVar(value=False)
        ttk.Checkbutton(row2, text="启动周期发送", variable=self.master_run,
                        command=self._on_master_run).pack(side="left", padx=10)
        ttk.Button(row2, text="单发一帧", command=lambda: self._send_command_once()).pack(side="left")

    def _build_slave_params(self, parent: ttk.LabelFrame) -> None:
        row = ttk.Frame(parent)
        row.pack(fill="x", padx=4, pady=2)
        self.slave_autoreply = tk.BooleanVar(value=True)
        ttk.Checkbutton(row, text="收到 COMMAND 自动回应答", variable=self.slave_autoreply).pack(side="left", padx=3)
        ttk.Label(row, text="应答类型:").pack(side="left", padx=(8, 1))
        self.reply_type = tk.StringVar(value="TELEMETRY")
        ttk.Radiobutton(row, text="TELEMETRY", value="TELEMETRY", variable=self.reply_type).pack(side="left")
        ttk.Radiobutton(row, text="LORA_MOTION", value="LORA_MOTION", variable=self.reply_type).pack(side="left")
        row2 = ttk.Frame(parent)
        row2.pack(fill="x", padx=4, pady=2)
        ttk.Label(row2, text="status:").pack(side="left")
        self.status_vars: dict[str, tk.BooleanVar] = {}
        for name, _mask in cl.STATUS_BITS:
            v = tk.BooleanVar(value=(name == "LINK_OK"))
            self.status_vars[name] = v
            ttk.Checkbutton(row2, text=name, variable=v).pack(side="left", padx=2)

    def _on_mode(self) -> None:
        self.master_run.set(False)
        self._stop_master()
        self.master_frame.pack_forget()
        self.slave_frame.pack_forget()
        if self.mode.get() == MODE_MASTER:
            self.master_frame.pack(fill="x", padx=4, pady=3, before=self.stat_frame)
        elif self.mode.get() == MODE_SLAVE:
            self.slave_frame.pack(fill="x", padx=4, pady=3, before=self.stat_frame)

    # ---------------- 连接 ----------------
    def _refresh_ports(self) -> None:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if ports and not self.port_cb.get():
            self.port_cb.set(ports[0])

    def _toggle_connect(self) -> None:
        if self.serial is not None:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        port = self.port_cb.get().strip()
        if not port:
            self.conn_status.config(text="请选择端口", foreground="red")
            return
        try:
            baud = int(self.baud_entry.get())
            self.serial = serial.Serial(port, baud, timeout=0.05)
        except (ValueError, serial.SerialException) as exc:
            self.conn_status.config(text=f"打开失败: {exc}", foreground="red")
            self.serial = None
            return
        self.parser = cl.FrameParser()
        self.reader = SerialReader(self.serial, self.parser, self.rx_queue)
        self.reader.start()
        self.connect_btn.config(text="断开")
        self.conn_status.config(text=f"已连接 {port} @ {baud}", foreground="green")

    def _disconnect(self) -> None:
        self._stop_master()
        if self.reader is not None:
            self.reader.stop()
            self.reader = None
        if self.serial is not None:
            try:
                self.serial.close()
            except serial.SerialException:
                pass
            self.serial = None
        self.connect_btn.config(text="连接")
        self.conn_status.config(text="未连接", foreground="gray")

    # ---------------- 发送 ----------------
    def _write(self, payload: bytes) -> bool:
        if self.serial is None:
            return False
        try:
            self.serial.write(cl.encode_frame(payload))
        except serial.SerialException as exc:
            self.conn_status.config(text=f"写失败: {exc}", foreground="red")
            return False
        return True

    def _build_cmd_byte(self) -> int:
        return sum(mask for name, mask in cl.CMD_BITS if self.cmd_vars[name].get())

    def _build_sys_byte(self) -> int:
        src = cl.SYS_SOURCE_LORA if self.m_source.get() == "LoRa" else 0
        buz = (int(self.m_buzzer.get()) & cl.SYS_BUZZER_MASK) << cl.SYS_BUZZER_SHIFT
        return src | buz

    def _send_command_once(self) -> None:
        try:
            vx = float(self.m_vx.get())
            vy = float(self.m_vy.get())
            wz = float(self.m_wz.get())
        except ValueError:
            self.conn_status.config(text="vx/vy/wz 非法", foreground="red")
            return
        payload = cl.build_command(vx, vy, wz, self._build_cmd_byte(), self._build_sys_byte())
        if self._write(payload):
            self.tx_count += 1
            self.last_tx_t = time.monotonic()
            self._log_frame("TX", cl.decode_payload(payload), payload, "tx")

    def _on_master_run(self) -> None:
        if self.master_run.get():
            self._schedule_master()
        else:
            self._stop_master()

    def _schedule_master(self) -> None:
        if not self.master_run.get() or self.serial is None:
            return
        self._send_command_once()
        try:
            period = max(5, int(self.period.get()))
        except ValueError:
            period = 50
        self._master_after = self.root.after(period, self._schedule_master)

    def _stop_master(self) -> None:
        if self._master_after is not None:
            self.root.after_cancel(self._master_after)
            self._master_after = None

    def _build_status_byte(self) -> int:
        return sum(mask for name, mask in cl.STATUS_BITS if self.status_vars[name].get())

    def _auto_reply(self) -> None:
        if self.reply_type.get() == "LORA_MOTION":
            payload = cl.build_lora_motion(0.0, 0.0, 0.0, 0)
        else:
            payload = cl.build_telemetry(0.0, 0.0, 0.0, self._build_status_byte())
        if self._write(payload):
            self.tx_count += 1
            self._log_frame("TX", cl.decode_payload(payload), payload, "tx")

    # ---------------- 接收轮询 ----------------
    def _poll_rx(self) -> None:
        drained = 0
        while drained < 200:
            try:
                ev = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            drained += 1
            self._handle_rx(ev)
        self.root.after(POLL_MS, self._poll_rx)

    def _handle_rx(self, ev: RxEvent) -> None:
        self.rx_count += 1
        decoded = cl.decode_payload(ev.payload)
        if decoded.is_from_core1:
            self.last_core1_t = ev.t
            self._cmd_count += 1
            tag = "rx1"
            # 从模式：收到命令自动回遥测
            if self.mode.get() == MODE_SLAVE and self.slave_autoreply.get():
                self._auto_reply()
        elif decoded.is_from_core2:
            self.last_core2_t = ev.t
            self._resp_count += 1
            tag = "rx2"
            # 主模式：响应延迟 = 收到应答时刻 - 上次发命令时刻
            if self.mode.get() == MODE_MASTER and self.last_tx_t > 0.0:
                self.last_latency_ms = (ev.t - self.last_tx_t) * 1000.0
        else:
            tag = "err"
        self.latest_label.config(text=f"{decoded.name}  len={len(ev.payload)}  {decoded.summary()}")
        if not self.paused.get():
            self._log_frame("RX", decoded, ev.payload, tag)

    def _log_frame(self, direction: str, decoded: cl.DecodedFrame, payload: bytes, tag: str) -> None:
        ts = time.strftime("%H:%M:%S") + f".{int((time.time() % 1) * 1000):03d}"
        line = f"{ts} {direction:2s} {decoded.name:24s} [{payload.hex(' ')}] {decoded.summary()}\n"
        self.log.insert("end", line, tag)
        # 限制行数
        if int(self.log.index("end-1c").split(".")[0]) > LOG_MAX_LINES:
            self.log.delete("1.0", "200.0")
        if self.autoscroll.get():
            self.log.see("end")

    def _clear_log(self) -> None:
        self.log.delete("1.0", "end")

    # ---------------- 周期统计 / 指示灯 ----------------
    def _tick_rate(self) -> None:
        self.cmd_rate = self._cmd_count - self._prev_cmd
        self.resp_rate = self._resp_count - self._prev_resp
        self.tx_rate = self.tx_count - self._prev_tx
        self._prev_cmd = self._cmd_count
        self._prev_resp = self._resp_count
        self._prev_tx = self.tx_count

        resp_pct = ""
        if self.mode.get() == MODE_MASTER and self.tx_rate > 0:
            resp_pct = f" resp%={min(100, int(self.resp_rate * 100 / self.tx_rate))}"
        lat = f" lat={self.last_latency_ms:.1f}ms" if self.last_latency_ms is not None else ""
        raw = self.reader.raw_bytes if self.reader else 0
        text = (
            f"TX={self.tx_count}({self.tx_rate}/s)  RX={self.rx_count}  "
            f"core1cmd/s={self.cmd_rate}  core2resp/s={self.resp_rate}{resp_pct}{lat}  "
            f"rawB={raw}  cksumErr={self.parser.checksum_errors} tailErr={self.parser.tail_errors} "
            f"lenErr={self.parser.length_errors}"
        )
        self.stat_label.config(text=text)
        self.root.after(RATE_MS, self._tick_rate)

    def _tick_links(self) -> None:
        now = time.monotonic()
        on1 = (now - self.last_core1_t) < LINK_TIMEOUT_S and self.last_core1_t > 0
        on2 = (now - self.last_core2_t) < LINK_TIMEOUT_S and self.last_core2_t > 0
        self.core1_led.config(bg="#198754" if on1 else "#555")
        self.core2_led.config(bg="#b8860b" if on2 else "#555")
        self.root.after(500, self._tick_links)

    def _on_close(self) -> None:
        self._disconnect()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    LinkTesterApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
