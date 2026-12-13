"""Two-action GUI: export current board Flash, or sync a CSV to defaults."""
from __future__ import annotations

from pathlib import Path
from queue import Empty, Queue
from datetime import datetime
import threading
import tkinter as tk
import uuid
from tkinter import filedialog, messagebox, ttk

import serial
import serial.tools.list_ports

from client import (GatewayClient, GatewayError, LibrarySlotState,
                    SystemSnapshot, classify_library_slot)
from profile import (CaptureDiagnostics, ProfileCapture, ProfileCsv, SystemProfile,
                     default_export_root)
from schema import CoreSchema, load_schemas, validate_profile
from source_update import (apply_atomic, bound_source_paths, build_update,
                           recover_atomic, source_transaction_lock,
                           verify_updated_defaults)


def profiles_from_snapshot(
        snapshot: SystemSnapshot, schemas: dict[int, CoreSchema]
        ) -> tuple[list[SystemProfile],
                   list[tuple[int | None, list[dict], str]]]:
    snapshot_id = uuid.uuid4()
    saved_at = datetime.now().astimezone().isoformat(
        timespec="milliseconds")
    profiles: list[SystemProfile] = []
    diagnostics = CaptureDiagnostics(str(snapshot_id), saved_at)
    runtime_entries = list(snapshot.runtime_errors)
    runtime_records = []
    if set(snapshot.runtime) != set(range(5)) and not runtime_entries:
        runtime_entries.append({"core_id": None,
                                "error": "运行Flash快照不完整"})
    if not runtime_entries:
        for core_id in range(5):
            blob = snapshot.runtime[core_id]
            schema = schemas[core_id]
            meta = blob.meta
            try:
                if (meta.schema_hash != schema.schema_hash or
                        meta.flash_version != schema.flash_version or
                        meta.blob_bytes != schema.blob_bytes):
                    raise GatewayError("运行Flash schema/version不匹配",
                                       core_id=core_id)
                schema.validate_blob(blob.data, meta.blob_crc)
                runtime_records.extend(schema.decode(
                    blob.data, meta.generation, meta.blob_crc))
            except (GatewayError, ValueError) as exc:
                runtime_entries.append({"core_id": core_id,
                                        "error": str(exc)})
    if runtime_entries:
        diagnostics.append((None, runtime_entries, "INVALID"))
    else:
        runtime_profile = SystemProfile(
            runtime_records, source_kind="runtime",
            snapshot_id=str(snapshot_id), saved_at=saved_at)
        validate_profile(runtime_profile, schemas)
        profiles.append(runtime_profile)
    metas = {key: blob.meta for key, blob in snapshot.library.items()}
    for slot in range(1, 6):
        entries = []
        for core_id in range(5):
            blob = snapshot.library.get((core_id, slot))
            if blob is not None:
                entries.append({
                    "core_id": core_id, "slot": slot,
                    "state": int(blob.meta.state),
                    "flash_version": blob.meta.flash_version,
                    "generation": blob.meta.generation,
                    "blob_crc": blob.meta.blob_crc,
                    "transaction_id": blob.meta.transaction_id,
                    "schema_hash": blob.meta.schema_hash,
                    "blob_bytes": blob.meta.blob_bytes,
                })
        entries.extend(snapshot.library_errors.get(slot, []))
        state = classify_library_slot(metas, slot)
        reason = state.name
        if not snapshot.library_errors.get(slot) and state == LibrarySlotState.COMPLETE:
            try:
                slot_records = []
                for core_id in range(5):
                    blob = snapshot.library[(core_id, slot)]
                    schema = schemas[core_id]
                    if (blob.meta.schema_hash != schema.schema_hash or
                            blob.meta.flash_version != schema.flash_version or
                            blob.meta.blob_bytes != schema.blob_bytes):
                        raise GatewayError(
                            "库槽schema/version不匹配", core_id=core_id)
                    schema.validate_blob(blob.data, blob.meta.blob_crc)
                    slot_records.extend(schema.decode(
                        blob.data, blob.meta.generation, blob.meta.blob_crc))
                profile = SystemProfile(
                    slot_records, source_kind="library", source_slot=slot,
                    snapshot_id=str(snapshot_id), saved_at=saved_at)
                validate_profile(profile, schemas)
                profiles.append(profile)
                continue
            except (GatewayError, ValueError) as exc:
                reason = f"INVALID: {exc}"
        elif snapshot.library_errors.get(slot):
            reason = "READ_ERROR"
        diagnostics.append((slot, entries, reason))
    return profiles, diagnostics


class ParamSyncApp:
    def __init__(self, root: tk.Tk, repo: Path, schema_dir: Path) -> None:
        self.root = root
        self.schema_dir = schema_dir
        self.schemas = load_schemas(schema_dir)
        self.events: Queue[tuple[str, object]] = Queue()
        self.repo_var = tk.StringVar(value=str(repo))
        self.port_var = tk.StringVar()
        self.status_var = tk.StringVar(value="就绪")
        self.progress_var = tk.DoubleVar(value=0.0)
        self.busy = False
        self.root.title("整机Flash参数导出")
        self.root.geometry("760x290")
        self._build()
        self.refresh_ports()
        self._recover_source_transaction(repo)
        self.root.after(50, self._poll)

    def _build(self) -> None:
        frame = ttk.Frame(self.root, padding=16)
        frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(frame, text="源码仓库").grid(row=0, column=0, sticky=tk.W)
        self.repo_entry = ttk.Entry(frame, textvariable=self.repo_var, width=72)
        self.repo_entry.grid(row=0, column=1, sticky=tk.EW, padx=8)
        self.repo_button = ttk.Button(frame, text="浏览", command=self.choose_repo)
        self.repo_button.grid(row=0, column=2)

        ttk.Label(frame, text="Core1串口").grid(row=1, column=0, sticky=tk.W, pady=14)
        self.port_box = ttk.Combobox(
            frame, textvariable=self.port_var, state="readonly", width=20)
        self.port_box.grid(row=1, column=1, sticky=tk.W, padx=8)
        self.refresh_button = ttk.Button(
            frame, text="刷新串口", command=self.refresh_ports)
        self.refresh_button.grid(row=1, column=2)

        actions = ttk.Frame(frame)
        actions.grid(row=2, column=0, columnspan=3, sticky=tk.EW, pady=(8, 12))
        self.read_button = ttk.Button(
            actions, text="读取五槽与runtime并保存", command=self.read_flash)
        self.read_button.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))
        self.source_button = ttk.Button(
            actions, text="将CSV同步到源码默认值", command=self.sync_source)
        self.source_button.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(6, 0))

        self.progress = ttk.Progressbar(
            frame, variable=self.progress_var, maximum=100.0)
        self.progress.grid(row=3, column=0, columnspan=3, sticky=tk.EW)
        ttk.Label(frame, textvariable=self.status_var).grid(
            row=4, column=0, columnspan=3, sticky=tk.W, pady=(10, 0))
        ttk.Label(
            frame,
            text="串口固定 1 Mbps；工具不再提供库槽写入、载入、恢复默认或板端修改。",
            foreground="#666").grid(
                row=5, column=0, columnspan=3, sticky=tk.W, pady=(8, 0))
        frame.columnconfigure(1, weight=1)

    def _recover_source_transaction(self, repo: Path) -> None:
        try:
            journal = default_export_root() / ".source-transactions"
            recovered = recover_atomic(
                journal, repo_root=repo.resolve(),
                allowed_targets=bound_source_paths(repo.resolve(), self.schema_dir))
            if recovered:
                self.status_var.set(f"已恢复 {len(recovered)} 个源码同步事务")
        except RuntimeError as exc:
            self.status_var.set(str(exc))

    def choose_repo(self) -> None:
        if self.busy:
            return
        path = filedialog.askdirectory(initialdir=self.repo_var.get())
        if path:
            self.repo_var.set(path)

    def refresh_ports(self) -> None:
        if self.busy:
            return
        values = [item.device for item in serial.tools.list_ports.comports()]
        self.port_box["values"] = values
        if values and self.port_var.get() not in values:
            self.port_var.set(values[0])

    def _set_busy(self, busy: bool) -> None:
        self.busy = busy
        state = tk.DISABLED if busy else tk.NORMAL
        self.read_button.configure(state=state)
        self.source_button.configure(state=state)
        self.repo_button.configure(state=state)
        self.refresh_button.configure(state=state)
        self.repo_entry.configure(state=state)
        self.port_box.configure(state=tk.DISABLED if busy else "readonly")
        if not busy:
            self.progress_var.set(0.0)

    def _run(self, operation) -> None:
        if self.busy:
            return
        self._set_busy(True)

        def worker() -> None:
            try:
                self.events.put(("done", operation()))
            except Exception as exc:
                self.events.put(("error", str(exc)))

        threading.Thread(target=worker, daemon=True).start()

    def read_flash(self) -> None:
        port_name = self.port_var.get().strip()
        if not port_name:
            messagebox.showwarning("未选择", "请选择Core1串口")
            return
        default_root = default_export_root()
        default_root.mkdir(parents=True, exist_ok=True)
        destination = filedialog.askdirectory(
            title="选择capture保存目录", initialdir=default_root)
        if not destination:
            return
        destination_path = Path(destination)

        def operation():
            self.events.put(("status", "握手并枚举五板"))
            with serial.Serial(port_name, 1_000_000, timeout=0.05,
                               write_timeout=1.0) as port:
                client = GatewayClient(port)
                client.hello()
                snapshot = client.read_snapshot(
                    lambda done, total: self.events.put(
                        ("progress", (done, total,
                                      f"读取五槽与runtime {done}/{total}"))))
            self.events.put(("status", "校验并原子生成六套capture"))
            profiles, diagnostics = profiles_from_snapshot(snapshot, self.schemas)
            capture_root, csv_paths, diagnostic_paths = ProfileCapture.save(
                destination_path, profiles, diagnostics)
            return ("read", capture_root, len(csv_paths),
                    len(diagnostic_paths))

        self._run(operation)

    def sync_source(self) -> None:
        csv_path = filedialog.askopenfilename(
            title="选择要同步的CSV", initialdir=default_export_root(),
            filetypes=[("CSV", "*.csv")])
        if not csv_path:
            return
        try:
            profile = ProfileCsv.load(Path(csv_path))
            validate_profile(profile, self.schemas)
            repo = Path(self.repo_var.get()).resolve()
            allowed = bound_source_paths(repo, self.schema_dir)
        except Exception as exc:
            messagebox.showerror("CSV或仓库错误", str(exc))
            return
        if not messagebox.askyesno(
                "确认同步",
                f"将 {Path(csv_path).name} 中的参数同步到当前仓库源码默认值？\n\n"
                f"仓库：{repo}"):
            return

        def operation():
            journal = default_export_root() / ".source-transactions"
            self.events.put(("status", "检查源码事务与绑定"))
            with source_transaction_lock(journal):
                recover_atomic(journal, lock_held=True, repo_root=repo,
                               allowed_targets=allowed)
                updates = build_update(repo, profile, self.schema_dir)
                self.events.put(("progress", (2, 3, "原子同步源码默认值")))
                apply_atomic(
                    updates, journal,
                    lambda: verify_updated_defaults(repo, profile, self.schema_dir),
                    lock_held=True, repo_root=repo, allowed_targets=allowed)
            return ("source", len(updates))

        self._run(operation)

    def _poll(self) -> None:
        try:
            while True:
                kind, payload = self.events.get_nowait()
                if kind == "status":
                    self.status_var.set(str(payload))
                elif kind == "progress":
                    done, total, text = payload
                    self.progress_var.set(100.0 * done / total)
                    self.status_var.set(text)
                elif kind == "error":
                    self._set_busy(False)
                    self.status_var.set("操作失败")
                    messagebox.showerror("操作失败", str(payload))
                elif kind == "done":
                    self._set_busy(False)
                    if payload[0] == "read":
                        self.status_var.set(
                            f"已保存完整参数集 {payload[2]}/6，异常结果 {payload[3]}")
                        messagebox.showinfo(
                            "完成", f"完整参数集：{payload[2]}/6\n"
                            f"异常结果诊断：{payload[3]}\n\n{payload[1]}")
                    else:
                        self.status_var.set(f"已更新 {payload[1]} 个源码文件")
                        messagebox.showinfo("完成", self.status_var.get())
        except Empty:
            pass
        self.root.after(50, self._poll)
