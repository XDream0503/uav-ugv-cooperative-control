from __future__ import annotations

from pathlib import Path
import sys
import tkinter as tk

from ui import ParamSyncApp


def resource_root() -> Path:
    return Path(getattr(sys, "_MEIPASS", Path(__file__).resolve().parent))


def find_repo(start: Path) -> Path:
    current = start.resolve()
    for candidate in (current, *current.parents):
        if (candidate / "core0_cyt4bb7").exists() and (candidate / "docs").exists():
            return candidate
    return Path.cwd()


if __name__ == "__main__":
    root = tk.Tk()
    ParamSyncApp(root, find_repo(Path.cwd()), resource_root() / "schemas")
    root.mainloop()
