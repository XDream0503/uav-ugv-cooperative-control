# -*- mode: python ; coding: utf-8 -*-
from pathlib import Path

tool_dir = Path(SPECPATH)
a = Analysis(
    [str(tool_dir / "main.py")],
    pathex=[str(tool_dir)],
    binaries=[],
    datas=[(str(tool_dir / "schemas"), "schemas")],
    hiddenimports=[],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="CoreParamSync",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    console=False,
)
