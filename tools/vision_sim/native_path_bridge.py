"""Bridge Unicode recorder paths to native Windows tools using narrow ``fopen``."""

from __future__ import annotations

import shutil
import tempfile
from contextlib import contextmanager
from pathlib import Path
from typing import Iterator


def _is_ascii(path: Path) -> bool:
    try:
        str(path).encode("ascii")
    except UnicodeEncodeError:
        return False
    return True


@contextmanager
def native_io_paths(input_path: Path, output_path: Path | None = None) -> Iterator[tuple[Path, Path | None]]:
    """Yield native-safe paths and publish a staged output only on clean exit."""
    temporary_paths: list[Path] = []
    native_input = input_path
    native_output = output_path
    staged_output: Path | None = None

    try:
        if not _is_ascii(input_path):
            with tempfile.NamedTemporaryFile(prefix="vision_sim_in_", suffix=input_path.suffix, delete=False) as fp:
                native_input = Path(fp.name)
            temporary_paths.append(native_input)
            shutil.copyfile(input_path, native_input)

        if output_path is not None and not _is_ascii(output_path):
            with tempfile.NamedTemporaryFile(prefix="vision_sim_out_", suffix=output_path.suffix, delete=False) as fp:
                staged_output = Path(fp.name)
            temporary_paths.append(staged_output)
            native_output = staged_output

        yield native_input, native_output

        if staged_output is not None and output_path is not None:
            output_path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(staged_output, output_path)
    finally:
        for path in temporary_paths:
            path.unlink(missing_ok=True)
