"""Facts recorded with every run: code version and input checksums (rule 3)."""

from __future__ import annotations

import subprocess
from pathlib import Path


def git_commit() -> str:
    """Full hash of the checked-out commit."""
    return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()


def git_dirty() -> bool:
    """Whether the working tree has uncommitted changes, untracked files included."""
    return bool(subprocess.check_output(["git", "status", "--porcelain"], text=True).strip())


def recorded_sha256(path: Path, sums_file: Path) -> str:
    """The checksum of ``path`` as listed in a ``sha256sum`` file such as data/SHA256SUMS.

    The file's entries are relative to the directory holding it. This looks the
    checksum up; it does not recompute it (``sha256sum -c`` or the slow tests
    do that).

    Raises:
        KeyError: If ``path`` is not listed.
    """
    entries = {}
    for line in sums_file.read_text().splitlines():
        digest, name = line.split(" *", 1)
        entries[(sums_file.parent / name).resolve()] = digest
    return entries[path.resolve()]
