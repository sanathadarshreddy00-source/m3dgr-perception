"""Read and write trajectories in TUM format.

One pose per line: ``t x y z qx qy qz qw``, with ``t`` in seconds, the
translation in metres and the rotation as a unit quaternion, scalar last. The
pose is ``T_world_body``: ``(x, y, z)`` is the body's origin in the world frame.

Times are written from the integer nanoseconds as an exact decimal, never
through a float: a float64 holding a Unix time in seconds resolves only about
0.2 µs.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from m3dgr.core.types import Trajectory


def format_stamp_ns(stamp_ns: int) -> str:
    """Format a non-negative time in ns as exact decimal seconds, e.g. ``1.000000005``."""
    if stamp_ns < 0:
        raise ValueError(f"negative time {stamp_ns} ns")
    return f"{stamp_ns // 1_000_000_000}.{stamp_ns % 1_000_000_000:09d}"


def parse_stamp_ns(text: str) -> int:
    """Parse decimal seconds such as ``1.000000005`` into exact ns.

    Raises:
        ValueError: If the text is not plain decimal seconds or has more than 9
            decimals (ns would be lost).
    """
    whole, _, frac = text.partition(".")
    if not whole.isdigit() or (frac and not frac.isdigit()) or len(frac) > 9:
        raise ValueError(f"not decimal seconds with at most 9 decimals: {text!r}")
    return int(whole) * 1_000_000_000 + int(frac.ljust(9, "0"))


def write_tum(trajectory: Trajectory, path: Path) -> None:
    """Write ``trajectory`` to ``path``, with a comment line naming its frames.

    Values are written with ``repr``, which reads back to the identical float.
    """
    T = trajectory.T_world_body
    quats = Rotation.from_matrix(T[:, :3, :3]).as_quat()  # (x, y, z, w)
    lines = [
        f"# T_{trajectory.world_frame}_{trajectory.body_frame}: t[s] x y z qx qy qz qw [m]",
    ]
    for stamp, pose, q in zip(trajectory.stamps_ns, T, quats, strict=True):
        values = [*pose[:3, 3], *q]
        lines.append(" ".join([format_stamp_ns(int(stamp)), *(repr(float(v)) for v in values)]))
    # Fixed line ending: the same bytes on Windows and Linux.
    path.write_text("\n".join(lines) + "\n", newline="\n")


def read_tum(path: Path, world_frame: str, body_frame: str) -> Trajectory:
    """Read a TUM file into a :class:`Trajectory` with the given frame names.

    Lines starting with ``#`` are comments. If the file starts with the header
    that :func:`write_tum` writes, its frame names must match the arguments.

    Raises:
        ValueError: On a malformed line, a header naming other frames, or any
            check of :class:`Trajectory` (e.g. timestamps not increasing).
    """
    lines = path.read_text().splitlines()
    expected = f"# T_{world_frame}_{body_frame}:"
    if lines and lines[0].startswith("# T_") and not lines[0].startswith(expected):
        raise ValueError(f"{path}: header {lines[0]!r} does not name T_{world_frame}_{body_frame}")
    stamps: list[int] = []
    values: list[list[float]] = []
    for number, line in enumerate(lines, start=1):
        if not line.strip() or line.startswith("#"):
            continue
        fields = line.split()
        if len(fields) != 8:
            raise ValueError(f"{path}:{number}: expected 8 values, got {len(fields)}")
        stamps.append(parse_stamp_ns(fields[0]))
        values.append([float(v) for v in fields[1:]])
    data = np.array(values, dtype=np.float64).reshape(-1, 7)
    T = np.tile(np.eye(4), (len(data), 1, 1))
    T[:, :3, :3] = Rotation.from_quat(data[:, 3:]).as_matrix()  # (x, y, z, w), normalised
    T[:, :3, 3] = data[:, :3]
    return Trajectory(
        stamps_ns=np.array(stamps, dtype=np.int64),
        T_world_body=T,
        world_frame=world_frame,
        body_frame=body_frame,
    )
