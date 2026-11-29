"""Write trajectories in TUM format.

One pose per line: ``t x y z qx qy qz qw``, with ``t`` in seconds, the
translation in metres and the rotation as a unit quaternion, scalar last. The
pose is ``T_world_body``: ``(x, y, z)`` is the body's origin in the world frame.

Times are written from the integer nanoseconds as an exact decimal, never
through a float: a float64 holding a Unix time in seconds resolves only about
0.2 µs.
"""

from __future__ import annotations

from pathlib import Path

from scipy.spatial.transform import Rotation

from m3dgr.core.types import Trajectory


def format_stamp_ns(stamp_ns: int) -> str:
    """Format a non-negative time in ns as exact decimal seconds, e.g. ``1.000000005``."""
    if stamp_ns < 0:
        raise ValueError(f"negative time {stamp_ns} ns")
    return f"{stamp_ns // 1_000_000_000}.{stamp_ns % 1_000_000_000:09d}"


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
