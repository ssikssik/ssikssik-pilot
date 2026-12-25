"""Optional ARM64 acceleration for the 3D Surround sedan batch."""
from __future__ import annotations

import ctypes as ct
from functools import lru_cache
from pathlib import Path
import platform
import sys

_Point = ct.c_double * 3


class _Face(ct.Structure):
    _fields_ = [("indices", ct.c_uint32 * 4), ("color", ct.c_uint8 * 4)]


def _bind(path, raylib):
    vertex = int(raylib.ffi.cast("uintptr_t", raylib.rlVertex3f))
    color = int(raylib.ffi.cast("uintptr_t", raylib.rlColor4ub))
    if not vertex or not color or ct.sizeof(_Point) != 24 or ct.sizeof(_Face) != 20:
        raise ValueError("Unsupported sedan batch ABI")
    draw = ct.CDLL(str(path)).cluster_sedan_v1
    draw.argtypes = [
        ct.POINTER(_Point), ct.c_size_t, ct.POINTER(_Face), ct.c_size_t, ct.POINTER(_Point),
        *([ct.c_double] * 6), ct.c_void_p, ct.c_void_p,
    ]
    draw.restype = ct.c_int
    return draw, vertex, color


@lru_cache(maxsize=1)
def _binding():
    if sys.platform != "linux" or platform.machine() not in ("aarch64", "arm64"):
        return None
    try:
        import raylib
        return _bind(Path(__file__).with_name("native") / "libcluster_sedan_aarch64.so", raylib)
    except (ImportError, OSError, AttributeError, TypeError, ValueError) as exc:
        print(f"[cluster] Rust sedan renderer unavailable ({exc}), using Python", file=sys.stderr)
        return None


@lru_cache(maxsize=8)
def _pack(mesh_factory, shape):
    vertices, faces, edges = mesh_factory(*shape)
    points = (_Point * len(vertices))(*(_Point(v.x, v.y, v.z) for v in vertices))
    panels = (_Face * len(faces))(*(_Face((a, b, c, d), rgba) for a, b, c, d, rgba in faces))
    return points, panels, edges


def draw_sedan_batch(rl, mesh_factory, shape, pose):
    """Return transformed points for outlines, or None to use the Python renderer."""
    if not hasattr(rl, "ffi"):
        return None
    binding = _binding()
    if binding is None:
        return None
    draw, vertex, color = binding
    local, panels, edges = _pack(mesh_factory, shape)
    world = type(local)()  # Never share writable buffers across draws.
    rl.rl_begin(rl.RL_QUADS)
    try:
        result = draw(local, len(local), panels, len(panels), world, *pose, vertex, color)
    finally:
        rl.rl_end()
    if result != 0:
        return None
    return world, edges
