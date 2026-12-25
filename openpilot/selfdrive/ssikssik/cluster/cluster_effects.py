"""Optional Rust triangle batches for the surround floor, vehicle shadows and lamps."""
from __future__ import annotations

import ctypes as ct
from functools import lru_cache
from pathlib import Path
import platform
import sys

_Rgba = ct.c_uint8 * 4
_Point = ct.c_double * 3
_XY = ct.c_double * 2
_QuadTransform = ct.c_double * 10
_RadialTransform = ct.c_double * 11


class _Quad(ct.Structure):
    _fields_ = [("points", _Point * 4), ("near", _Rgba), ("far", _Rgba)]


class _Band(ct.Structure):
    _fields_ = [("radius", ct.c_double), ("color", _Rgba)]


def _bind(path, raylib):
    vertex = int(raylib.ffi.cast("uintptr_t", raylib.rlVertex3f))
    color = int(raylib.ffi.cast("uintptr_t", raylib.rlColor4ub))
    if not vertex or not color or ct.sizeof(_Quad) != 104 or ct.sizeof(_Band) != 16:
        raise ValueError("Unsupported effects ABI")
    library = ct.CDLL(str(path))
    library.cluster_quads_v1.argtypes = [
        ct.POINTER(_Quad), ct.c_size_t, ct.POINTER(ct.c_double), ct.c_void_p, ct.c_void_p,
    ]
    library.cluster_radial_v1.argtypes = [
        ct.POINTER(_XY), ct.c_size_t, ct.POINTER(_Band), ct.c_size_t,
        ct.POINTER(ct.c_double), ct.c_void_p, ct.c_void_p,
    ]
    library.cluster_quads_v1.restype = library.cluster_radial_v1.restype = ct.c_int
    return raylib, library, vertex, color


@lru_cache(maxsize=1)
def _binding():
    if sys.platform != "linux" or platform.machine() not in ("aarch64", "arm64"):
        return None
    try:
        import raylib
        return _bind(Path(__file__).with_name("native") / "libcluster_effects_aarch64.so", raylib)
    except (ImportError, OSError, AttributeError, TypeError, ValueError) as exc:
        print(f"[cluster] Rust effects unavailable ({exc}), using Python", file=sys.stderr)
        return None


@lru_cache(maxsize=16)
def _quads(factory, key):
    # Only immutable templates are cached. Every frame supplies a new transform.
    faces = factory(*key)
    return (_Quad * len(faces))(*(_Quad((_Point * 4)(*(_Point(*p) for p in points)), near, far)
                                  for points, near, far in faces))


@lru_cache(maxsize=2)
def _rim(points):
    return (_XY * len(points))(*(_XY(*p) for p in points))


@lru_cache(maxsize=48)
def _bands(falloff, rgb, alpha):
    return (_Band * len(falloff))(*(_Band(radius, (*rgb, round(alpha * opacity))) for radius, opacity in falloff))


def draw_quads(rl, factory, key, transform):
    binding = _binding()
    if binding is None or getattr(rl, "raylib", None) is not binding[0]:
        return False
    _, library, vertex, color = binding
    faces = _quads(factory, key)
    pose = _QuadTransform(*transform)
    rl.rl_begin(rl.RL_TRIANGLES)
    try:
        return library.cluster_quads_v1(faces, len(faces), pose, vertex, color) == 0
    finally:
        rl.rl_end()


def draw_radial(rl, vehicle, z, center, radii, rim, falloff, rgb, alpha):
    binding = _binding()
    if binding is None or getattr(rl, "raylib", None) is not binding[0]:
        return False
    _, library, vertex, color = binding
    points = _rim(rim)
    bands = _bands(falloff, rgb, alpha)
    pose = _RadialTransform(vehicle.center.x, vehicle.center.y, vehicle.right_x, vehicle.right_y,
                            vehicle.forward_x, vehicle.forward_y, z, *center, *radii)
    rl.rl_begin(rl.RL_TRIANGLES)
    try:
        return library.cluster_radial_v1(points, len(points), bands, len(bands), pose, vertex, color) == 0
    finally:
        rl.rl_end()
