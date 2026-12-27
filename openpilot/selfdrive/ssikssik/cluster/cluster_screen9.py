"""Optional shared, stateless Rust library for the display-only screen 9 additions."""
from __future__ import annotations

import ctypes as ct
from functools import lru_cache
from pathlib import Path
import platform
import sys


def _load():
    if sys.platform == "linux" and platform.machine() in ("aarch64", "arm64"):
        return ct.CDLL(str(Path(__file__).with_name("native") / "libcluster_screen9_aarch64.so"))
    return None


@lru_cache(maxsize=1)
def native_screen9():
    """Resolve the device ABI once. Other platforms use the reference renderer."""
    try:
        lib = _load()
        if lib is not None:
            version = lib.cluster9_abi
            version.argtypes = []
            version.restype = ct.c_uint32
            if version() != 1:
                raise ValueError("unsupported screen 9 ABI")
        return lib
    except (OSError, AttributeError, TypeError, ValueError) as exc:
        print(f"[cluster] Rust screen 9 unavailable ({exc}), using Python", file=sys.stderr)
        return None


# The shape callbacks take raylib structs by value. Keep the owning module
# alive while the function addresses are cached. No Python callbacks per vertex.
_SHAPES = ("DrawTriangle", "DrawLineEx", "DrawRectangleRounded", "DrawRing",
           "DrawCircleV", "DrawRectangleGradientEx", "DrawRectangle")


class _Canvas(ct.Structure):
    _fields_ = [(name, ct.c_void_p) for name in _SHAPES]


@lru_cache(maxsize=1)
def _hud_binding():
    lib = native_screen9()
    if lib is None:
        return None
    try:
        import raylib
        ffi = raylib.ffi
        if (ffi.sizeof("Vector2"), ffi.sizeof("Rectangle"), ffi.sizeof("Color")) != (8, 16, 4):
            return None
        functions = [int(ffi.cast("uintptr_t", getattr(raylib, name))) for name in _SHAPES]
        if not all(functions):
            return None
        lib.cluster9_hud_v1.argtypes = [ct.POINTER(_Canvas), ct.c_bool, ct.c_int, ct.c_int,
                                       ct.c_bool, ct.c_int, ct.c_int, ct.c_int, ct.c_double, ct.c_double]
        lib.cluster9_hud_v1.restype = ct.c_int
        lib.cluster9_glow_v1.argtypes = [ct.POINTER(_Canvas), ct.c_bool, ct.c_double]
        lib.cluster9_glow_v1.restype = ct.c_int
        return raylib, lib, _Canvas(*functions)
    except (ImportError, OSError, AttributeError, TypeError, ValueError):
        return None


def _canvas(rl, renderer):
    if not renderer._window_open:
        return None
    binding = _hud_binding()
    if binding is not None and getattr(rl, "raylib", None) is binding[0]:
        return binding
    return None


def draw_warning(rl, renderer, right, pulse):
    binding = _canvas(rl, renderer)
    return binding is not None and binding[1].cluster9_glow_v1(binding[2], right, pulse) == 1


def draw_status(rl, renderer, state, lanes, hint, dark, korean, right, muted):
    """Batch lane geometry and both icons. Font measurements stay in the shared text renderer."""
    binding = _canvas(rl, renderer)
    if binding is None:
        return None
    _, lib, canvas = binding
    speed, steering = ("가감속", "조향") if korean else ("Speed", "Steering")
    wheel, longitudinal = state.assist_activity or (None, None)
    speed_x = right - renderer._measure_text(speed, 27)[0] - 29
    steering_x = speed_x - 52 - renderer._measure_text(steering, 27)[0] - 29
    result = lib.cluster9_hud_v1(
        canvas, dark, lanes.total if lanes else 0, lanes.current if lanes else 0,
        bool(lanes and lanes.estimated), hint or 0, -1 if longitudinal is None else int(longitudinal),
        -1 if wheel is None else int(wheel), speed_x, steering_x,
    )
    if result < 0:
        return None
    renderer._draw_text(speed, right, 58, 27, muted, anchor="right")
    renderer._draw_text(steering, speed_x - 52, 58, 27, muted, anchor="right")
    return result
