"""Small native display helpers. Older installations and desktops keep the Python path."""
from __future__ import annotations

import ctypes as ct
from functools import lru_cache
from pathlib import Path
import platform
import sys


@lru_cache(maxsize=1)
def native_platform():
    if sys.platform != "linux" or platform.machine() not in ("aarch64", "arm64"):
        return None
    try:
        lib = ct.CDLL(str(Path(__file__).with_name("native") / "libcluster_platform_aarch64.so"))
        for name, result, args in (
            ("usb_may_exist", ct.c_bool, [ct.c_uint16]),
            ("light_new", ct.c_void_p, []),
            ("light_free", None, [ct.c_void_p]),
            ("light_sample", ct.c_int, [ct.c_void_p, ct.c_uint16, ct.c_bool, ct.c_double]),
            ("light_day", ct.c_bool, [ct.c_uint16] * 3),
            ("brightness", ct.c_int, [ct.c_int, ct.c_int] + [ct.c_uint16] * 3),
        ):
            fn = getattr(lib, f"cluster_{name}_v1")
            fn.argtypes, fn.restype = args, result
        return lib
    except (OSError, AttributeError) as exc:
        print(f"[cluster] Rust display helpers unavailable ({exc}), using Python", file=sys.stderr)
        return None
