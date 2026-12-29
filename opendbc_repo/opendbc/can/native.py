"""Optional native CAN loops, selected once when the process starts."""
import os

pack = raw_values = compile_layout = raw_values_layout = None
Decoder = prepare = publish = None
if os.environ.get("CARROT_NATIVE_CPU", "1") != "0":
  try:
    from ._can_native import pack as pack, raw_values as raw_values
    from ._can_native import Decoder as Decoder
    from ._can_native import prepare as prepare
    from ._can_native import publish as publish
  except ImportError:
    pass
  # Imported separately so a module built before these existed still provides the functions above.
  try:
    from ._can_native import compile_layout as compile_layout, raw_values_layout as raw_values_layout
  except ImportError:
    compile_layout = raw_values_layout = None

BACKEND = "cython" if pack is not None else "python"
