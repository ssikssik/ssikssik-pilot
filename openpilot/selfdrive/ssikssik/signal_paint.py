"""Find a transverse white bar with a separate zebra pattern beyond it.

Only the native road frame is used. The result is pixel evidence, never a
distance, signal colour, or request for braking.
"""
import numpy as np


def _runs(mask):
  return np.flatnonzero(np.diff(mask.astype(np.int8), prepend=0, append=0)).reshape(-1, 2)


def _zebra(row):
  runs = _runs(row)
  for i in range(len(runs)-3):
    group = runs[i:i+4]
    if not group[0, 0] < 80 < group[-1, 1]:
      continue
    steps = np.diff(group[:, 0])
    period = int(group[-1, 0]-group[0, 0])/3
    widths = group[:, 1]-group[:, 0]
    if (6 <= period <= 40 and np.all(abs(steps-period) <= .2*period)
        and np.all((widths >= .25*period) & (widths <= .75*period))):
      return 4*period
  return None


def paint_rows(rgb):
  if rgb.shape != (760, 1344, 3) or rgb.dtype != np.uint8:
    return None
  # Subsample the central 640 pixels. Reject glare of a single colour.
  strip = rgb[350:700, 352:996:4]
  a, b, c = strip.transpose(2, 0, 1)
  lo = np.minimum(np.minimum(a, b), c)
  white = (lo >= 96) & (np.maximum(np.maximum(a, b), c)-lo <= 55)
  bars = _runs(white[:, 72:89].all(axis=1))
  if len(bars) > 5:
    return None
  result = None
  for top, end in bars:
    if top < 40 or end >= 347 or not 2 <= end-top <= 26:
      continue
    mid = (top+end-1)//2
    # Both edges must contrast with the asphalt across the central span.
    span = 0
    for dx in range(65):
      if not all(white[mid, x] and int(lo[mid, x])-int(max(lo[top-2, x], lo[end+1, x])) >= 30 for x in (80-dx, 80+dx)):
        break
      span = 4*dx
    if span < 44:
      continue
    for row in range(top-4, max(1, top-80), -2):
      pitch = _zebra(white[row])
      if pitch is None or _zebra(white[row-1]) != pitch:
        continue
      if result is not None:  # Multiple candidate bars are ambiguous.
        return None
      result = [int(end+349), int(top+350), span, int(row+350), pitch]
      break
  return result
