"""Use Carrot's camera sampling and buffer layout with the ssikssik USB client."""
from pathlib import Path

import numpy as np


def compile_warp(path, cam_w, cam_h, model_w, model_h):
  from tinygrad import Tensor, TinyJit
  from openpilot.selfdrive.modeld.compile_modeld import NV12Frame, make_warp
  from openpilot.selfdrive.modeld.helpers import dump_oob
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

  camera = NV12Frame(cam_w, cam_h, *get_nv12_info(cam_w, cam_h))
  run = TinyJit(make_warp(camera, model_w, model_h, 1), prune=True)
  for _ in range(3):
    transforms = [Tensor(np.eye(3, dtype=np.float32), device='NPY').realize() for _ in range(2)]
    frames = [Tensor(np.zeros(camera.size, np.uint8)).realize() for _ in range(2)]
    result = run(tfm=transforms[0], big_tfm=transforms[1], frame=frames[0], big_frame=frames[1]).realize()
    if result.shape != (2, 6, model_h // 2, model_w // 2) or result.dtype != frames[0].dtype:
      raise ValueError('Unexpected camera warp output')
  with path.open('wb') as out:
    dump_oob(((cam_w, cam_h, model_w, model_h), run), out)


class CameraWarp:
  def __init__(self, path, cam_w, cam_h, model_w, model_h):
    from tinygrad import Tensor, Device
    from openpilot.selfdrive.modeld.helpers import load_oob
    from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

    self.device = Device.DEFAULT
    self.frame_size = get_nv12_info(cam_w, cam_h)[3]
    with path.open('rb') as f:
      geometry, self.run = load_oob(f)
    if geometry != (cam_w, cam_h, model_w, model_h):
      raise ValueError('Camera and Jetlink model geometry differ')
    self.transforms = [np.eye(3, dtype=np.float32) for _ in range(2)]
    self.args = [Tensor(m, device='NPY').realize() for m in self.transforms]
    self.output = memoryview(bytearray(2 * 6 * (model_h // 2) * (model_w // 2)))
    self.frames = {}
    self.pending = None

  def _frame(self, address):
    from tinygrad import Tensor
    if address not in self.frames:
      if len(self.frames) >= 64:
        self.frames.clear()
      self.frames[address] = Tensor.from_blob(address, (self.frame_size,), dtype='uint8', device=self.device)
    return self.frames[address]

  def start(self, frame, big_frame, tfm, big_tfm):
    self.transforms[0][:] = tfm
    self.transforms[1][:] = big_tfm
    self.pending = self.run(tfm=self.args[0], big_tfm=self.args[1], frame=self._frame(frame), big_frame=self._frame(big_frame))

  def wait(self):
    self.pending._buffer().copyout(self.output)
    self.pending = None


if __name__ == '__main__':
  import argparse
  from openpilot.selfdrive.modeld.compile_modeld import _parse_size
  parser = argparse.ArgumentParser()
  parser.add_argument('output', type=Path)
  parser.add_argument('camera', type=_parse_size)
  parser.add_argument('model', type=_parse_size)
  args = parser.parse_args()
  compile_warp(args.output, *args.camera, *args.model)
