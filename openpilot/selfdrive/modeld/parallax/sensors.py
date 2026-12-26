"""Camera-side preparation, called once during the Jetlink warp for eligible frames."""
from functools import partial
import os
import time

import numpy as np

from openpilot.common.time_helpers import boottime_ns


class Sensors:
  def __init__(self, messaging, log):
    self.log = log
    self.side = self.audio = None
    self.next_log = 0.
    # Load the sampler and its static projection tables before the camera loop.
    # Leave calibration, pixels and microphone history to the real frame.
    try:
      from .vision import side  # noqa: F401
    except Exception:
      log.exception('Parallax side preload failed, will retry on first sample')
    if os.getenv('CARROT_PARALLAX_AUDIO', '1') == '1':
      try:
        from .audio import AudioBuffer
        self.mic = messaging.sub_sock('rawAudioData', conflate=False)
        self.alert = messaging.sub_sock('selfdriveState', conflate=False)
        self.drain = messaging.drain_sock
        self.audio = AudioBuffer()
      except Exception:
        log.exception('Parallax microphone unavailable')

  def _features(self, frames, alerts, timestamp):
    try:
      return self.audio.step(frames, alerts, timestamp, self.log.error)
    except Exception:
      self.audio.reset()
      return None

  def read_audio(self, *, active=True, defer=False):
    if self.audio is not None:
      try:
        frames, alerts = self.drain(self.mic), self.drain(self.alert)
        if not active:
          # Discard queued samples while off. Do not carry audio into the next session.
          if self.audio.total:
            self.audio.reset()
          return None
        # Freeze the same microphone batch and timestamp before warp submission.
        # Only the CPU feature extraction can run during the asynchronous GPU work.
        batch = partial(self._features, frames, alerts, boottime_ns())
        return batch if defer else batch()
      except Exception:
        self.audio.reset()
    return None

  def strips(self, buf, intrinsics, rpy, *, wide=False):
    try:
      from .vision.side import SideStrips
      if self.side is None or not np.array_equal(self.side.intrinsics, intrinsics):
        self.side = SideStrips(intrinsics)
      self.side.calibrate(rpy)
      luma = np.frombuffer(buf.data, np.uint8, count=buf.stride * buf.height).reshape(buf.height, buf.stride)[:, :buf.width]
      return self.side.extract(luma, wide=wide)
    except Exception:
      # Do not use stale side pixels or take down the normal model.
      if time.monotonic() >= self.next_log:
        self.log.exception('Discarding Parallax sensor frame')
        self.next_log = time.monotonic() + 10
      return None

  def local(self, req, buf, intrinsics, rpy, audio):
    strips = self.strips(buf, intrinsics, rpy, wide=True)
    if strips is None:
      return None
    if audio is not None:
      # Match V2 add_sensors. A masked step must not enter adjacent convolution windows.
      mel, ok = audio
      audio = np.where(ok[:, None], mel, 0.), ok
    return (*req, strips, audio)

  def prepare(self, sample, buf, intrinsics, rpy, audio):
    from jetlink.parallax_wire import add_sensors
    if callable(audio):
      audio = audio()
    strips = self.strips(buf, intrinsics, rpy)
    if strips is None:
      return None
    add_sensors(sample, strips, audio)
    return sample
