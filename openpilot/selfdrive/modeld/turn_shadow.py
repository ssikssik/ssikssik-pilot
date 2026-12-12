"""Read-only N16/internal curvature comparison using the identical camera exposures."""
import json
import os
import socket
import time

ADDRESS = '\0carrot.n16.turn-shadow'
N16_SHA = '01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a'


def send_context(sock, main, extra, transforms, **context):
  try:
    payload = dict(context, frame=main.frame_id, extra=extra.frame_id, eof=main.timestamp_eof,
                   extra_eof=extra.timestamp_eof, transforms={k: v.tolist() for k, v in transforms.items()})
    sock.sendto(json.dumps(payload, allow_nan=False).encode(), socket.MSG_DONTWAIT, ADDRESS)
  except (OSError, ValueError, TypeError):
    pass  # An absent or lagging observer must never hold up a live publication.


def matched_frames(client, wide, sock, first, receive_pair):
  """Merge the independent camera and model streams by exposure, discarding unmatched frames."""
  sample = first
  pair = None
  while True:
    if sample is None:
      sample = json.loads(sock.recv(8192))
    if time.monotonic_ns() - sample['eof'] > 200_000_000:
      sample = None
      continue
    if pair is None:
      pair = receive_pair(client, wide)
      if pair is None:
        continue
    _, main, _, extra = pair
    if main.timestamp_eof < sample['eof']:
      pair = None
      continue
    if main.timestamp_eof > sample['eof']:
      sample = None
      continue
    same_pair = (main.frame_id, extra.frame_id, extra.timestamp_eof) == (sample['frame'], sample['extra'], sample['extra_eof'])
    if same_pair and 0 <= time.monotonic_ns() - main.timestamp_eof <= 200_000_000:
      yield sample, pair
    pair = sample = None


def main():
  import numpy as np
  from msgq.visionipc import VisionIpcClient, VisionStreamType
  from openpilot.cereal import log
  from openpilot.common.internal_model_catalog import effective_id
  from openpilot.common.swaglog import cloudlog
  from openpilot.selfdrive.modeld.camera_sync import receive_camera_pair
  from openpilot.selfdrive.modeld.modeld import ModelState, get_action_from_model, get_lat_smooth_seconds_dynamic

  os.nice(10)
  with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
    sock.bind(ADDRESS)
    first = json.loads(sock.recv(8192))  # Allocate GPU resources only once N16 is supplying outputs.
    road = VisionStreamType.VISION_STREAM_ROAD
    wide = VisionStreamType.VISION_STREAM_WIDE_ROAD
    client = VisionIpcClient('camerad', wide if first['main_wide'] else road, True)
    extra = VisionIpcClient('camerad', wide, True) if first['dual'] else None
    for stream in (client, extra):
      if stream is not None:
        while not stream.connect(False):
          time.sleep(.1)

    model = ModelState(client.width, client.height, False, enable_shadow=False)
    internal_id = effective_id()
    prev_frame = prev_extra = prev_eof = None
    contiguous = slow_frames = 0
    resume_ns = 0
    previous = log.ModelDataV2.Action()
    for s, (buf, _, wide_buf, _) in matched_frames(client, extra, sock, first, receive_camera_pair):
      if (s['main_wide'], s['dual']) != (first['main_wide'], first['dual']):
        return
      if s['eof'] < resume_ns:
        continue
      slow_frames = slow_frames + 1 if s['frame_drops'] or s['n16_ms'] > 50 else 0
      if slow_frames >= 3:
        cloudlog.event('jetsonTurnComparisonPaused', frame=s['frame'], n16_ms=s['n16_ms'])
        resume_ns = s['eof'] + 10_000_000_000
        slow_frames = 0
        continue
      if prev_frame is not None and (s['frame'] != prev_frame + 1 or s['extra'] != prev_extra + 1 or
                                     not 0 < s['eof'] - prev_eof < 150_000_000):
        model.reset()
        previous = log.ModelDataV2.Action()
        contiguous = 0
      prev_frame, prev_extra, prev_eof = s['frame'], s['extra'], s['eof']
      inputs = {k: np.asarray(s[k], dtype=np.float32) for k in ('desire_pulse', 'traffic_convention', 'action_t')}
      if internal_id == 'dtr6':
        if s.get('lateral_control_params') is None:
          continue
        inputs['lateral_control_params'] = np.asarray(s['lateral_control_params'], dtype=np.float32)
      transforms = {k: np.asarray(v, dtype=np.float32) for k, v in s['transforms'].items()}
      output = model.run({'img': buf, 'big_img': wide_buf}, transforms, inputs, False)
      smooth, _, _ = get_lat_smooth_seconds_dynamic(output, s['smooth'])
      previous = get_action_from_model(output, previous, *s['action_t'], s['speed'], smooth, s['stop_speed'])
      contiguous += 1
      cloudlog.event('jetsonTurnComparison', frame=s['frame'], extra_frame=s['extra'], camera_eof=s['eof'],
                     internal_model=internal_id, jetson_model='n16', continuous_frames=contiguous,
                     map_input_nonempty=s['map_nonempty'], lat_active=s['lat_active'], steering_pressed=s['pressed'], n16_ms=s['n16_ms'],
                     desire=int(np.argmax(s['desire_pulse'])), distance_m=s['distance'], speed_ms=s['speed'],
                     jetson_curvature=s['curvature'], internal_curvature=float(previous.desiredCurvature))


if __name__ == '__main__':
  main()
