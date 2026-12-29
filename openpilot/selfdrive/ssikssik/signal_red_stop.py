"""Keep an existing model stop through a turn prediction. Never locate a line from a lamp."""


import math


def valid_index(value):
  return type(value) is int and 0 <= value < 2**63


def valid_number(value):
  return (type(value) is int or isinstance(value, float)) and math.isfinite(value)


def valid_track_numbers(track):
  # JSON booleans act like numbers in Python. Neither they nor strings
  # or rounded identifiers are valid camera observations.
  e = track['evidence']
  return (valid_index(track['id']) and valid_index(track['observations'])
          and valid_number(track['age']) and track['age'] >= 0
          and len(track['box']) == 4 and all(map(valid_number, track['box']))
          and all(key not in e or valid_number(e[key])
                  for key in ('quality', 'red_score', 'green_score', 'match_score', 'core_diameter')))


def _direct_red(tracks):
  match = _red_track(tracks, template=False)
  return match[:4] if match else None


def _red_track(tracks, *, template):
  ids = set()
  candidates = []
  for t in tracks:
    track_id, b, e = t['id'], t['box'], t['evidence']
    if (not valid_track_numbers(t) or track_id in ids
        or not 0 <= b[0] < b[2] <= 1344 or not 0 <= b[1] < b[3] <= 760):
      return None
    ids.add(track_id)
    center = (b[0]+b[2])/2
    if .25*1344 <= center <= .8*1344 and (e['raw'] == 'green' or t['state'] == 'green'):
      return None
    source_ok = (e.get('source') == 'causal_template' and .95 <= e.get('match_score', 0) <= 1
                 if template else e.get('source') in ('night_lamp_core', 'detected'))
    if (t['age'] == 0 and t['state'] == e['raw'] == 'red' and t['observations'] >= 3
        and source_ok
        and .7 <= e.get('quality', 0) <= 1 and .7 <= e.get('red_score', 0) <= 1
        and 0 <= e.get('green_score', 1) < .08
        and .4*1344 <= center <= .6*1344 and (b[1]+b[3])/2 < 380):
      candidates.append((abs(center-672), track_id, center, (b[1]+b[3])/2, b[2]-b[0], b[3]-b[1]))
  return min(candidates) if candidates else None


class RedStop:
  def __init__(self):
    self.reset()

  @staticmethod
  def approaching_turn(speed, distance, x, y, first, last, left, right):
    # Only the narrow bend before the ordinary 5 m turn threshold. The
    # predicted endpoint must still agree with the existing stopping range.
    return (3. <= speed < 25/3.6 and 10. < distance <= 40. and abs(x-distance) <= 4.
            and 3. <= abs(y) < 5. and 0. <= last < min(5., first)
            and left != right and right == (y > 0))

  def reset(self):
    self.key = None
    self.frame = self.stamp = self.now = -1
    self.count = 0
    self.x = self.y = self.width = self.height = self.since = 0.
    self.confirmed = None
    self.direct_stamp = self.path_stamp = -1.
    self.bridge_right = None
    self.retaining = False
    return False

  def update(self, observation, now, *, eligible, model_stop, turning_path, transition=False):
    if not eligible or not (model_stop or turning_path or transition):
      return self.reset()
    try:
      stamp, frame, session = observation['timestamp'], observation['frame_id'], observation['session']
      if (type(observation['version']) is not int or observation['version'] != 1
          or observation['stream'] != 'road' or observation['size'] != [1344, 760]
          or not isinstance(session, str) or not session or not valid_index(frame) or not valid_number(stamp)
          or not 0 <= now-stamp <= .2 or stamp < 0 or now < self.now):
        return self.reset()
      tracks = observation['tracks']
      if transition and not model_stop and len(tracks) != 1:
        return self.reset()
      match = _red_track(tracks, template=False)
      # A single matched frame can only consume the previous direct sample's
      # original 200 ms lifetime. It cannot begin, confirm or renew a stop.
      template = match is None
      if (template and transition and not model_stop and turning_path and self.retaining
          and now-self.direct_stamp <= .2 and stamp-self.direct_stamp <= .1
          and (self.stamp == self.direct_stamp or frame == self.frame)):
        match = _red_track(tracks, template=True)
      if match is None:
        return self.reset()
      _, tid, x, y, width, height = match
      key = session, tid
      if self.key == key and (frame < self.frame or stamp < self.stamp or (frame == self.frame) != (stamp == self.stamp)):
        return self.reset()
      if self.key == key and frame == self.frame and template != (self.stamp != self.direct_stamp):
        return self.reset()
      if template and (key != self.key or abs(x-self.x) > 8 or abs(y-self.y) > 8 or stamp <= self.direct_stamp
                       or not .8*self.width <= width <= 1.25*self.width or not .8*self.height <= height <= 1.25*self.height):
        return self.reset()
      if (self.key != key or stamp-self.direct_stamp > .2 or abs(x-self.x) > 32 or abs(y-self.y) > 32):
        self.reset()
        self.since = stamp
      if frame != self.frame:
        self.key, self.stamp, self.frame = key, stamp, frame
        if not template:
          self.count += 1
          self.direct_stamp, self.x, self.y = stamp, x, y
          self.width, self.height = width, height
      self.now = now
      self.retaining = not model_stop and turning_path
      if model_stop or not transition:
        self.path_stamp = stamp
      elif now-self.path_stamp > 1.:
        return self.reset()
      if model_stop:
        self.bridge_right = None
        if self.count >= 5 and stamp-self.since >= .25-1e-9:
          self.confirmed = stamp
        return False
      # Never build confirmation during a turn or extend its deadline with camera votes.
      if self.confirmed is None or now-self.confirmed > 4.:
        return self.reset()
      return self.retaining
    except (KeyError, TypeError, ValueError, OverflowError, IndexError, AttributeError):
      return self.reset()
