"""Keep an existing model stop through a turn prediction. Never locate a line from a lamp."""


def _direct_red(tracks):
  ids = set()
  candidates = []
  for t in tracks:
    track_id, b, e = t['id'], t['box'], t['evidence']
    if (type(track_id) is not int or track_id < 0 or track_id in ids
        or len(b) != 4 or not 0 <= b[0] < b[2] <= 1344 or not 0 <= b[1] < b[3] <= 760):
      return None
    ids.add(track_id)
    center = (b[0]+b[2])/2
    if .25*1344 <= center <= .8*1344 and (e['raw'] == 'green' or t['state'] == 'green'):
      return None
    if (t['age'] == 0 and t['state'] == e['raw'] == 'red' and t['observations'] >= 3
        and e.get('source') in ('night_lamp_core', 'detected')
        and .7 <= e.get('quality', 0) <= 1 and .7 <= e.get('red_score', 0) <= 1
        and 0 <= e.get('green_score', 1) < .08
        and .4*1344 <= center <= .6*1344 and (b[1]+b[3])/2 < 380):
      candidates.append((abs(center-672), track_id, center, (b[1]+b[3])/2))
  return min(candidates) if candidates else None


class RedStop:
  def __init__(self):
    self.reset()

  def reset(self):
    self.key = None
    self.frame = self.stamp = self.now = -1
    self.count = 0
    self.x = self.y = self.since = 0.
    self.confirmed = None
    return False

  def update(self, observation, now, *, eligible, model_stop, turning_path):
    if not eligible or not (model_stop or turning_path):
      return self.reset()
    try:
      stamp, frame, session = observation['timestamp'], observation['frame_id'], observation['session']
      if (observation['version'] != 1 or observation['stream'] != 'road' or observation['size'] != [1344, 760]
          or not isinstance(session, str) or not session or type(frame) is not int or frame < 0
          or not 0 <= now-stamp <= .2 or stamp < 0 or now < self.now):
        return self.reset()
      match = _direct_red(observation['tracks'])
      if match is None:
        return self.reset()
      _, tid, x, y = match
      key = session, tid
      if self.key == key and (frame < self.frame or stamp < self.stamp or (frame == self.frame) != (stamp == self.stamp)):
        return self.reset()
      if (self.key != key or stamp-self.stamp > .2 or abs(x-self.x) > 32 or abs(y-self.y) > 32):
        self.reset()
        self.since = stamp
      if frame != self.frame:
        self.count += 1
        self.key, self.stamp, self.frame, self.x, self.y = key, stamp, frame, x, y
      self.now = now
      if model_stop:
        if self.count >= 5 and stamp-self.since >= .25-1e-9:
          self.confirmed = stamp
        return False
      # Never build confirmation during a turn or extend its deadline with camera votes.
      if self.confirmed is None or now-self.confirmed > 4.:
        return self.reset()
      return True
    except (KeyError, TypeError, ValueError, IndexError, AttributeError):
      return self.reset()
