from openpilot.selfdrive.controls.lib.model_restart import ModelRestart


def test_holds_from_an_outage_in_park_until_the_new_model_has_settled():
  restart = ModelRestart()
  assert not restart.update(False, True, 9., 0., False), 'startup is not a restart'
  assert not restart.update(True, True, 10., 9.9, True)
  # Shifted to D right after modeld stopped.
  assert not restart.update(True, False, 10.1, 9.9, True)
  assert restart.update(True, False, 10.3, 9.9, True)
  # Back, but not valid yet.
  assert restart.update(True, False, 20., 19.95, False)
  assert restart.update(True, False, 26., 25.95, False)
  assert restart.update(True, False, 27., 26.95, True)
  assert restart.update(True, False, 31.9, 31.85, True)
  # A second gap starts the wait over.
  assert restart.update(True, False, 32.5, 31.9, True)
  assert restart.update(True, False, 33., 32.95, True)
  assert restart.update(True, False, 37.9, 37.85, True)
  # Stopped again just before the end: the last frame does not run out the wait.
  assert restart.update(True, False, 38.1, 37.85, True)
  assert restart.update(True, False, 38.2, 37.85, True)
  assert restart.update(True, False, 40., 39.95, True)
  assert restart.update(True, False, 44.9, 44.85, True)
  assert not restart.update(True, False, 45.1, 45.05, True)


def test_a_last_frame_after_the_shift_to_drive_still_counts_as_park():
  restart = ModelRestart()
  assert not restart.update(True, True, 10., 9.95, True)
  assert not restart.update(True, False, 10.1, 10.05, True)
  assert restart.update(True, False, 10.4, 10.05, True)


def test_a_model_failure_while_driving_keeps_its_existing_handling():
  restart = ModelRestart()
  assert not restart.update(True, False, 5., 5., True)
  assert not restart.update(True, False, 10., 5., False)
  # Park during the outage does not make it one that began there.
  assert not restart.update(True, True, 10.1, 5., False)
  assert not restart.update(True, False, 10.2, 5., False)
  assert not restart.update(True, False, 20., 19.95, True)
