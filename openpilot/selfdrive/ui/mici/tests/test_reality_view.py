"""The Reality View turns with the finger, keeps to its own part of the screen, and goes back behind the car"""
import multiprocessing
import os
import tempfile


def view_checks():
  os.environ["OFFSCREEN"] = "1"
  from types import SimpleNamespace
  from unittest.mock import MagicMock, patch
  import numpy as np
  import pyray as rl
  from openpilot.cereal import car
  import openpilot.cereal.messaging as messaging
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.modeld.parallax.reality import memory, pose
  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  with OpenpilotPrefix():
    from openpilot.selfdrive.ui.mici.onroad import reality_view
    from openpilot.system.ui.lib.application import MouseEvent, MousePos, gui_app
    from openpilot.system.ui.lib.scroll_panel2 import AUTO_SCROLL_TC
    gui_app.init_window("reality view test", 60)   # of a comma four
    gear = car.CarState.GearShifter
    now, state = [100.0], SimpleNamespace(vEgo=0.0, gearShifter=gear.drive, brakePressed=True, leftBlinker=False, rightBlinker=False)
    sm = MagicMock(updated={'modelV2': False, 'cameraOdometry': False})
    sm.__getitem__.return_value = state

    def finger(widget, *xs, down=0.0):
      """down: px a step. It moves so slowly that nothing goes on when it is lifted"""
      y = 100.0 + down * np.arange(len(xs))
      for i, x in enumerate(xs):
        t = now[0] + 1000.0 * i
        if i == 1 and max(abs(x - xs[0]), abs(down)) > 13:   # a swipe begins to count after the first few px, as in the lists
          at = MousePos(xs[0] + 13.0 * np.sign(x - xs[0]), y[0] + 13.0 * np.sign(down))
          widget._handle_mouse_event(MouseEvent(at, 0, False, False, True, t - 500.0))
        widget._handle_mouse_event(MouseEvent(MousePos(float(x), y[i]), 0, i == 0, False, True, t))
      return lambda: widget._handle_mouse_event(MouseEvent(MousePos(float(xs[-1]), y[-1]), 0, False, True, False, t + 1.0))

    def wait(widget, seconds):
      for _ in range(round(seconds * gui_app.target_fps)):
        now[0] += 1 / gui_app.target_fps
        widget._update_state()

    with patch.object(reality_view.ui_state, 'sm', sm), patch.object(reality_view.rl, 'get_time', side_effect=lambda: now[0]), \
         patch.object(reality_view.rl, 'get_frame_time', return_value=1 / gui_app.target_fps):
      view = reality_view.RealityView()
      view.set_rect(rl.Rectangle(0, 0, reality_view.WIDTH, 240))
      up = finger(view, 200, 250, 300)
      assert view.swiping and view.swiped and np.isclose(view.angle, -87 * reality_view.SWIPE_ANGLE)
      up()
      assert not view.swiping and view.swiped
      wait(view, 3)
      assert np.isclose(view.angle, -87 * reality_view.SWIPE_ANGLE)
      wait(view, 2)
      assert abs(view.angle) < 0.01  # it goes back, parked too
      state.vEgo = 10.0

      # a flick: the view goes on after it, slower and slower, however fast it was, and a touch stops it
      for speed in (600.0, 6000.0):  # px/s
        for stopped in (False, True):
          at = now[0]
          for k in range(8):
            now[0] = at + k / 120
            view._handle_mouse_event(MouseEvent(MousePos(100.0 + speed * k / 120, 100.0), 0, k == 0, False, True, now[0]))
          view._handle_mouse_event(MouseEvent(MousePos(100.0 + speed * 7 / 120, 100.0), 0, False, True, False, now[0]))
          angles = [view._swiped]
          for _ in range(round((0.1 if stopped else 2.0) * gui_app.target_fps)):
            wait(view, 1 / gui_app.target_fps)
            angles.append(view._swiped)
          steps = -np.diff(angles)
          if stopped:
            up = finger(view, 300)
            wait(view, 0.5)
            assert view.swiped and view._swiped == angles[-1], (speed, view.swiped, view._swiped, angles[-3:])
            up()
            assert view.swiped  # no tap
          else:
            expected = min(speed * AUTO_SCROLL_TC, reality_view.GLIDE_ON[0]) * reality_view.SWIPE_ANGLE
            assert steps[0] > 0 and (np.diff(steps) <= 1e-9).all() and 0.75 * expected < steps.sum() < 1.1 * expected, (speed, steps[:3], steps.sum(), expected)
          wait(view, 20)
          assert abs(view.angle) < 0.01

      # a fast swipe over half to two thirds of the screen: about 45 degrees
      for share, speed in ((0.5, 3000.0), (0.6, 4000.0), (0.66, 8000.0)):
        at, way = now[0], share * reality_view.WIDTH
        for k in range(200):
          now[0] = at + k / 103
          view._handle_mouse_event(MouseEvent(MousePos(60 + min(speed * k / 103, way), 100.0), 0, k == 0, False, True, now[0]))
          if speed * (k + 1) / 103 > way:
            break
        view._handle_mouse_event(MouseEvent(MousePos(60 + min(speed * k / 103, way), 100.0), 0, False, True, False, now[0]))
        wait(view, 1.5)
        assert 35 < abs(np.degrees(view._swiped)) < 52, (share, speed, np.degrees(view._swiped))
        wait(view, 20)

      # half way around the car and up: it glides back, slowly at both ends
      for _ in range(4):
        finger(view, 60, 60 + reality_view.WIDTH * 0.8, down=20.0)()
      start = view.angle, view.height
      wait(view, reality_view.RETURN_SECONDS - 0.1)
      assert (view.angle, view.height) == start and view._wish().angle == start[0]
      angles, asked = [], []
      for _ in range(4 * gui_app.target_fps):
        wait(view, 1 / gui_app.target_fps)
        angles.append(view.angle)
        asked.append(view._wish().angle)
      speeds = np.abs(np.diff(angles)) * gui_app.target_fps
      assert (np.diff(np.abs(angles)) <= 1e-9).all() and view.angle == 0 and np.isclose(view.height, 3.7)
      assert speeds.max() < 1.05 * reality_view.GLIDE_ANGLE and np.abs(np.diff(speeds)).max() < 0.1 * speeds.max()
      # the pictures are asked for where the view will be when the screen shows them
      later = round(reality_view.LEAD_SECONDS * gui_app.target_fps)
      assert np.abs(np.array(asked[:-later]) - angles[later:]).max() < 0.4 * np.abs(np.array(angles[:-later]) - angles[later:]).max()
      assert asked[-1] == 0

      for _ in range(3):
        finger(view, 60, 450)()
      wait(view, 4)
      assert view._glide is not None and view.angle != 0
      held = view.angle
      up = finger(view, 200, 200)  # a new touch ends it
      wait(view, 10)
      assert view._glide is None and view.angle == held
      up()
      view._pictures = None
      wait(view, 5)
      finger(view, 200, 205)()  # a tap
      assert not view.swiped and abs(view.angle) < 0.01
      for x in (10, reality_view.WIDTH - 10):  # these swipes are for the home screen and the bookmark
        up = finger(view, x, 268)
        assert not view.swiping and not view.swiped and abs(view.angle) < 0.01
        up()
      finger(view, 200, 200, down=60.0)()  # down: the camera goes up, and comes back too
      assert view.swiped and abs(view.angle) < 0.01 and np.isclose(view.height, 3.7 * 3 ** (47 / 240))
      wait(view, 20)
      assert np.isclose(view.height, 3.7, atol=0.01)
      for down in (-1500.0, 1500.0):
        finger(view, 200, 200, down=down)()
        assert np.isclose(view.height, reality_view.HEIGHT_RANGE[int(down > 0)])
        wait(view, 30)
      state.gearShifter = gear.reverse
      wait(view, 10)
      assert np.isclose(abs(view.angle), np.pi, atol=0.02)

    # a left turn of 270 degrees on a road that goes down: the height of our path goes with the m along it, not with x, which comes back
    angle = np.radians(270) * np.linspace(0, 1, 33) ** 2
    turn = SimpleNamespace(x=10 * np.sin(angle), y=-10 * (1 - np.cos(angle)), z=0.4 * angle)
    path = reality_view.path_of(SimpleNamespace(position=turn))
    np.testing.assert_allclose(path, np.stack((10 * np.sin(angle), 10 * (1 - np.cos(angle)), -0.4 * angle), 1), atol=1e-6)
    assert reality_view.path_of(SimpleNamespace(position=SimpleNamespace(x=[], y=[], z=[]))) is None

    # a flat road
    x = np.linspace(0, 80, 33)

    def flat(nod=0.0, end=80.0):
      far = x * end / 80
      model = SimpleNamespace(position=SimpleNamespace(x=far, y=0 * far, z=far * np.tan(nod)))
      return reality_view.path_of(model)
    # a bump: 1 degree up and down 1.5 times a second. Then a short plan of a car that stops, and a long one again: no slope from before beyond its end
    slopes, times = reality_view.Slopes(), np.arange(0, 4, 0.05)
    ends = np.array([slopes.steady(flat(np.radians(np.sin(2 * np.pi * 1.5 * t))), t)[-1, 2] for t in times])
    assert np.abs(ends[20:]).max() < 0.5 * 80 * np.tan(np.radians(1))
    slopes.steady(flat(np.radians(3), end=5.0), 4.0)
    np.testing.assert_allclose(slopes.steady(flat(), 4.05)[4:, 2], flat()[4:, 2])

    # what the plan does with the speed: at the plan's own points
    model = messaging.new_message('modelV2').modelV2
    model.position.x, model.position.y, model.position.z, model.acceleration.x = x.tolist(), (0 * x).tolist(), (0 * x).tolist(), (-x / 40).tolist()
    accels = reality_view.accels_of(model.as_reader(), reality_view.path_of(model.as_reader()))
    np.testing.assert_allclose(accels[::12], -reality_view.SLOPES_AT[::12] / 40, atol=1e-6)
    model.acceleration.x = []
    assert not reality_view.accels_of(model.as_reader(), reality_view.path_of(model.as_reader())).any()
    green, yellow, orange, red = [40, 225, 130], [255, 210, 0], [255, 130, 0], [235, 45, 40]
    assert reality_view.accel_colors(np.array((2.0, -0.3, -0.7, -1.5, -4.0))).tolist() == [green, green, yellow, orange, red]

    # the lamps, the gear and the turning of the view are those of the picture's moment
    late, lit = reality_view.RealityView(), []
    plan = SimpleNamespace(frameId=0, position=SimpleNamespace(x=x, y=0 * x, z=0 * x),
                           acceleration=SimpleNamespace(x=[]))
    live = {'carState': SimpleNamespace(brakePressed=False, leftBlinker=False, rightBlinker=False, gearShifter=gear.drive, vEgo=10.0),
            'carOutput': SimpleNamespace(actuatorsOutput=SimpleNamespace(accel=0.0)), 'modelV2': plan}
    sm = MagicMock(updated={'modelV2': True, 'cameraOdometry': False})
    sm.__getitem__.side_effect = live.__getitem__
    with patch.object(reality_view.ui_state, 'sm', sm), patch.object(reality_view.rl, 'get_time', side_effect=lambda: now[0]):
      for k in range(60):
        live['carState'].leftBlinker, plan.frameId = k >= 20, k
        now[0] += 0.05
        late._update_state()
        lit.append(late._wish().left)
    assert abs(lit.index(True) - 20 - memory.BEHIND / 0.05) <= 1 and late._past[-1].frame == 59

    # a standing car's short plan is not shown. One that jumps in length fades, and a longer one has its full strength
    messages = {'carState': state, 'carOutput': SimpleNamespace(actuatorsOutput=SimpleNamespace(accel=0.0))}
    sm = MagicMock(updated={'modelV2': True, 'cameraOdometry': False})
    sm.__getitem__.side_effect = messages.__getitem__
    with patch.object(reality_view.ui_state, 'sm', sm), patch.object(reality_view.rl, 'get_time', side_effect=lambda: now[0]):
      view, strengths = reality_view.RealityView(), []
      for end in [9.0] * 40 + [6.0, 4.5, 3.0, 6.0] * 10 + [4.0] * 40 + [9.0] * 40:
        far = x * end / 80
        messages['modelV2'] = SimpleNamespace(frameId=0, position=SimpleNamespace(x=far, y=0 * far, z=0 * far),
                                              acceleration=SimpleNamespace(x=[]))
        now[0] += 0.05
        view._update_state()
        strengths.append(view._strength.x)
      assert min(strengths[0], strengths[39], strengths[-1]) > 0.98 and strengths[119] < 0.01 and np.abs(np.diff(strengths)).max() < 0.2

    # draw all of it for real: the street with our car and the path
    def screen():
      """[240, 536, 3]"""
      rl.rl_draw_render_batch_active()
      image = rl.load_image_from_screen()
      shown = np.frombuffer(rl.ffi.buffer(image.data, image.width * image.height * 4), np.uint8).reshape(image.height, image.width, 4).copy()
      rl.unload_image(image)
      step = image.width // reality_view.WIDTH   # a screen with more pixels
      return shown[::step, ::step, :3].astype(int)

    messages = {'carState': state, 'carOutput': SimpleNamespace(actuatorsOutput=SimpleNamespace(accel=0.0))}
    sm = MagicMock(updated={'modelV2': False, 'cameraOdometry': False})
    sm.__getitem__.side_effect = messages.__getitem__
    with tempfile.TemporaryDirectory() as folder, patch.object(memory, 'FOLDER', folder), patch.object(reality_view.ui_state, 'sm', sm), \
         patch.object(reality_view.ui_state, 'started', True), patch.object(reality_view.ui_state, 'reality_view', True):
      rect = rl.Rectangle(0, 0, reality_view.WIDTH, 240)
      view = reality_view.RealityView()
      assert not view.ready  # it asks, and has no picture yet
      net = memory.Pictures()
      assert net.wished() is not None
      drawn = np.full((240, reality_view.WIDTH, 4), 90, np.uint8)
      drawn[..., 3] = 0
      drawn[150:200, 250:290] = 30, 60, 200, 255  # our car
      net.write(drawn, memory.Wish())
      assert view.ready
      net.write(drawn // 3, memory.Wish())
      with patch.object(reality_view.rl, 'get_time', side_effect=lambda: now[0]):
        def shown():
          for _ in reality_view.AT_REST:  # the street moves once in so many frames
            rl.begin_drawing()
            rl.clear_background(rl.BLACK)
            view._render(rect)
            pixels = screen()
            rl.end_drawing()
          return pixels
        assert (shown()[5, 5] == 30).all()
        net.write(drawn, memory.Wish())
        steps = np.array([shown()[5, 5, 0] for _ in range(7)])  # the one before fades out
        assert (np.diff(steps) >= 0).all() and steps[-1] == 90 and np.abs(np.unique(steps) - (30, 50, 70, 90)).max() <= 2, steps
        assert np.abs(shown()[160:190, 260:280] - (30, 60, 200)).max() <= 1  # our car
      # each picture has the path of its own moment: the way of now is another one
      slowing = np.interp(reality_view.SLOPES_AT, (6.0, 12.0), (0.0, -3.0))
      ahead, aside = np.stack((np.arange(33.0), np.zeros(33), np.zeros(33)), 1), np.stack((np.arange(33.0), np.arange(33.0), np.zeros(33)), 1)
      view._past.extend(view._now(frame)._replace(path=path, strength=1.0, accels=slowing) for frame, path in ((7, ahead), (8, ahead), (30, aside)))
      net.write(drawn, memory.Wish(), 8)
      view._shown = None
      rl.begin_drawing()
      rl.clear_background(rl.BLACK)
      view._render(rect)
      picture = screen()
      rl.end_drawing()
      assert (picture[5, 5] == 90).all()
      assert np.abs(picture[160:190, 260:280] - (30, 60, 200)).max() <= 1  # the path goes under our car
      assert (picture[120:149, 266:270, 1] > 100).all()  # and is ahead of it
      # it slows down there: green at the car, red further on. A car whose speed is not ours has it all green
      for ours in (True, False):
        with patch.object(reality_view.ui_state, 'has_longitudinal_control', ours), \
             patch.object(reality_view.ui_state, 'status', reality_view.UIStatus.ENGAGED):
          view._shown = None
          rl.begin_drawing()
          rl.clear_background(rl.BLACK)
          view._render(rect)
          path = screen()[:, 266:270].mean(1)
          rl.end_drawing()
        near, far = path[146], path[100:130][np.ptp(path[100:130], axis=1).argmax()]
        assert near[1] > near[0] and (far[0] > far[1] + 40) == ours
      # the path fades by the m along it: a straight road as before, and a U-turn stays clear from every side, also where it leaves the screen
      straight, bow = np.stack((np.arange(91.0), np.zeros(91), np.zeros(91)), 1), np.linspace(0, 1.3 * np.pi, 60)
      meters = np.linspace(reality_view.PATH_START, reality_view.PATH_END, 60)
      rows = pose.project(np.column_stack((meters, 0 * meters, 0 * meters)), *pose.swung(0.0))[0][:, 1]
      up_the_screen = (rows - rows[0]) / (rows[-1] - rows[0])
      np.testing.assert_allclose(reality_view.clear_at(meters, reality_view.shown_part(straight)[1]),
                                 np.interp(up_the_screen, reality_view.PATH_STOPS, reality_view.PATH_ALPHAS), atol=0.02)
      u_turn = 9 * np.stack((np.sin(bow), 1 - np.cos(bow), 0 * bow), 1)
      for seen_from in ((0.0, 3.7), (0.6, 3.7), (np.pi / 2, 3.7), (0.0, 18.0)):
        with patch.object(reality_view.ui_state, 'status', reality_view.UIStatus.ENGAGED):
          rl.begin_drawing()
          rl.clear_background(rl.BLACK)
          points, colors = view._path_of(view._now()._replace(path=u_turn, strength=1.0), seen_from)
          reality_view.draw_path_strip(points, colors, rect)
          path = screen()[:, :, 1]
          rl.end_drawing()
        (x, y), depth = (v.T for v in pose.project(u_turn[20:], *pose.swung(*seen_from)))
        on_screen = (depth > 2) & (x > 1) & (x < reality_view.WIDTH - 1) & (y > 3) & (y < 237)
        shown = [path[int(b) - 2:int(b) + 3, int(a)].max() for a, b in zip(x[on_screen], y[on_screen], strict=True)]  # it is only 2 px high far away
        assert len(shown) > 5 and min(shown) > 50, (seen_from, shown)
      net.head[1] -= reality_view.STALE_SECONDS  # too slow: the screen shows the camera until the next picture
      assert not view.ready
      net.write(drawn, memory.Wish())
      assert view.ready
      view.close()
      view.close()
    with patch.object(reality_view.ui_state, 'started', True), patch.object(reality_view.ui_state, 'reality_view', False):
      off = reality_view.RealityView()
      assert not off.ready and off._pictures is None  # nothing is asked for


def in_own_process(checks):
  # a window in its own process, like the other UI tests
  process = multiprocessing.get_context("spawn").Process(target=checks)
  process.start()
  process.join(60)
  if process.is_alive():
    process.kill()
  assert process.exitcode == 0


def test_reality_view():
  in_own_process(view_checks)
