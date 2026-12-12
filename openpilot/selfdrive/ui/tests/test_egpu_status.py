import ast
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
from pathlib import Path


UI_DIR = Path(__file__).resolve().parents[1]
HUD_PATHS = (
  UI_DIR / "onroad" / "hud_renderer.py",
  UI_DIR / "mici" / "onroad" / "hud_renderer.py",
)


def _method(path: Path, class_name: str, method_name: str) -> ast.FunctionDef:
  tree = ast.parse(path.read_text(encoding="utf-8"))
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == class_name)
  return next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == method_name)


def test_both_device_huds_render_egpu_badge_with_shared_runtime_state():
  # Execute the real badge policy, including the cached paint callback.
  hardware = UI_DIR.parents[1] / "system" / "hardware" / "usbgpu.py"
  policy = next(n for n in ast.parse(hardware.read_text()).body
                if isinstance(n, ast.FunctionDef) and n.name == "usbgpu_badge_state")
  cases = ((False, False, False, False, False, "not_compiled"),
           (True, False, False, False, False, "ready"),
           (True, False, True, False, False, "active"),
           (True, True, False, False, False, "loading"),
           (True, False, False, False, True, "compile_pending"),
           (True, False, True, True, False, "error"))
  for path in HUD_PATHS:
    render = _method(path, "HudRenderer", "_render")
    assert any(isinstance(n, ast.Attribute) and n.attr == "_paint" for n in ast.walk(render))
    paint = _method(path, "HudRenderer", "_paint")
    assert any(isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
               and n.func.attr == "_draw_egpu_badge" for n in ast.walk(paint))
    badge = _method(path, "HudRenderer", "_draw_egpu_badge")
    badge.returns = None
    for arg in badge.args.args:
      arg.annotation = None
    state = SimpleNamespace(usbgpu_present=True)
    ns = {"ui_state": state}
    exec(compile(ast.Module(body=[policy, badge], type_ignores=[]), str(path), 'exec'), ns)
    draw = Mock(return_value=SimpleNamespace(x=700, y=10, height=20))
    colors = SimpleNamespace(GREEN_210='active', YELLOW_210='loading', RED_210='error',
                             ORANGE_230='orange', WHITE_210='ready')
    rl = Mock()
    rl.Rectangle.side_effect = lambda x, y, w, h: SimpleNamespace(x=x, y=y, width=w, height=h)
    rl.Vector2.side_effect = lambda x, y: SimpleNamespace(x=x, y=y)
    ns.update(COLORS=colors, rl=rl, gui_app=Mock(), FontWeight=SimpleNamespace(DISPLAY=0),
              measure_text_cached=lambda *args: SimpleNamespace(x=100, y=20))
    badge_policy = ns['usbgpu_badge_state']
    observed = []
    def observe(*args):
      result = badge_policy(*args)
      observed.append(result)
      return result
    ns['usbgpu_badge_state'] = observe
    for compiled, loading, active, failed, pending, expected in cases:
      state.usbgpu_compiled, state.usbgpu_loading, state.usbgpu_active = compiled, loading, active
      state.usbgpu_startup_failed, state.usbgpu_compile_pending = failed, pending
      draw.reset_mock()
      rl.reset_mock()
      owner = SimpleNamespace(_draw_runtime_badge=draw, _font_semi_bold=object())
      if "UI_CONFIG" in ast.unparse(badge):
        ns['UI_CONFIG'] = SimpleNamespace(border_size=20, button_size=80)
      ns['_draw_egpu_badge'](owner, SimpleNamespace(x=0, y=0, width=1000, height=500))
      assert observed[-1] == expected
      if draw.called:
        assert draw.call_args.args[1] == expected
        assert draw.call_args.args[2] > 500
      else:
        rl.draw_text_ex.assert_called_once()
        assert rl.draw_text_ex.call_args.args[2].x > 500


def test_ui_state_reads_modeld_egpu_active_param():
  update_params = _method(UI_DIR / "ui_state.py", "UIState", "update_params")
  assert any(
    isinstance(node, ast.Call)
    and isinstance(node.func, ast.Attribute)
    and node.func.attr == "get_bool"
    and node.args
    and isinstance(node.args[0], ast.Constant)
    and node.args[0].value == "UsbGpuActive"
    for node in ast.walk(update_params)
  )


def test_ui_state_distinguishes_current_compile_from_previous_fallback():
  update_params = _method(UI_DIR / "ui_state.py", "UIState", "update_params")
  calls = [node for node in ast.walk(update_params) if isinstance(node, ast.Call)]
  assert any(isinstance(node.func, ast.Name) and node.func.id == "active_usbgpu_compiled_path" for node in calls)
  assert any(isinstance(node.func, ast.Name) and node.func.id == "usbgpu_compile_pending" for node in calls)
  assert not any(
    isinstance(node.func, ast.Attribute)
    and node.func.attr == "get_bool"
    and node.args
    and isinstance(node.args[0], ast.Constant)
    and node.args[0].value == "UsbGpuCompiled"
    for node in calls
  )


def test_modeld_refreshes_hotplug_state_after_startup():
  source = (UI_DIR.parent / "modeld" / "modeld.py").read_text(encoding="utf-8")

  assert "usbgpu_present_now = usbgpu_present()" in source
  assert 'put_bool_nonblocking("UsbGpuPresent", usbgpu_present_now)' in source
  assert 'put_bool_nonblocking("UsbGpuCompiled", usbgpu_compiled_path() is not None)' in source


def test_modeld_waits_for_a_remembered_egpu_to_enumerate():
  source = (UI_DIR.parent / "modeld" / "modeld.py").read_text(encoding="utf-8")

  assert "USBGPU_DISCOVERY_GRACE_SECONDS = 5.0" in source
  assert '_hardware_seen = params.get_bool("UsbGpuHardwareSeen")' in source
  assert "if not _present and _compiled and _hardware_seen:" in source
  assert "wait_for_usbgpu_present(USBGPU_DISCOVERY_GRACE_SECONDS, USBGPU_DISCOVERY_POLL_INTERVAL)" in source


def test_modeld_retries_transient_egpu_pcie_startup():
  source = (UI_DIR.parent / "modeld" / "modeld.py").read_text(encoding="utf-8")

  assert "USBGPU_INIT_ATTEMPTS = 6" in source
  assert "usbgpu_pcie_not_ready(exc)" in source
  assert "eGPU PCIe link not ready; retrying" in source


def test_modeld_restarts_instead_of_racing_a_timed_out_egpu_loader():
  tree = ast.parse((UI_DIR.parent / "modeld" / "modeld.py").read_text())
  timeout = next(n.value.value for n in tree.body if isinstance(n, ast.Assign)
                 and any(isinstance(t, ast.Name) and t.id == 'USBGPU_MODEL_LOAD_TIMEOUT' for t in n.targets))
  assert 0 < timeout <= 180  # model compilation may need longer than the retired 40-second budget
  branch = next(n for n in ast.walk(tree) if isinstance(n, ast.If)
                and isinstance(n.test, ast.Call) and isinstance(n.test.func, ast.Attribute)
                and n.test.func.attr == 'is_alive' and ast.unparse(n.test.func.value) == 'loader')
  params = Mock()
  ns = {'loader': Mock(is_alive=lambda: True), 'cloudlog': Mock(), 'params': params,
        'queue_usbgpu_error_tmux': Mock(), 'USBGPU_MODEL_LOAD_TIMEOUT': timeout}
  with pytest.raises(RuntimeError, match='loader did not terminate'):
    exec(compile(ast.Module(body=[branch], type_ignores=[]), '<loader timeout>', 'exec'), ns)
  assert params.put_bool.call_args_list == [call('UsbGpuStartupFailed', True), call('UsbGpuLoading', False)]


def test_modeld_keeps_egpu_loading_until_first_output_is_published():
  source = (UI_DIR.parent / "modeld" / "modeld.py").read_text(encoding="utf-8")

  loaded = source.index("usbgpu_model_loaded = model is not None")
  pending = source.index("usbgpu_startup_pending = usbgpu_model_loaded", loaded)
  first_send = source.index("pm.send('modelV2', modelv2_send)", pending)
  clear = source.index('params.put_bool("UsbGpuLoading", False)', first_send)
  assert loaded < pending < first_send < clear
  assert "eGPU first model output published; startup complete" in source[clear:]


def test_modeld_fallback_waits_for_a_fresh_frame_before_internal_inference():
  tree = ast.parse((UI_DIR.parent / "modeld" / "modeld.py").read_text())
  handler = next(n for n in ast.walk(tree) if isinstance(n, ast.ExceptHandler)
                 and 'eGPU model failed, falling back to internal GPU' in ast.unparse(n))
  # A failed USB wait may consume the camera buffer. Execute the handler in a
  # loop and prove that it switches models without running that stale frame.
  wrapper = ast.parse("def fallback(params, model, small_model, internal_needs_reset, egpu_recovery, meta_main, exc):\n"
                      "  for _ in [0]:\n    pass\n  return model, internal_needs_reset, run_count, last_vipc_frame_id, usbgpu_startup_pending\n")
  wrapper.body[0].body[0].body = handler.body
  ns = {'cloudlog': Mock(), 'queue_usbgpu_error_tmux': Mock(), 'log_event': Mock()}
  exec(compile(ast.fix_missing_locations(wrapper), '<fallback handler>', 'exec'), ns)
  params = Mock(get_bool=lambda _: True)
  internal = Mock()
  out = ns['fallback'](params, Mock(), internal, True, None, SimpleNamespace(frame_id=42), RuntimeError('USB failure'))
  assert out == (internal, False, 0, 42, False)
  internal.reset.assert_called_once()
  internal.run.assert_not_called()
  assert params.put_bool.call_args_list == [call('UsbGpuActive', False), call('UsbGpuStartupFailed', True),
                                          call('UsbGpuLoading', False)]


def test_modeld_queues_tmux_capture_for_all_egpu_failure_paths():
  source = (UI_DIR.parent / "modeld" / "modeld.py").read_text(encoding="utf-8")
  carrot_man_source = (UI_DIR.parent / "carrot" / "carrot_man.py").read_text(encoding="utf-8")

  assert 'USBGPU_TMUX_ERROR_REASON = "egpu_error"' in source
  assert 'queue_usbgpu_error_tmux(params, "model load failed")' in source
  assert 'queue_usbgpu_error_tmux(params, "model load timed out")' in source
  assert 'queue_usbgpu_error_tmux(params, "runtime model execution failed")' in source
  assert '"egpu_error"' in carrot_man_source.split("CARROT_EXCEPTION_TMUX_REASONS =", 1)[1].splitlines()[0]


def test_selfdrived_allows_five_seconds_for_egpu_fallback_to_settle():
  method = _method(UI_DIR.parent / "selfdrived" / "selfdrived.py", "SelfdriveD", "_big_model_settling")
  clock = [100.]
  ns = {'time': SimpleNamespace(monotonic=lambda: clock[0])}
  exec(compile(ast.Module(body=[method], type_ignores=[]), '<model settling>', 'exec'), ns)
  values = {'UsbGpuLoading': False, 'UsbGpuActive': False}
  owner = SimpleNamespace(params=SimpleNamespace(get_bool=lambda key: values[key]),
                          big_model_active=True, big_model_loading=False, big_model_ready_t=0.)
  assert ns['_big_model_settling'](owner)
  clock[0] = 104.9
  assert ns['_big_model_settling'](owner)
  clock[0] = 105.
  assert not ns['_big_model_settling'](owner)
  values['UsbGpuLoading'] = True
  clock[0] = 200.
  assert ns['_big_model_settling'](owner)


def test_tinygrad_retries_interrupted_usb_event_waits():
  source = (UI_DIR.parents[2] / "tinygrad_repo" / "tinygrad" / "runtime" / "support" / "usb.py").read_text(encoding="utf-8")

  assert "rc != libusb.LIBUSB_ERROR_INTERRUPTED" in source
