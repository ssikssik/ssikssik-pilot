from openpilot.selfdrive.ssikssik import cluster_autorun




def test_device_cluster_uses_standalone_ssikssik_navi_ipc():
  args = cluster_autorun._cluster_args(
    hud_mode=1,
    configured_encoder_mode=cluster_autorun.ENCODER_AUTO,
    active_encoder_mode=cluster_autorun.ENCODER_JPEG,
  )

  assert args[:2] == ["--input", "live"]
  assert "--navi-overlay" not in args
  assert "--navi-publish-cereal" not in args
  assert args[args.index("--output") + 1] == "usb"


def test_device_cluster_caps_external_display_fps_while_egpu_is_active():
  args = cluster_autorun._cluster_args(
    hud_mode=1,
    configured_encoder_mode=cluster_autorun.ENCODER_AUTO,
    active_encoder_mode=cluster_autorun.ENCODER_HARDWARE,
    usbgpu_active=True,
  )

  assert args[args.index("--usb-display-fps") + 1] == str(cluster_autorun.USBGPU_DISPLAY_FPS)
  assert args[args.index("--fps") + 1] == str(cluster_autorun.USBGPU_DISPLAY_FPS)


def test_usb_hot_unplug_is_recognized_through_wrapped_pipeline_errors():
  try:
    try:
      raise RuntimeError("TURZX USB display disconnected")
    except RuntimeError as exc:
      raise RuntimeError("H264 USB pipeline failed") from exc
  except RuntimeError as exc:
    assert cluster_autorun._is_usb_disconnect_error(exc)

  assert not cluster_autorun._is_usb_disconnect_error(RuntimeError("encoder failed"))


def test_surround_rate_reaches_manager_render_and_panel_args():
  from types import SimpleNamespace
  params = SimpleNamespace(get_bool=lambda key: True, get_int=lambda key: 8 if key == "ClusterHudScreenMode" else 0)
  fps = cluster_autorun._live_usb_fps(params)
  args = cluster_autorun._cluster_args(1, 0, cluster_autorun.ENCODER_HARDWARE, usb_fps=fps)
  assert args[args.index("--fps") + 1] == args[args.index("--usb-display-fps") + 1] == "30"


def test_late_usb_attach_retries_node_without_waiting_five_seconds(monkeypatch):
  import cluster_usb_display as usb
  now, scans = [0.0], []

  def wait(sock, timeout, product):
    assert timeout <= 0.301 and product == 0x92
    # A kernel event arrives before the USB node becomes readable.
    now[0] += 0.01 if not scans else timeout
    return not scans

  def probe(product):
    scans.append(now[0])
    return product if len(scans) == 2 else None

  monkeypatch.setattr(cluster_autorun, "_read_hud_mode", lambda _: 1)
  monkeypatch.setattr(cluster_autorun, "_hud_output_allowed", lambda _: True)
  monkeypatch.setattr(cluster_autorun, "_open_usb_uevent_socket", lambda: None)
  monkeypatch.setattr(cluster_autorun, "_wait_for_usb_uevent", wait)
  monkeypatch.setattr(cluster_autorun.time, "monotonic", lambda: now[0])
  monkeypatch.setattr(usb, "find_supported_usb_product", probe)
  assert cluster_autorun._wait_for_supported_usb_device(None, 0x92, "probe") == 0x92
  assert len(scans) == 2 and scans[-1] <= 0.401


def test_usb_reconnect_does_not_share_a_stale_context(monkeypatch):
  import cluster_usb_display as usb

  class Backend:
    def __init__(self, lib):
      self.lib = lib

  cached = Backend(object())
  monkeypatch.setattr(usb, "_libusb_backend", lambda: cached)
  monkeypatch.setattr(usb.sys, "platform", "linux")
  first, second = usb._fresh_usb_backend(), usb._fresh_usb_backend()
  assert first is not second and first is not cached and second is not cached
  assert first.lib is second.lib is cached.lib
