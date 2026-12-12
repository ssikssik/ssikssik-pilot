import time

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, GreyBigButton
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.ui_state import ui_state


class JetlinkModelPage(NavScroller):
  def __init__(self, settings, group: str | None = None):
    super().__init__()
    from openpilot.jetlink_models import N16_SHAS, model_groups, selected_sha
    groups = model_groups()
    self._settings = settings
    current = selected_sha(ui_state.params)
    buttons = []
    if group is None:
      for title, models in groups.items():
        detail = models[current][0] if current in models else f"{len(models)} models"
        button = BigButton(title, detail)
        button.set_click_callback(lambda key=title: gui_app.push_widget(JetlinkModelPage(settings, key)))
        buttons.append(button)
    else:
      for sha, (name, size, _) in groups.get(group, {}).items():
        detail = "selected" if sha == current else f"{size // 1_000_000} MB"
        if sha in N16_SHAS:
          detail += " · N16 server"
        elif group in ("Archive", "Exports"):
          detail += " · test"
        button = BigButton(name, detail, scroll=True)
        button.set_click_callback(lambda key=sha: self._select(key))
        buttons.append(button)
    for button in buttons:
      button.set_enabled(lambda: ui_state.is_offroad())
    self._scroller.add_widgets(buttons)

  def _select(self, sha):
    from openpilot.jetlink_models import choose_model
    if ui_state.is_offroad() and choose_model(ui_state.params, sha):
      gui_app.pop_widgets_to(self._settings)


class JetlinkWifiPage(NavScroller):
  def __init__(self):
    super().__init__()
    from openpilot.jetlink_adapter import WIFI_KEY, WIFI_STATUS, adapter
    from openpilot.jetlink_wifi import select, state

    params = adapter()
    config, status = state(params)
    peer = status.get("peer") if config.get("pair") and status.get("state") == "confirm" else None
    if not isinstance(peer, str) or len(peer) != 64:
      peer = None

    def change(choice):
      if ui_state.is_offroad() and config == state(params)[0] and select(params, choice):
        self.dismiss()

    if config.get("peer"):
      action = BigButton("Sync now", "current Wi-Fi")
      def retry():
        if ui_state.is_offroad() and params.get("SsikJetlinkUSB") is True and config == params.get(WIFI_KEY):
          params.put(WIFI_STATUS, {"state": "search"}, block=True)
          params.put(WIFI_KEY, {"peer": config["peer"], "retry": not config.get("retry")}, block=True)
          self.dismiss()
      action.set_click_callback(retry)
    elif peer:
      action = BigButton("Trust Jetson", peer[:12])
      action.set_click_callback(lambda: change(peer))
    else:
      action = BigButton("Find Jetson", "USB only")
      action.set_click_callback(lambda: change(None))

    items = [GreyBigButton("", "Share current Wi-Fi\npassword over USB\nwhile parked."), action]
    if config:
      disable = BigButton("Stop sharing", "keeps saved Wi-Fi")
      disable.set_click_callback(lambda: change(""))
      items.append(disable)
    self._scroller.add_widgets(items)


class JetlinkSettingsLayout(NavScroller):
  def __init__(self):
    super().__init__()
    self._jetlink_refresh = 0.
    self._jetlink = BigParamControl("Jetlink USB", "SsikJetlinkUSB")
    self._jetlink_model = BigButton("Jetlink 모델")
    self._jetlink_model.set_click_callback(lambda: gui_app.push_widget(JetlinkModelPage(self)))
    self._jetlink_wifi = BigButton("Jetson Wi-Fi")
    self._jetlink_wifi.set_click_callback(lambda: gui_app.push_widget(JetlinkWifiPage()))
    buttons = [self._jetlink, self._jetlink_model, self._jetlink_wifi]
    for button in buttons:
      button.set_enabled(lambda: ui_state.is_offroad())
    self._scroller.add_widgets(buttons)

  def _update_state(self):
    super()._update_state()
    if time.monotonic() >= self._jetlink_refresh:
      self._jetlink_refresh = time.monotonic() + 1.
      value = ""
      enabled = ui_state.params.get_bool("SsikJetlinkUSB")
      self._jetlink_model.set_visible(enabled)
      self._jetlink_wifi.set_visible(enabled)
      if enabled:
        from openpilot.jetlink_wifi import LABELS, state
        config, status = state(ui_state.params)
        default = "paired" if config.get("peer") else "finding Jetson"
        label = LABELS.get(status.get("state"), default) if config else "off"
        if label != self._jetlink_wifi.get_value():
          self._jetlink_wifi.set_value(label)
        from openpilot.jetlink_models import lookup, selected_sha
        name = lookup(selected_sha(ui_state.params))[0]
        if name != self._jetlink_model.get_value():
          self._jetlink_model.set_value(name)
        from openpilot.jetlink_adapter import status_label
        value = status_label(ui_state.is_offroad())
      if value != self._jetlink.get_value():
        self._jetlink.set_value(value)
      self._jetlink.set_checked(enabled)

  def show_event(self):
    super().show_event()
    self._jetlink_refresh = 0.
