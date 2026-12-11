import time
from openpilot.common.time_helpers import system_time_valid
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import GreyBigButton, BigButton, BigToggle, BigParamControl, BigCircleParamControl
from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog, BigInputDialog
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.widgets.ssh_key import SshKeyFetcher


class JetlinkModelPage(NavScroller):
  def __init__(self, settings, group: str | None = None):
    super().__init__()
    from openpilot.jetlink_models import MODEL_GROUPS, N16_SHAS, selected_sha
    self._settings = settings
    current = selected_sha(ui_state.params)
    buttons = []
    if group is None:
      for title, models in MODEL_GROUPS.items():
        detail = models[current][0] if current in models else f"{len(models)} models"
        button = BigButton(title, detail)
        button.set_click_callback(lambda key=title: gui_app.push_widget(JetlinkModelPage(settings, key)))
        buttons.append(button)
    else:
      for sha, (name, size, _) in MODEL_GROUPS[group].items():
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


class DeveloperLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._ssh_fetcher = SshKeyFetcher(ui_state.params)

    def github_username_callback(username: str):
      if username:
        self._ssh_keys_btn.set_value("Loading...")
        self._ssh_keys_btn.set_enabled(False)

        def on_response(error):
          self._ssh_keys_btn.set_enabled(True)
          if error is None:
            self._ssh_keys_btn.set_value(username)
          else:
            self._ssh_keys_btn.set_value("Not set")
            gui_app.push_widget(BigDialog("", error))

        self._ssh_fetcher.fetch(username, on_response)
      else:
        self._ssh_fetcher.clear()
        self._ssh_keys_btn.set_value("Not set")

    def ssh_keys_callback():
      github_username = ui_state.params.get("GithubUsername") or ""
      dlg = BigInputDialog("enter GitHub username...", github_username, minimum_length=0, confirm_callback=github_username_callback)
      if not system_time_valid():
        dlg = BigDialog("", "Please connect to Wi-Fi to fetch your key.")
        gui_app.push_widget(dlg)
        return
      gui_app.push_widget(dlg)

    txt_ssh = gui_app.texture("icons_mici/settings/developer/ssh.png", 56, 64)
    github_username = ui_state.params.get("GithubUsername") or ""
    self._ssh_keys_btn = BigButton("SSH keys", "Not set" if not github_username else github_username, icon=txt_ssh)
    self._ssh_keys_btn.set_click_callback(ssh_keys_callback)

    # adb, ssh, ssh keys, debug mode, joystick debug mode, longitudinal maneuver mode, ip address
    # ******** Main Scroller ********
    self._adb_toggle = BigCircleParamControl(gui_app.texture("icons_mici/adb_short.png", 82, 82), "AdbEnabled", icon_offset=(0, 12))
    self._ssh_toggle = BigCircleParamControl(gui_app.texture("icons_mici/ssh_short.png", 82, 82), "SshEnabled", icon_offset=(0, 12))
    self._joystick_toggle = BigToggle("joystick debug mode",
                                      initial_state=ui_state.params.get_bool("JoystickDebugMode"),
                                      toggle_callback=self._on_joystick_debug_mode)
    self._long_maneuver_toggle = BigToggle("longitudinal maneuver mode",
                                           initial_state=ui_state.params.get_bool("LongitudinalManeuverMode"),
                                           toggle_callback=self._on_long_maneuver_mode)
    self._alpha_long_toggle = BigToggle("alpha longitudinal",
                                        initial_state=ui_state.params.get_bool("AlphaLongitudinalEnabled"),
                                        toggle_callback=self._on_alpha_long_enabled)
    self._debug_mode_toggle = BigParamControl("ui debug mode", "ShowDebugInfo",
                                              toggle_callback=lambda checked: (gui_app.set_show_touches(checked),
                                                                               gui_app.set_show_fps(checked)))

    self._jetlink_refresh = 0.
    self._jetlink = BigParamControl("Jetlink USB", "SsikJetlinkUSB")
    self._jetlink_model = BigButton("Jetlink 모델")
    self._jetlink_model.set_click_callback(lambda: gui_app.push_widget(JetlinkModelPage(self)))
    self._jetlink_wifi = BigButton("Jetson Wi-Fi")
    self._jetlink_wifi.set_click_callback(lambda: gui_app.push_widget(JetlinkWifiPage()))
    self._scroller.add_widgets([
      self._jetlink, self._jetlink_model, self._jetlink_wifi,
      self._adb_toggle,
      self._ssh_toggle,
      self._ssh_keys_btn,
      self._joystick_toggle,
      self._long_maneuver_toggle,
      self._alpha_long_toggle,
      self._debug_mode_toggle,
    ])

    # Toggle lists
    self._refresh_toggles = (
      ("SsikJetlinkUSB", self._jetlink),
      ("AdbEnabled", self._adb_toggle),
      ("SshEnabled", self._ssh_toggle),
      ("JoystickDebugMode", self._joystick_toggle),
      ("LongitudinalManeuverMode", self._long_maneuver_toggle),
      ("AlphaLongitudinalEnabled", self._alpha_long_toggle),
      ("ShowDebugInfo", self._debug_mode_toggle),
    )
    onroad_blocked_toggles = (self._jetlink, self._jetlink_model, self._jetlink_wifi, self._adb_toggle, self._joystick_toggle)
    release_blocked_toggles = (self._joystick_toggle, self._long_maneuver_toggle, self._alpha_long_toggle)
    engaged_blocked_toggles = (self._long_maneuver_toggle, self._alpha_long_toggle)

    # Hide non-release toggles on release builds
    for item in release_blocked_toggles:
      item.set_visible(not ui_state.is_release)

    # Disable toggles that require offroad
    for item in onroad_blocked_toggles:
      item.set_enabled(lambda: ui_state.is_offroad())

    # Disable toggles that require not engaged
    for item in engaged_blocked_toggles:
      item.set_enabled(lambda: not ui_state.engaged)

    # Set initial state
    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()
    self._ssh_fetcher.update()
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
        from openpilot.jetlink_models import MODELS, selected_sha
        name = MODELS[selected_sha(ui_state.params)][0]
        if name != self._jetlink_model.get_value():
          self._jetlink_model.set_value(name)
        from openpilot.jetlink_adapter import status_label
        value = status_label(ui_state.is_offroad())
      if value != self._jetlink.get_value():
        self._jetlink.set_value(value)


  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()

    # CP gating
    if ui_state.CP is not None:
      alpha_avail = ui_state.CP.alphaLongitudinalAvailable
      if not alpha_avail or ui_state.is_release:
        self._alpha_long_toggle.set_visible(False)
        ui_state.params.remove("AlphaLongitudinalEnabled")
      else:
        self._alpha_long_toggle.set_visible(True)

      long_man_enabled = ui_state.has_longitudinal_control and ui_state.is_offroad()
      self._long_maneuver_toggle.set_enabled(long_man_enabled)
      if not long_man_enabled:
        self._long_maneuver_toggle.set_checked(False)
        ui_state.params.put_bool("LongitudinalManeuverMode", False)
    else:
      self._long_maneuver_toggle.set_enabled(False)
      self._alpha_long_toggle.set_visible(False)

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))

  def _on_joystick_debug_mode(self, state: bool):
    ui_state.params.put_bool("JoystickDebugMode", state)
    ui_state.params.put_bool("LongitudinalManeuverMode", False)
    self._long_maneuver_toggle.set_checked(False)

  def _on_long_maneuver_mode(self, state: bool):
    ui_state.params.put_bool("LongitudinalManeuverMode", state)
    ui_state.params.put_bool("JoystickDebugMode", False)
    self._joystick_toggle.set_checked(False)
    restart_needed_callback(state)

  def _on_alpha_long_enabled(self, state: bool):
    # TODO: show confirmation dialog before enabling
    ui_state.params.put_bool("AlphaLongitudinalEnabled", state)
    restart_needed_callback(state)
    self._update_toggles()
