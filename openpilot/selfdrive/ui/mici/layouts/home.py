import datetime
import time

from openpilot.cereal import log
import pyray as rl
from collections.abc import Callable
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.layouts import HBoxLayout
from openpilot.system.ui.widgets.icon_widget import IconWidget
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.lib.application import gui_app, FontWeight, MousePos, TextAlignment
from openpilot.selfdrive.ui.ui_state import ui_state

HOME_PADDING = 8

NetworkType = log.DeviceState.NetworkType

NETWORK_TYPES = {
  NetworkType.none: "Offline",
  NetworkType.wifi: "WiFi",
  NetworkType.cell2G: "2G",
  NetworkType.cell3G: "3G",
  NetworkType.cell4G: "LTE",
  NetworkType.cell5G: "5G",
  NetworkType.ethernet: "Ethernet",
}


class NetworkIcon(Widget):
  def __init__(self):
    super().__init__()
    self.set_rect(rl.Rectangle(0, 0, 54, 44))  # max size of all icons
    self._net_type = NetworkType.none
    self._net_strength = 0

    self._wifi_slash_txt = gui_app.texture("icons_mici/settings/network/wifi_strength_slash.png", 50, 44)
    self._wifi_none_txt = gui_app.texture("icons_mici/settings/network/wifi_strength_none.png", 50, 37)
    self._wifi_low_txt = gui_app.texture("icons_mici/settings/network/wifi_strength_low.png", 50, 37)
    self._wifi_medium_txt = gui_app.texture("icons_mici/settings/network/wifi_strength_medium.png", 50, 37)
    self._wifi_full_txt = gui_app.texture("icons_mici/settings/network/wifi_strength_full.png", 50, 37)

    self._cell_none_txt = gui_app.texture("icons_mici/settings/network/cell_strength_none.png", 54, 36)
    self._cell_low_txt = gui_app.texture("icons_mici/settings/network/cell_strength_low.png", 54, 36)
    self._cell_medium_txt = gui_app.texture("icons_mici/settings/network/cell_strength_medium.png", 54, 36)
    self._cell_high_txt = gui_app.texture("icons_mici/settings/network/cell_strength_high.png", 54, 36)
    self._cell_full_txt = gui_app.texture("icons_mici/settings/network/cell_strength_full.png", 54, 36)

  def _update_state(self):
    device_state = ui_state.sm['deviceState']
    self._net_type = device_state.networkType
    strength = device_state.networkStrength
    self._net_strength = max(0, min(5, strength.raw + 1)) if strength.raw > 0 else 0

  def _render(self, _):
    if self._net_type == NetworkType.wifi:
      # There is no 1
      draw_net_txt = {0: self._wifi_none_txt,
                      2: self._wifi_low_txt,
                      3: self._wifi_medium_txt,
                      4: self._wifi_full_txt,
                      5: self._wifi_full_txt}.get(self._net_strength, self._wifi_low_txt)
    elif self._net_type in (NetworkType.cell2G, NetworkType.cell3G, NetworkType.cell4G, NetworkType.cell5G):
      draw_net_txt = {0: self._cell_none_txt,
                      2: self._cell_low_txt,
                      3: self._cell_medium_txt,
                      4: self._cell_high_txt,
                      5: self._cell_full_txt}.get(self._net_strength, self._cell_none_txt)
    else:
      draw_net_txt = self._wifi_slash_txt

    draw_x = self._rect.x + (self._rect.width - draw_net_txt.width) / 2
    draw_y = self._rect.y + (self._rect.height - draw_net_txt.height) / 2

    if draw_net_txt == self._wifi_slash_txt:
      # Offset by difference in height between slashless and slash icons to make center align match
      draw_y -= (self._wifi_slash_txt.height - self._wifi_none_txt.height) / 2

    rl.draw_texture_ex(draw_net_txt, rl.Vector2(draw_x, draw_y), 0.0, 1.0, rl.Color(255, 255, 255, int(255 * 0.9)))


class MiciHomeLayout(Widget):
  def __init__(self):
    super().__init__()
    self._on_settings_click: Callable | None = None
    self._on_carrot_web_click: Callable | None = None

    self._last_refresh = 0
    self._mouse_down_t: None | float = None
    self._did_long_press = False
    self._is_pressed_prev = False
    self._carrot_web_pressed = False

    self._experimental_mode = False

    self._settings_icon = IconWidget("icons_mici/settings.png", (48, 48), opacity=0.9)
    self._carrot_web_icon = IconWidget("icons/carrot_web.png", (48, 48), opacity=0.9)
    self._experimental_icon = IconWidget("icons_mici/experimental_mode.png", (48, 48))
    self._mic_icon = IconWidget("icons_mici/microphone.png", (32, 46))

    self._status_bar_layout = HBoxLayout([
      IconWidget("icons_mici/settings.png", (48, 48), opacity=0.9),
      NetworkIcon(),
      self._carrot_web_icon,
      self._experimental_icon,
      self._mic_icon,
    ], spacing=18)

    width = gui_app.width - 2 * HOME_PADDING
    self._name = UnifiedLabel("ssikssik", 112, FontWeight.SEMI_BOLD, letter_spacing=-0.013, max_width=width, wrap_text=False)
    self._pilot = UnifiedLabel("pilot", 68, FontWeight.SEMI_BOLD, rl.Color(190, 190, 190, 255), max_width=width, wrap_text=False)
    self._version_label = UnifiedLabel("", 44, FontWeight.SEMI_BOLD, max_width=width, wrap_text=False)
    self._date_label = UnifiedLabel("", 40, FontWeight.SEMI_BOLD, rl.GRAY, max_width=width, wrap_text=False)
    self._ip_label = UnifiedLabel("", 18, FontWeight.ROMAN, rl.GRAY, alignment=TextAlignment.RIGHT, wrap_text=False)

  def show_event(self):
    super().show_event()
    self._update_params()

  def _update_params(self):
    version = ui_state.params.get("Version") or ""
    date = self._format_commit_date(ui_state.params.get("GitCommitDate")) if version else ""
    self._date_label.set_text(date)
    width = gui_app.width - 2 * HOME_PADDING
    self._date_label.get_content_height(width)
    self._version_label.set_max_width(int(width - self._date_label.text_width - 15) if date else width)
    self._version_label.set_text(version)
    self._ip_label.set_text(self._read_network_address(ui_state.params_memory))
    self._experimental_mode = ui_state.params.get_bool("ExperimentalMode")

  @staticmethod
  def _read_network_address(params_memory) -> str:
    address = (params_memory.get("NetworkAddress") or "").strip()
    return address if address and address != "0.0.0.0" else "Offline"

  def _update_state(self):
    if self.is_pressed and not self._is_pressed_prev:
      self._mouse_down_t = time.monotonic()
    elif not self.is_pressed and self._is_pressed_prev:
      self._mouse_down_t = None
      self._did_long_press = False
    self._is_pressed_prev = self.is_pressed

    if self._mouse_down_t is not None:
      if not self._carrot_web_pressed and time.monotonic() - self._mouse_down_t > 0.5:
        # long gating for experimental mode - only allow toggle if longitudinal control is available
        if ui_state.has_longitudinal_control:
          self._experimental_mode = not self._experimental_mode
          ui_state.params.put("ExperimentalMode", self._experimental_mode)
        self._mouse_down_t = None
        self._did_long_press = True

    if rl.get_time() - self._last_refresh > 5.0:
      self._last_refresh = rl.get_time()
      self._update_params()

  def set_callbacks(self, on_settings: Callable | None = None, on_carrot_web: Callable | None = None):
    self._on_settings_click = on_settings
    self._on_carrot_web_click = on_carrot_web

  def _handle_mouse_press(self, mouse_pos: MousePos):
    self._carrot_web_pressed = rl.check_collision_point_rec(mouse_pos, self._carrot_web_icon.rect)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    if self._carrot_web_pressed and rl.check_collision_point_rec(mouse_pos, self._carrot_web_icon.rect):
      if self._on_carrot_web_click:
        self._on_carrot_web_click()
    elif not self._did_long_press:
      if self._on_settings_click:
        self._on_settings_click()
    self._carrot_web_pressed = False
    self._did_long_press = False

  @staticmethod
  def _format_commit_date(raw) -> str:
    try:
      return datetime.datetime.fromtimestamp(int((raw or "").strip("'").split()[0])).strftime("%b %d")
    except (ValueError, IndexError, OverflowError, OSError):
      return ""

  def _render(self, _):
    left, top = self.rect.x + HOME_PADDING, self.rect.y
    self._name.set_position(left, top - 12)
    self._name.render()
    self._pilot.set_position(left + self._name.text_width + 10, top + 29)
    self._pilot.render()

    if self._version_label.text:
      self._version_label.set_position(left, top + 117)
      self._version_label.render()
      self._date_label.set_position(left + self._version_label.text_width + 15, top + 121)
      self._date_label.render()

    self._experimental_icon.set_visible(self._experimental_mode)
    self._mic_icon.set_visible(ui_state.recording_audio)

    footer_rect = rl.Rectangle(self.rect.x + HOME_PADDING, self.rect.y + self.rect.height - 48, self.rect.width - HOME_PADDING, 48)
    self._status_bar_layout.render(footer_rect)
    self._ip_label.render(rl.Rectangle(self.rect.x + self.rect.width - 200, footer_rect.y, 192, 48))
