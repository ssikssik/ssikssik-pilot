"""Guards the fields the settings UI now reads straight from the catalogue.

Display units and control kinds used to live in hardcoded tables inside
web/js/pages/setting.js, so adding a parameter meant editing two places and
forgetting one was silent. They are declared per parameter now; these tests
keep the declarations well formed.
"""
import json
import re
from pathlib import Path

import pytest

from openpilot.selfdrive.ssikssik.server.services.settings import (
  VehicleSettingsContext,
  build_menu_categories,
  current_vehicle_brand,
  current_vehicle_settings_context,
  filter_settings_catalog_for_brand,
  group_index,
  usb2can_settings_visible,
)

SETTINGS_PATH = Path(__file__).resolve().parents[3] / "ssikssik_settings.json"
PARAMS_KEYS_PATH = Path(__file__).resolve().parents[4] / "common" / "params_keys.h"

# Mirrors SETTING_DISPLAY_UNIT_TYPES / SETTING_CONTROL_KINDS in setting.js.
KNOWN_DISPLAY_UNITS = {"raw", "speedKph", "speedSelected", "distanceM", "distanceCm", "timeSec", "timeMs", "timeMin", "clockTime", "percent", "degree", "acceleration"}
KNOWN_CONTROL_KINDS = {"toggle", "segmented", "select", "slider"}
KNOWN_RISK_LEVELS = {"high", "medium"}


@pytest.fixture(scope="module")
def settings():
  with SETTINGS_PATH.open(encoding="utf-8") as f:
    return json.load(f)


@pytest.fixture(scope="module")
def params(settings):
  return settings["params"]


def test_speed_acceleration_defaults_match_registry_and_planner(params):
  registry = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  by_name = {p["name"]: p for p in params}
  for i, default in enumerate((160, 160, 120, 100, 80, 70, 60)):
    item = by_name[f"CruiseMaxVals{i}"]
    assert (item["min"], item["max"], item["default"], item["unit"]) == (1, 250, default, 5)
    assert f'{{"CruiseMaxVals{i}", {{PERSISTENT, INT, "{default}"}}}}' in registry


def test_c4_screen_modes_keep_their_saved_values(settings, params):
  screen = next(p for p in params if p["name"] == "NewUi")
  assert (screen["min"], screen["max"], screen["default"]) == (1, 3, 1)
  assert screen["options"]["ko"] == ["1 Wayon", "2 시계", "3 로봇"]
  for language in ("ko", "en", "zh"):
    assert [label.split()[0] for label in screen["options"][language]] == ["1", "2", "3"]
  assert "ShowDebugUI" not in json.dumps(settings)
  assert '"ShowDebugUI"' not in PARAMS_KEYS_PATH.read_text(encoding="utf-8")


@pytest.mark.parametrize("device_type", ["mici", "tici", "tizi", ""])
def test_device_hides_unavailable_display_and_lite_settings(settings, device_type):
  groups, by_name, counts = group_index(settings)
  assert "ShowRouteInfo" not in by_name and "ShowRouteInfo" not in str(settings["menu"])
  categories = build_menu_categories(settings, by_name)
  filtered, _, menu, hidden = filter_settings_catalog_for_brand(
    groups, counts, categories, "", hda1_ccnc=True, device_type=device_type,
  )
  expected = {"ShowTpms", "ShowDeviceState", "SsikssikTireTrajectory", "HardwareC3xLite", "ShowNavMap"}
  # tici/tizi have no stop timer to switch and no Reality View.
  large = {"ShowStopTimer", "RealityView"}
  assert hidden == {"mici": expected, "tici": large, "tizi": large}.get(device_type, set())
  names = {p["name"] for items in filtered.values() for p in items}
  menu_names = {k for cat in menu for g in cat["groups"] for section in g["sections"] for k in section["items"]}
  assert names == menu_names == set(by_name) - hidden
  assert {"ObdBleDongle", "HotspotOnBoot"} <= names
  assert ("ShowNavMap" in names) == (device_type != "mici")
  assert categories == build_menu_categories(settings, by_name)


def test_the_catalogue_is_readable_and_populated(params):
  assert len(params) > 100
  assert all(isinstance(p.get("name"), str) and p["name"] for p in params)


def test_web_settings_have_localized_labels_and_descriptions(params):
  for item in params:
    for field in ("etitle", "ctitle"):
      title = item[field].strip()
      assert title and title != item["name"], item["name"]
      assert not re.search(r"^_|[x×*]0\.0|Turnlight", title), title
    if item["descr"].strip():
      assert item["edescr"].strip() and item["cdescr"].strip(), item["name"]
    if "options" in item:
      options = item["options"]
      for lang in ("en", "zh"):
        assert len(options[lang]) == len(options["ko"]), item["name"]
        assert all(label.strip() for label in options[lang]), item["name"]


def test_parallax_horn_is_optional_display_only(params):
  horn = next(item for item in params if item["name"] == "ParallaxHorn")
  assert horn["egroup"] == "DISP" and (horn["min"], horn["max"], horn["default"]) == (0, 1, 0)
  assert '{"ParallaxHorn", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert "ParallaxHorn" in next(group for cat in json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))["menu"]
                                 for group in cat["groups"] if group["id"] == "DISP_SCREEN")["params"]


def test_localized_setting_summaries_and_related_controls(params):
  by_name = {p["name"]: p for p in params}
  for name, item in by_name.items():
    for key in ("descr", "edescr", "cdescr"):
      assert item[key].strip(), (name, key)
    assert not any(word in item["descr"] for word in ("니다.", "세요.")), name
    related = item.get("related", [])
    assert isinstance(related, list) and len(related) == len(set(related)), name
    assert all(target in by_name and target != name for target in related), name

  atc = by_name["AutoTurnControl"]
  distance = by_name["AutoTurnControlRightLaneChange"]
  for key in ("descr", "edescr", "cdescr"):
    assert [line.split(": ", 1)[0] for line in atc[key].splitlines()] == ["0", "1", "2", "3"]
    assert all(value in distance[key] for value in ("500", "30"))
  assert distance["name"] in atc["related"]
  assert {"AutoBlinkerControl", "LaneChangeNeedTorque"} <= set(distance["related"])
  assert all(term in distance["descr"] for term in ("0m", "500m", "30km/h", "안전 조건"))
  manual = by_name["ManualLaneChangeIndicator"]
  for key, side in (("descr", "우측"), ("edescr", "Right"), ("cdescr", "右侧")):
    assert side in manual[key] and "2.5" in manual[key]
  assert "AutoBlinkerControl" in manual["related"]


@pytest.mark.parametrize("name", ("ModelVSignalDecel", "SignalPaintStop"))
def test_signal_trials_are_opt_in_speed_switches(settings, name):
  from openpilot.selfdrive.ssikssik.server.services.params import filter_param_backup_values
  _, by_name, _ = group_index(settings)
  driving = next(c for c in build_menu_categories(settings, by_name) if c["id"] == "DRIVING")
  speed = next(g for g in driving["groups"] if g["id"] == "SPEED")
  traffic = next(s for s in speed["sections"] if s["id"] == "SPEED_TRAFFIC")
  item = by_name[name]
  assert (item["control"], item["default"], item["risk"]) == ("toggle", 0, "high")
  assert item["related"] == ["SignalAssistMode", "TrafficLightDetectMode"]
  assert {name, *item["related"]} <= set(traffic["items"])
  for prefix, warning, saved in (("", "폐쇄 코스", "직접 끌 때까지"), ("e", "Closed courses", "until switched off"), ("c", "封闭场地", "手动关闭")):
    assert item[prefix + "title"] and all(s in item[prefix + "descr"] for s in (warning, saved, "openpilot", "2", "3"))
  assert ('{"' + name + '", {PERSISTENT, BOOL, "0"}}') in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  if name == "SignalPaintStop":
    for prefix, crossing in (("", "횡단보도"), ("e", "crosswalk"), ("c", "人行横道")):
      assert all(item in by_name[name][prefix + "descr"] for item in (crossing, "1344×760", "25"))
  assert name not in filter_param_backup_values({name: 1})


def test_signal_mode_explains_model_stop_and_driver_responsibility(settings):
  _, by_name, _ = group_index(settings)
  item = by_name["SignalAssistMode"]
  assert (item["default"], item["min"], item["max"], item["risk"]) == (0, 0, 2, "high")
  for prefix, target, brake in (("", "정차 목표", "직접 제동"), ("e", "planned stop", "Brake when needed"), ("c", "停车目标", "主动制动")):
    assert all(word in item[prefix + "descr"] for word in (target, brake, "1928×1208"))


def test_navi_limit_display_is_opt_in(settings):
  _, by_name, _ = group_index(settings)
  item = by_name["NaviLimitDisplay"]
  assert (item["control"], item["default"], item["min"], item["max"]) == ("toggle", 0, 0, 1)
  assert item["related"] == ["HyundaiCameraSCC"]
  assert '{"NaviLimitDisplay", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for key in ("descr", "edescr", "cdescr"):
    assert "AUTO" in item[key] and "km/h" in item[key]
    assert [line.split(": ")[0] for line in item[key].splitlines()[-2:]] == ["0", "1"]


def test_rust_map_modes_and_unsupported_settings(settings):
  _, by_name, _ = group_index(settings)
  modes = by_name["ShowNavMap"]
  assert (modes["default"], modes["min"], modes["max"]) == (0, 0, 2)
  assert modes["options"]["ko"] == ["끔", "일반 지도(야간색)", "위성 지도"]
  menu = build_menu_categories(settings, by_name)
  network = next(g for cat in menu for g in cat["groups"] if g["id"] == "SYS_NET")
  assert network["sections"][0]["items"].count("ShowNavMap") == 1
  unsupported = {"MapboxStyle", "CanfdAprkDiag", "TeslaSpeedSync", "TeslaWheelHoldAction", "TeslaStalkHoldAction",
                 "TeslaWheelLeftTap", "TeslaWheelRightTap", "TeslaWheelLeftHold", "TeslaWheelRightHold",
                 "TeslaStalkHalfTap", "TeslaStalkFullTap"}
  assert unsupported.isdisjoint(by_name)
  assert all(unsupported.isdisjoint(item.get("related", ())) for item in by_name.values())


def test_tesla_switches_have_a_dedicated_browser_group(settings):
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  vehicle = next(category for category in categories if category["id"] == "VEHICLE")
  tesla = next(group for group in vehicle["groups"] if group["id"] == "TESLA")
  expected = [
    "TeslaAutoTurnSignals", "TeslaCanTrafficStop", "TeslaManualLaneSignals",
    "TeslaModelDesireSignals", "TeslaModelPathSignals", "TeslaAutoSpeedLimit",
    "TeslaDashSpeed", "TeslaBlindspotAlert", "TeslaBlindspotMuteStopped",
  ]
  assert tesla["count"] == len(expected)
  assert tesla["sections"][0]["items"] == expected
  for category in categories:
    for group in category["groups"]:
      if group["id"] != "TESLA":
        assert not set(expected).intersection(name for section in group["sections"] for name in section["items"])
  wheel = by_name["TeslaAutoSpeedLimit"]
  assert (wheel["control"], wheel["default"], wheel["min"], wheel["max"]) == ("toggle", 0, 0, 1)
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"TeslaAutoSpeedLimit", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert by_name["TeslaBlindspotAlert"]["related"] == ["TeslaBlindspotMuteStopped"]
  for key in expected[6:]:
    entry = by_name[key]
    for locale, description in (("ko", "descr"), ("en", "edescr"), ("zh", "cdescr")):
      if entry["control"] == "select":
        assert entry[description].splitlines()[1:] == [f"{i}: {choice}" for i, choice in enumerate(entry["options"][locale])]
  for key in expected[6:]:
    kind = "BOOL" if by_name[key]["control"] == "toggle" else "INT"
    assert by_name[key]["default"] == 0
    assert f'{{"{key}", {{PERSISTENT, {kind}, "0"}}}}' in params_keys
  assert '{"TeslaSpeedSync", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert '{"TeslaDashSpeed", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert '{"TeslaWheelHoldAction", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"TeslaStalkHoldAction", {PERSISTENT, INT, "0"}}' in params_keys


def _load_server_features(monkeypatch, *names):
  import importlib.util
  import sys
  import types
  # Load the real server feature modules independently of unrelated device/IPC routes.
  package = "openpilot.selfdrive.ssikssik.server.features"
  directory = Path(__file__).resolve().parents[1] / "features"
  namespace = types.ModuleType(package)
  namespace.__path__ = [str(directory)]
  monkeypatch.setitem(sys.modules, package, namespace)

  loaded = []
  for name in names:
    spec = importlib.util.spec_from_file_location(f"{package}.{name}", directory / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, module)
    spec.loader.exec_module(module)
    loaded.append(module)
  return loaded


@pytest.mark.asyncio
async def test_legacy_sound_catalog_exposes_and_saves_zero(tmp_path, monkeypatch):
  _, params_api, settings_api = _load_server_features(monkeypatch, "system", "params", "settings")
  from openpilot.selfdrive.ssikssik.server.services import params as param_service, settings as settings_service

  names = ("SoundVolumeAdjust", "SoundVolumeAdjustEngage")
  path = tmp_path / "settings.json"
  path.write_text(json.dumps({"params": [
    {"name": name, "group": "Sound", "min": 5, "max": 200, "default": 100, "unit": 5} for name in names
  ]}), encoding="utf-8")
  monkeypatch.setattr(settings_service, "settings_cache", {**settings_service.settings_cache, "path": str(path), "data": None})
  monkeypatch.setattr(settings_api, "settings_cache", settings_service.settings_cache)
  monkeypatch.setattr(param_service, "HAS_PARAMS", False)
  monkeypatch.setattr(param_service, "_mem_store", {})
  monkeypatch.setattr(settings_api, "HAS_PARAMS", False)
  monkeypatch.setattr(params_api, "append_param_change", lambda *args, **kwargs: None)
  monkeypatch.setattr(params_api, "is_drive_engaged", lambda request: False)

  catalog = json.loads((await settings_api.api_settings(None)).text)
  assert [(p["name"], p["min"], p["max"], p["unit"]) for p in catalog["items_by_group"]["Sound"]] == [
    (name, 0, 200, 5) for name in names
  ]

  class Request:
    def __init__(self, name):
      self.name = name

    async def json(self):
      return {"name": self.name, "value": 0}

  for name in names:
    response = await params_api.api_param_set(Request(name))
    assert response.status == 200
    assert json.loads(response.text)["value"] == 0
    assert param_service._mem_store[name] == "0"


def test_web_reset_matches_registered_defaults(params):
  # Read the header directly so a stale native extension cannot mask a changed default.
  registered = dict(re.findall(r'\{"(\w+)",\s*\{[^{}\n]+?,\s*[A-Z0-9_]+,\s*"([^"]*)"\s*\}\s*\}', PARAMS_KEYS_PATH.read_text(encoding="utf-8")))
  for item in params:
    name = item["name"]
    if name in {"CruiseButtonTest1", "CruiseButtonTest2", "CruiseButtonTest3"}:
      continue  # Legacy button timing defaults fall outside the web limits.
    if isinstance(item["default"], int):
      assert item["min"] <= item["default"] <= item["max"], name
    assert registered.get(name) == str(item["default"]), name


def test_general_buttons_and_single_following_response(settings):
  _, by_name, _ = group_index(settings)
  keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  retired = ["CruiseButtonMode", "CruiseGapLevels", *(f"CruiseSpeed{i}" for i in range(1, 6)),
             *(f"{name}{i}" for name in ("TFollowGap", "LeadAccelResponseTF") for i in range(1, 5))]
  for name in retired:
    assert name not in by_name and f'"{name}"' not in keys
  assert {"CruiseSpeedUnit", "CruiseSpeedUnitBasic", "CruiseButtonLongDelay", "LeadAccelResponse"} <= by_name.keys()
  assert by_name["LeadAccelResponse"]["title"] == "추종 반응"
  assert '{"ShowPathEnd", {PERSISTENT, INT, "1"}}' in keys


def test_gap_preset_catalog_shows_all_four_times():
  from openpilot.selfdrive.ssikssik.server.services.settings import read_settings_file
  catalog = read_settings_file(str(SETTINGS_PATH))
  _, by_name, _ = group_index(catalog)
  item = by_name["TFollowPreset"]
  assert (item["min"], item["max"], item["default"], item["control"]) == (-2, 1, 0, "segmented")
  assert item["options"]["ko"] == ["50% 또라이", "70% 미친놈", "100% 정상", "120% 할배"]
  assert item["risk"] == "high"
  step = by_name["TFollowStep"]
  assert (step["min"], step["max"], step["unit"], step["default"]) == (0, 50, 1, 0)
  assert '{"TFollowStep", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for i, percent in enumerate((50, 70, 100, 120)):
    for lang in ("ko", "en", "zh"):
      assert item["options"][lang][i].startswith(f"{percent}%")
    assert item["gap_times_cs"][item["min"] + i] == tuple(base * percent // 100 for base in (110, 120, 140, 160))


def test_gap_and_pass_speed_settings_are_shared_across_vehicles():
  from openpilot.selfdrive.ssikssik.server.services.settings import read_settings_file
  from openpilot.selfdrive.ssikssik.t_follow import read_gap_times_cs
  from types import SimpleNamespace

  groups, by_name, group_list = group_index(read_settings_file(str(SETTINGS_PATH)))
  for fingerprint in ("KIA_EV4", "GENESIS_GV80", ""):
    catalog, *_ = filter_settings_catalog_for_brand(groups, group_list, None, "hyundai", fingerprint=fingerprint)
    items = {item["name"]: item for group in catalog.values() for item in group}
    assert items["TFollowPreset"] == by_name["TFollowPreset"]
    assert items["TFollowStep"]["detail_parent"] == "TFollowPreset"
    for preset in (-2, -1, 0, 1):
      params = SimpleNamespace(get=lambda key, value=preset, **kwargs: value if key == "TFollowPreset" else 0)
      assert items["TFollowPreset"]["gap_times_cs"][preset] == read_gap_times_cs(params)
    assert items["TFollowDecelBoost"] == by_name["TFollowDecelBoost"]
    assert items["AutoOvertakeMaxDropPct"] == by_name["AutoOvertakeMaxDropPct"]
    for field in ("descr", "edescr", "cdescr"):
      assert "EV4" not in items["TFollowDecelBoost"][field]
      assert "EV4" not in items["AutoOvertakeMaxDropPct"][field]
    cutoff = items["AutoOvertakeMaxDropPct"]
    assert (cutoff["min"], cutoff["max"], cutoff["default"]) == (0, 70, 30)


@pytest.mark.asyncio
async def test_gap_preset_save_rejects_invalid_choice(monkeypatch, settings):
  _, api = _load_server_features(monkeypatch, "system", "params")
  from openpilot.selfdrive.ssikssik.server.services import params as service

  monkeypatch.setattr(api, "get_settings_cached", lambda: (settings, *group_index(settings)))
  monkeypatch.setattr(service, "HAS_PARAMS", False)
  monkeypatch.setattr(service, "_mem_store", {})
  monkeypatch.setattr(api, "append_param_change", lambda *args, **kwargs: None)
  monkeypatch.setattr(api, "is_drive_engaged", lambda request: False)
  key = "TFollowPreset"

  class Request:
    async def json(self):
      return {"name": key, "value": value}

  for value in (-2, "-1", 1, 0):
    assert (await api.api_param_set(Request())).status == 200
    assert service._mem_store == {key: str(value)}
  for value in (-3, -1.8, 70, True, None):
    assert (await api.api_param_set(Request())).status == 400
    assert service._mem_store == {key: "0"}

  key = "TFollowStep"
  for value in (0, "25", 50):
    assert (await api.api_param_set(Request())).status == 200
    assert service._mem_store[key] == str(value)
  for value in (-1, 0.5, 51, True, None):
    assert (await api.api_param_set(Request())).status == 400
    assert service._mem_store[key] == "50"

  key = "TFollowDecelBoost"
  for value in (20, 10, 0, 100, 0):
    assert (await api.api_param_set(Request())).status == 200
    assert service._mem_store[key] == str(value)


def test_previous_profile_keeps_shared_settings_only(settings, monkeypatch):
  from openpilot.selfdrive.ssikssik.server.services import setting_profiles
  monkeypatch.setattr(setting_profiles, "get_settings_cached", lambda: (settings, *group_index(settings)))
  values = {"CruiseButtonMode": 3, "CruiseSpeed1": 90, "CruiseGapLevels": 2, "TFollowGap1": 80,
            "LeadAccelResponseTF1": 5, "LeadAccelResponse": 3, "CruiseSpeedUnitBasic": 1}
  values.update(ShowPathEnd=0, ShowLaneInfo=2, ShowPathMode=14, ShowPathColor=3, ShowPathColorCruiseOff=5)
  profile = setting_profiles._sanitize_profile({"id": "old", "name": "기존 설정", "values": values})
  assert profile["values"] == {"LeadAccelResponse": 3, "CruiseSpeedUnitBasic": 1, "ShowPathEnd": 0}


def test_blind_spot_camera_overrides_retired(settings):
  for key in ("CanfdBvmView", "CanfdBvmAltTime", "CanfdBvmReverse"):
    assert key not in json.dumps(settings)
    assert key not in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert "LAB_BVM" not in json.dumps(settings)


def test_reverse_bvm_uses_a_fresh_opt_in(settings):
  _, by_name, _ = group_index(settings)
  name = "CanfdReverseBvmSide"
  item = by_name[name]
  assert (item["min"], item["max"], item["default"], item["unit"]) == (0, 3, 0, 1)
  assert item["options"] == {"ko": ["끔", "왼쪽", "오른쪽", "조향각 연동"], "en": ["Off", "Left", "Right", "Follow steering"],
                             "zh": ["关闭", "左侧", "右侧", "转角联动"]}
  for field in ("descr", "edescr", "cdescr"):
    assert all(word in item[field] for word in ("3:", "12°", "18°", "0.15"))
  assert '{"CanfdReverseBvmSide", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert [(cat["id"], group["id"]) for cat in settings["menu"] for group in cat["groups"]
          if name in group.get("params", [])] == [("VEHICLE", "VEH_CANFD")]


@pytest.mark.parametrize("brand,model,shown", [
  ("hyundai", "KIA_K8_HEV_PE", True), ("hyundai", "KIA_EV4", True),
  ("hyundai", "HYUNDAI_PALISADE", False), ("tesla", "TESLA_MODEL_Y", False),
])
def test_reverse_bvm_catalog_follows_vehicle(brand, model, shown):
  from openpilot.cereal import car
  cp = car.CarParams.new_message(brand=brand, carFingerprint=model)
  context = current_vehicle_settings_context({"CarParamsPersistent": cp.to_bytes()})
  assert context.brand == brand
  assert ("CanfdReverseBvmSide" not in context.hidden_settings) == shown


def test_web_driving_and_developer_settings(settings):
  _, by_name, _ = group_index(settings)
  menu = build_menu_categories(settings, by_name)
  groups = {(cat["id"], group["id"]): {k for section in group["sections"] for k in section["items"]}
            for cat in menu for group in cat["groups"]}
  assert ("DISPLAY", "DISP_PATH") not in groups
  assert "ShowPathEnd" in groups["DISPLAY", "DISP_SCREEN"]
  assert by_name["ShowPathEnd"]["default"] == 1
  keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name in ("ShowLaneInfo", "ShowPathMode", "ShowPathColor", "ShowPathColorCruiseOff"):
    assert name not in by_name and f'"{name}"' not in keys
  assert groups["SYSTEM", "SYS_DEVELOPER"] == {
    "ClusterLaneTest", "ClusterLaneTestValue", "ClusterLaneTestFrom", "ClusterLaneTestTo", "Ioniq9ClusterTest",
    "SteerAngleTest", "SpasSteerTest", "SpasSteerAssist", "CanfdBlinkerMenuTest", "CanfdHazardTest",
    "PalisadeBlinkerTest", "BlinkerStalkTest", "CanfdDebug", "VehicleNaviForkShadow", "ClusterHudDebug",
    "ShowLanePosition", "ShowPlotMode", "SoftwareMenu", "ModelWideFov", "WideTurnGuide", "HiPassGuide", "ShowUsb2canSettings",
  }
  assert "CanfdBlinkerSpas2Only" in groups["VEHICLE", "VEH_INDICATORS"]
  assert ("VEHICLE", "LAB_TEST") not in groups
  for field in ("group", "egroup", "cgroup"):
    assert by_name["SpasSteerAssist"][field] == by_name["SpasSteerTest"][field]


def test_developer_diagnostics_and_experiments(settings):
  _, by_name, _ = group_index(settings)
  menu = build_menu_categories(settings, by_name)
  assert by_name["ShowLanePosition"]["control"] == "toggle"
  assert '{"ShowLanePosition", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  expected = {
    "SpasSteerAssist": ("DEV_STEER", "[실험] RSPA 저속 조향각 확장 최대속도", 0),
    "ShowLanePosition": ("DEV_DEBUG", "현재 차로 위치 표시", 0),
    "ShowPlotMode": ("DEV_DEBUG", "디버그 그래프", 0),
    "SoftwareMenu": ("DEV_DEBUG", "소프트웨어 메뉴 사용", 1),
    "ModelWideFov": ("DEV_EXPERIMENTS", "모델 광각 시야 (실험)", 0),
    "HiPassGuide": ("DEV_EXPERIMENTS", "하이패스 유도선 보조 (실험)", 1),
    "WideTurnGuide": ("DEV_EXPERIMENTS", "광각 좌회전 유도선 보조 (실험)", 2),
  }
  for name, (section_id, title, default) in expected.items():
    locations = [(cat["id"], group["id"], section["id"]) for cat in menu for group in cat["groups"]
                 for section in group["sections"] for key in section["items"] if key == name]
    assert locations == [("SYSTEM", "SYS_DEVELOPER", section_id)]
    assert (by_name[name]["title"], by_name[name]["default"]) == (title, default)
  for item in ("STEER_MODEL_WIDE", "SYS_SW"):
    assert item not in json.dumps(settings["menu"])
  hp = by_name["HiPassGuide"]
  assert (hp["control"], hp["risk"], hp["min"], hp["max"], hp["related"]) == ("select", "high", 0, 2, ["UseHiPass"])
  assert "UseHiPass" in by_name
  for lang, key, default in (("ko", "descr", "관찰만"), ("en", "edescr", "Observe only"), ("zh", "cdescr", "仅观察")):
    assert hp["options"][lang][hp["default"]] == default
    assert all(f"{mode}:" in hp[key] for mode in range(3))
  assert '{"HiPassGuide", {PERSISTENT, INT, "1"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  guide = by_name["WideTurnGuide"]
  assert (guide["control"], guide["risk"], guide["min"], guide["max"], guide["unit"]) == ("select", "high", 0, 2, 1)
  assert guide["options"]["ko"] == ["꺼짐", "기록만", "보조"]
  assert guide["options"]["ko"][guide["default"]] == "보조"
  assert '{"WideTurnGuide", {PERSISTENT, INT, "2"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")


def test_rear_camera_hold_uses_meter_values_and_persistent_default(settings, params):
  hold = next(p for p in params if p["name"] == "AutoNaviRearCameraHoldDistance")
  assert (hold["min"], hold["max"], hold["default"], hold["unit"]) == (0, 300, 100, 10)
  assert '"AutoNaviRearCameraHoldDistance", {PERSISTENT, INT, "100"}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  cameras = next(group for group in speed["groups"] if group["id"] == "SPEED_CAMERA")
  assert hold["name"] in cameras["params"]


def test_jetlink_lane_change_boost_is_an_opt_in_lane_change_setting(settings, params):
  by_name = {p["name"]: p for p in params}
  boost = by_name["JetlinkLaneChangeBoost"]
  assert (boost["min"], boost["max"], boost["default"], boost["unit"]) == (100, 250, 100, 10)
  assert (boost["display_unit"], boost["risk"]) == ("percent", "high")
  assert boost["related"] == ["LaneChangeNeedTorque"]
  for key in ("descr", "edescr", "cdescr"):
    assert "250" in boost[key] and "0.6" in boost[key], key
  registry = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"JetlinkLaneChangeBoost", {PERSISTENT, INT, "100"}}' in registry
  compat = PARAMS_KEYS_PATH.parents[2] / "rust" / "crates" / "params" / "ssikssik-compat.inc"
  assert '"JetlinkLaneChangeBoost"' not in compat.read_text(encoding="utf-8")
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  steering = next(group for group in driving["groups"] if group["id"] == "STEER")
  lane_change = next(group for group in steering["groups"] if group["id"] == "STEER_LANECHANGE")
  names = lane_change["params"]
  assert names.index("JetlinkLaneChangeBoost") == names.index("LaneLineCheck") + 1


def test_onnx_vision_toggle_uses_existing_runtime_flag_and_first_steering_section(settings, params):
  by_name = {p["name"]: p for p in params}
  vision = by_name["ShareData"]
  assert (vision["control"], vision["min"], vision["max"], vision["default"]) == ("toggle", 0, 1, 0)
  assert vision["risk"] == "high"
  assert '{"ShareData", {PERSISTENT, INT, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  steering = next(group for group in driving["groups"] if group["id"] == "STEER")
  onnx = steering["groups"][0]
  lane_change = next(group for group in steering["groups"] if group["id"] == "STEER_LANECHANGE")
  assert onnx["id"] == "STEER_ONNX"
  detail_names = [
    "OnnxBsdEnabled",
    "OnnxLaneThreshold", "OnnxLaneIntervalMs", "OnnxBsdThreshold",
    "OnnxBsdSmoothingMs", "OnnxBsdIntervalMs",
  ]
  assert onnx["params"] == ["ShareData", *detail_names]
  assert "ShareData" not in lane_change["params"]
  for name in detail_names:
    assert by_name[name]["detail_parent"] == "ShareData"
    assert by_name[name]["detail_section"] in ("lane", "bsd")
    assert f'{{"{name}", {{PERSISTENT, INT,' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  bsd_enabled = by_name["OnnxBsdEnabled"]
  assert (bsd_enabled["control"], bsd_enabled["min"], bsd_enabled["max"], bsd_enabled["default"]) == ("toggle", 0, 1, 0)
  for title in ("title", "etitle", "ctitle"):
    assert "ONNX" in vision[title]


def test_obsolete_lead_response_settings_are_removed(settings, params):
  removed = {"JLeadFactor3", "RadarReactionFactor"}
  by_name = {p["name"] for p in params}
  assert removed.isdisjoint(by_name)
  assert all(
    removed.isdisjoint(group.get("params", []))
    for category in settings["menu"]
    for section in category.get("groups", [])
    for group in section.get("groups", [])
  )
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert all(name not in params_keys for name in removed)


def test_automatic_driving_mode_exposes_manual_normal_and_eco_choices(params):
  by_name = {p["name"]: p for p in params}
  automatic = by_name["MyDrivingModeAuto"]
  assert (automatic["min"], automatic["max"], automatic["default"]) == (0, 2, 0)
  assert "1: 일반 ↔ 안전" in automatic["descr"]
  assert "2: 에코 ↔ 안전" in automatic["descr"]


def test_longitudinal_comfort_settings_use_driver_facing_language(params):
  by_name = {p["name"]: p for p in params}

  assert "DynamicTFollow" not in by_name

  lead_accel_response = by_name["LeadAccelResponse"]
  assert (lead_accel_response["min"], lead_accel_response["max"], lead_accel_response["default"]) == (0, 5, 0)
  assert lead_accel_response["control"] == "select"
  assert all(lead_accel_response[key].strip() for key in ("descr", "edescr", "cdescr"))
  assert lead_accel_response["options"]["ko"][3] == "3 균형 추종"
  assert lead_accel_response["options"]["ko"][-1] == "5 최대 추종(시험)"

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"LeadAccelResponse", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"DynamicTFollow",' not in params_keys

  lane_change = by_name["DynamicTFollowLC"]
  assert lane_change["default"] == 100
  assert "100: 추가 완화 없음" in lane_change["descr"]

  driving_mode = by_name["MyDrivingMode"]
  assert "ComfortBrake" not in driving_mode["descr"]
  assert "멀리서부터 천천히 감속" in driving_mode["descr"]


def test_deceleration_gap_margin_defaults_match_registry(params):
  decel_margin = next(p for p in params if p["name"] == "TFollowDecelBoost")
  assert decel_margin["default"] == 0
  assert "목표 간격" in decel_margin["descr"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"TFollowDecelBoost", {PERSISTENT, INT, "0"}}' in params_keys


def test_longitudinal_pid_defaults_match_registry(params):
  by_name = {p["name"]: p for p in params}
  assert tuple(by_name[name]["default"] for name in (
    "LongTuningKpV", "LongTuningKiV", "LongTuningKf",
  )) == (100, 0, 100)
  for name in ("LongTuningKpV", "LongTuningKiV", "LongTuningKf"):
    assert by_name[name]["hidden_brands"] == ["hyundai", "toyota"]
    assert "Toyota/Lexus" in by_name[name]["edescr"]
    assert "현대·기아·제네시스" in by_name[name]["descr"]
    assert "hidden and ignored" in by_name[name]["edescr"].lower()

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name, default in (
    ("LongTuningKpV", 100),
    ("LongTuningKiV", 0),
    ("LongTuningKf", 100),
  ):
    assert f'{{"{name}", {{PERSISTENT, INT, "{default}"}}}}' in params_keys


@pytest.mark.parametrize("brand", ["hyundai", "toyota"])
def test_fixed_tuning_catalog_hides_longitudinal_pid_settings(settings, brand):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  hidden = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}

  filtered_groups, filtered_groups_list, filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, brand, hda1_ccnc=True,  # HDA1 test visible: brand rule only
  )
  visible_names = {item["name"] for items in filtered_groups.values() for item in items}
  menu_names = {
    name
    for category in filtered_categories
    for group in category["groups"]
    for section in group["sections"]
    for name in section["items"]
  }

  assert hidden_names == hidden
  assert hidden.isdisjoint(visible_names)
  assert hidden.isdisjoint(menu_names)
  assert all(
    group["count"] == sum(1 for item in filtered_groups[group["group"]]
                          if not item.get("detail_parent") and not item.get("search_only"))
    for group in filtered_groups_list
  )


def test_other_brands_keep_longitudinal_pid_settings(settings):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered_groups, _filtered_groups_list, _filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, "gm", hda1_ccnc=True,
  )
  visible_names = {item["name"] for items in filtered_groups.values() for item in items}

  assert hidden_names == set()
  assert {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"} <= visible_names


@pytest.mark.parametrize("car_name", [
  b"HYUNDAI_IONIQ_5_PE",
  "KIA_EV6",
  "GENESIS_G80_2ND_GEN_FL",
])
def test_vehicle_brand_falls_back_to_hkg_car_name(car_name):
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": None, "CarName": car_name}.get(name)

  assert current_vehicle_brand(FakeParams()) == "hyundai"


def test_vehicle_brand_does_not_hide_settings_for_other_car_name():
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": None, "CarName": "TOYOTA_RAV4"}.get(name)

  assert current_vehicle_brand(FakeParams()) == ""


@pytest.mark.parametrize("fingerprint,pedal,longitudinal,expected", [
  ("KIA_RAY_EV", True, True, True),
  ("KIA_RAY_EV", False, True, False),
  ("KIA_RAY_EV", True, False, False),
  ("HYUNDAI_CASPER_EV", True, True, False),
])
def test_ray_pedal_catalog_uses_identified_capability(settings, fingerprint, pedal, longitudinal, expected):
  from openpilot.cereal import car
  from opendbc.car.hyundai.values import HyundaiFlags
  cp = car.CarParams.new_message(brand="hyundai", carFingerprint=fingerprint,
                                openpilotLongitudinalControl=longitudinal)
  cp.flags = int(HyundaiFlags.CC_ONLY_CAR | (HyundaiFlags.PEDAL_INTERCEPTOR if pedal else 0))
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": cp.to_bytes(), "CarName": fingerprint,
              "CommaPedalEnabled": b"1"}.get(name)
  vehicle = current_vehicle_settings_context(FakeParams())
  brand, active_pedal = vehicle.brand, vehicle.ray_pedal_control
  assert (brand, active_pedal) == ("hyundai", expected)
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered, counts, menu, hidden = filter_settings_catalog_for_brand(
    groups, groups_list, categories, brand, ray_pedal_control=active_pedal, hda1_ccnc=True)
  tuning = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}
  visible = {item["name"] for items in filtered.values() for item in items}
  menu_names = {name for category in menu for group in category["groups"]
                for section in group["sections"] for name in section["items"]}
  assert (tuning <= visible) == expected
  assert (tuning <= menu_names) == expected
  assert tuning <= {item["name"] for items in groups.values() for item in items}
  assert all(group["count"] == sum(not item.get("detail_parent") and not item.get("search_only")
                                  for item in filtered[group["group"]]) for group in counts)
  assert hidden == (set() if expected else tuning)


@pytest.mark.parametrize("car_params", [None, b"invalid"])
def test_pending_pedal_toggle_alone_keeps_fixed_brand_catalog(car_params):
  class FakeParams:
    def get(self, name):
      return {"CarParamsPersistent": car_params, "CarName": "KIA_RAY_EV", "CommaPedalEnabled": b"1"}.get(name)
  assert current_vehicle_settings_context(FakeParams()) == VehicleSettingsContext(brand="hyundai")


@pytest.mark.parametrize("brand,model,steering,tuning,counts", [
  ("hyundai", "KIA_EV4", "angle", "torque", (0, 1, 0)),  # angle takes priority over the tuning union
  ("hyundai", "GENESIS_GV80", "torque", "torque", (0, 0, 7)),
  ("tesla", "TESLA_MODEL_Y", "angle", "pid", (9, 0, 0)),
  ("gm", "CHEVROLET_VOLT", "torque", "pid", (0, 0, 7)),
  ("gm", "CADILLAC_CT6_ACC", "torque", "pid", (0, 0, 7)),
  ("toyota", "TOYOTA_PRIUS", "torque", "pid", (0, 0, 0)),
  ("mock", "MOCK", "torque", "pid", (9, 1, 7)),
  ("hyundai", "", "torque", "pid", (9, 1, 7)),
  ("", "", "torque", "pid", (9, 1, 7)),
])
def test_vehicle_settings_visibility(settings, brand, model, steering, tuning, counts):
  from openpilot.cereal import car
  cp = car.CarParams.new_message(brand=brand, carFingerprint=model, steerControlType=steering)
  cp.lateralTuning.init(tuning)
  vehicle = current_vehicle_settings_context({"CarParamsPersistent": cp.to_bytes()})
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered, _, menu, hidden = filter_settings_catalog_for_brand(
    groups, groups_list, categories, vehicle.brand, fingerprint=vehicle.fingerprint, torque_available=vehicle.torque_available,
    angle_control=vehicle.angle_control, hidden_settings=vehicle.hidden_settings)
  names = {item["name"] for items in filtered.values() for item in items}
  menu_names = {k for cat in menu for group in cat["groups"] for section in group["sections"] for k in section["items"]}
  assert names == menu_names == set(by_name) - hidden
  assert tuple(sum(k.startswith(prefix) for k in names) for prefix in ("Tesla", "EV4Shudder", "LateralTorque")) == counts
  assert "WideTurnGuide" in names
  limits_and_nnff = {"NNFF", "CustomSteerMax", "CustomSteerDeltaUp", "CustomSteerDeltaDown",
                     "CustomSteerDeltaUpLC", "CustomSteerDeltaDownLC"}
  assert names & limits_and_nnff == (set() if steering == "angle" and model else limits_and_nnff)
  if brand in ("gm", "tesla", "toyota"):
    assert {"IsLdwsCar", "MaxAngleFrames", "CommaPedalEnabled", "Ioniq9ClusterTest", "PalisadeBlinkerTest"}.isdisjoint(names)
    assert "DisableMinSteerSpeed" in names
  assert {"CruiseButtonTest1", "CruiseButtonTest2", "CruiseButtonTest3", "LaneChangeNeedTorque"} <= names
  assert all(section["items"] for cat in menu for group in cat["groups"] for section in group["sections"])
  assert categories == build_menu_categories(settings, by_name)


@pytest.fixture
def settings_feature(monkeypatch, settings):
  import importlib.util
  import sys
  import types
  # Load the real settings feature independently of unrelated device/IPC routes.
  package = "openpilot.selfdrive.ssikssik.server.features"
  directory = Path(__file__).resolve().parents[1] / "features"
  namespace = types.ModuleType(package)
  namespace.__path__ = [str(directory)]
  monkeypatch.setitem(sys.modules, package, namespace)
  spec = importlib.util.spec_from_file_location(package + ".settings", directory / "settings.py")
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)
  groups, by_name, groups_list = group_index(settings)
  parts = settings, groups, by_name, groups_list
  monkeypatch.setattr(feature, "get_settings_cached", lambda: parts)
  monkeypatch.setitem(feature.settings_cache, "categories", build_menu_categories(settings, by_name))
  monkeypatch.setattr(feature, "HAS_PARAMS", False)
  for name, result in (
    ("get_ssh_key_status", {}),
    ("read_setting_profiles", {}), ("read_popular_values_memory", {}), ("read_setting_unit_index", {}),
    ("get_device_network_snapshot", {}), ("get_device_setting_group_names", []),
  ):
    monkeypatch.setattr(feature, name, lambda result=result: result)
  monkeypatch.setattr(feature, "get_device_setting_values", lambda status: {})
  monkeypatch.setattr(feature, "observe_param_values", lambda values: None)
  monkeypatch.setattr(feature, "get_param_values", lambda names, defaults: {
    name: 50 if name == "LongTuningKiV" else defaults[name] for name in names})
  return feature


def test_settings_catalog_and_snapshot_follow_vehicle_capability_changes(monkeypatch, settings_feature):
  feature = settings_feature
  _, groups, _, _ = feature.get_settings_cached()
  tuning = {"LongTuningKpV", "LongTuningKiV", "LongTuningKf"}
  favorites = ["LongTuningKiV", "ShowTpms", "ObdBleDongle", "TeslaAutoSpeedLimit", "LateralTorqueCustom", "NNFF", "CustomSteerMax"]
  monkeypatch.setattr(feature, "read_setting_favorites", lambda: {"favorites": favorites})
  for active, device in ((True, "mici"), (False, "mici"), (True, "tici")):
    monkeypatch.setattr(feature, "current_device_type", lambda device=device: device)
    vehicle = VehicleSettingsContext("hyundai", active, fingerprint="KIA_RAY_EV", torque_available=active)
    monkeypatch.setattr(feature, "current_vehicle_settings_context", lambda vehicle=vehicle: vehicle)
    catalog = feature._settings_catalog_payload()
    snapshot = feature._settings_snapshot_payload()
    visible = {item["name"] for items in catalog["items_by_group"].values() for item in items}
    assert (tuning <= visible) == active
    assert (tuning <= snapshot["values"].keys()) == active
    assert ("ShowTpms" in visible) == ("ShowTpms" in snapshot["values"]) == (device != "mici")
    assert "TeslaAutoSpeedLimit" not in visible
    assert ("LateralTorqueCustom" in visible) == active
    assert set(snapshot["values"]) == visible
    assert snapshot["favorites"] == [name for name in favorites if name in visible]
    if active:
      assert snapshot["values"]["LongTuningKiV"] == 50

  from openpilot.cereal import car
  torque_names = {item["name"] for item in groups["조향토크"]}
  assert len(torque_names) == 13
  monkeypatch.setattr(feature, "current_device_type", lambda: "mici")
  for model, steering in (("KIA_EV4", "angle"), ("GENESIS_GV80", "torque"), ("", "angle")):
    cp = car.CarParams.new_message(brand="hyundai", carFingerprint=model, steerControlType=steering)
    cp.lateralTuning.init("torque")
    params = {"CarParamsPersistent": cp.to_bytes()}
    monkeypatch.setattr(feature, "current_vehicle_settings_context", lambda params=params: current_vehicle_settings_context(params))
    snapshot = feature._settings_snapshot_payload()
    catalog = snapshot["settings"]
    visible = {item["name"] for items in catalog["items_by_group"].values() for item in items}
    show = model != "KIA_EV4"
    assert (visible & torque_names) == (torque_names if show else set())
    assert any("STEER_TORQUE" in section["id"] for cat in catalog["categories"] for group in cat["groups"]
               for section in group["sections"]) == show
    assert any(g["group"] == "조향토크" for g in catalog["groups"]) == show
    assert set(snapshot["values"]) == visible
    assert snapshot["favorites"] == [name for name in favorites if name in visible]
    assert "LaneChangeNeedTorque" in visible
    if model == "KIA_EV4":
      assert "EV4ShudderDamping" in visible


def test_vehicle_specific_settings_follow_current_car(monkeypatch, settings_feature):
  from openpilot.cereal import car
  from opendbc.car.hyundai.values import CAR, HyundaiFlags, HyundaiSafetyFlags

  feature = settings_feature
  keys = {"DisableMinSteerSpeed", "IsLdwsCar", "MaxAngleFrames", "CommaPedalEnabled", "Ioniq9ClusterTest", "PalisadeBlinkerTest"}
  params = {"CarName": b"KIA_EV4"}
  monkeypatch.setattr(feature, "current_device_type", lambda: "mici")
  monkeypatch.setattr(feature, "current_vehicle_settings_context", lambda: current_vehicle_settings_context(params))
  monkeypatch.setattr(feature, "read_setting_favorites", lambda: {"favorites": sorted(keys)})

  def check(expected):
    snapshot = feature._settings_snapshot_payload()
    catalog = snapshot["settings"]
    visible = {item["name"] for items in catalog["items_by_group"].values() for item in items}
    menu = {name for cat in catalog["categories"] for g in cat["groups"] for sec in g["sections"] for name in sec["items"]}
    assert visible == menu == set(snapshot["values"])
    assert visible & keys == set(snapshot["favorites"]) == expected
    assert "LaneChangeNeedTorque" in visible
    assert {"HyundaiCanfdClusterDirectTx", "ClusterHud", "BlinkerStalkTest"} <= visible

  check(keys)  # CarName alone is not enough.
  classic = {"IsLdwsCar", "MaxAngleFrames"}
  for model, angle, camera, cgw, expected in (
    (CAR.KIA_EV4, True, True, False, set()),
    (CAR.KIA_EV4, True, False, False, set()),
    (CAR.HYUNDAI_IONIQ_9, True, True, False, {"Ioniq9ClusterTest"}),
    (CAR.HYUNDAI_IONIQ_9, True, False, False, set()),
    (CAR.GENESIS_GV80, False, False, False, {"MaxAngleFrames"}),
    (CAR.HYUNDAI_ELANTRA, False, False, True, classic | {"DisableMinSteerSpeed", "PalisadeBlinkerTest"}),
    (CAR.HYUNDAI_PALISADE, False, False, False, classic),
    (CAR.KIA_RAY_EV, False, False, False, classic | {"CommaPedalEnabled"}),
  ):
    # A zero runtime minimum also occurs when the driver enabled DisableMinSteerSpeed.
    cp = car.CarParams.new_message(brand="hyundai", carFingerprint=str(model), minSteerSpeed=0,
                                  steerControlType="angle" if angle else "torque", openpilotLongitudinalControl=camera)
    cp.flags = int(model.config.flags | (HyundaiFlags.CAMERA_SCC if camera else 0) | (HyundaiFlags.ANGLE_CONTROL if angle else 0))
    cp.init("safetyConfigs", 1)[0].safetyParam = int(HyundaiSafetyFlags.PALISADE_CGW_TEST) if cgw else 0
    params["CarParamsPersistent"] = cp.to_bytes()
    check(expected)
  params["CarParamsPersistent"] = b"invalid"
  check(keys)


def test_c3x_lite_hardware_setting_is_exposed(settings, params):
  by_name = {p["name"]: p for p in params}
  c3x_lite = by_name["HardwareC3xLite"]
  assert (c3x_lite["min"], c3x_lite["max"], c3x_lite["default"]) == (0, 1, 0)
  assert c3x_lite["control"] == "toggle"
  assert c3x_lite["risk"] == "high"

  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  device_hardware = next(group for group in vehicle["groups"] if group["id"] == "VEH_DEVICE")
  assert device_hardware["params"] == ["HardwareC3xLite", "CommaPedalEnabled", "ObdBleDongle"]


def test_obd_and_gps_calibration_are_opt_in(settings, params):
  by_name = {p["name"]: p for p in params}
  keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name in ("ObdBleDongle", "GpsSpeedCalib"):
    item = by_name[name]
    assert (item["control"], item["min"], item["max"], item["default"]) == ("toggle", 0, 1, 0)
    assert '{"' + name + '", {PERSISTENT, BOOL, "0"}}' in keys


def test_functional_menu_sections(settings):
  _, by_name, _ = group_index(settings)
  menu = build_menu_categories(settings, by_name)
  sections = {(group["id"], section["id"]): section["items"]
              for category in menu for group in category["groups"] for section in group["sections"]}
  for location, names in {
    ("DISP_HUD", "HUD_SCREEN"): ["ShowCameraWithCluster"],
    ("SPEED", "SPEED_LIMIT"): ["GpsSpeedCalib"],
    ("START_AUTO", "BASIC_AUTOCRUISE"): ["AutoRoadSpeedOnEngage"],
    ("CRUISE", "CRUISE_STOPGO"): ["StopGoLongAssist"],
    ("BUTTON_PRESET", "BUTTON_MODE"): ["PaddleSignalPriority"],
    ("ATC_GENERAL", "ATC_MODEL"): ["MapCarHeading", "NavModelCommand", "NooLaneLineGuard", "NooSignalStop", "AtcLaneChangeTime", "AtcGapSeek"],
    ("STEER", "STEER_CENTER"): ["CameraOffset"],
  }.items():
    assert set(names) <= set(sections[location])
  assert sorted(name for names in sections.values() for name in names) == sorted(by_name)
  assert all(item["group"] not in {"ej", "Joongyu Lab"} for item in by_name.values())

  def check_menu(nodes):
    for node in nodes:
      assert node.get("groups") or node.get("params")
      for language in ("ko", "en", "zh"):
        assert not node[language].startswith(("ej ·", "Joongyu Lab"))
      check_menu(node.get("groups", []))
  check_menu(settings["menu"])


def test_comma_pedal_toggle_is_default_off_and_under_device_hardware(settings, params):
  by_name = {p["name"]: p for p in params}
  pedal = by_name["CommaPedalEnabled"]
  assert pedal["title"] == "Comma Pedal사용"
  assert pedal["descr"].startswith("ACC 미장착 차량(CC_ONLY_CAR)에서 Comma Pedal로 가감속을 제어함.")
  for key in ("descr", "edescr", "cdescr"):
    assert "CC_ONLY_CAR" in pedal[key] and "Cruise ready" in pedal[key]
    assert "HardwareC3xLite" not in pedal[key]
  assert "순정 크루즈 컨트롤이 우선" in pedal["descr"]
  assert (pedal["min"], pedal["max"], pedal["default"]) == (0, 1, 0)
  assert pedal["control"] == "toggle"
  assert pedal["risk"] == "high"
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"CommaPedalEnabled", {PERSISTENT, INT, "0"}}' in params_keys
  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  device_hardware = next(group for group in vehicle["groups"] if group["id"] == "VEH_DEVICE")
  assert pedal["name"] in device_hardware["params"]


def test_wide_camera_fallback_setting_is_exposed(settings, params):
  by_name = {p["name"]: p for p in params}
  use_wide_camera = by_name["UseWideCamera"]
  assert (use_wide_camera["min"], use_wide_camera["max"], use_wide_camera["default"]) == (0, 1, 1)
  assert use_wide_camera["control"] == "toggle"
  assert use_wide_camera["risk"] == "high"
  assert "재부팅" in use_wide_camera["descr"]
  assert "Reboot" in use_wide_camera["edescr"]

  system = next(category for category in settings["menu"] if category["id"] == "SYSTEM")
  camera = next(group for group in system["groups"] if group["id"] == "SYS_CAMERA")
  assert camera["params"] == ["UseWideCamera", "SsikssikVisionEnabled"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"UseWideCamera", {PERSISTENT, BOOL, "1"}}' in params_keys


def test_removed_clock_limit_settings_are_absent(settings, params):
  system = next(category for category in settings["menu"] if category["id"] == "SYSTEM")
  assert "SYS_PERF" not in {group["id"] for group in system["groups"]}
  names = {p["name"] for p in params}
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name in ("CpuClockMode", "GpuClockMode"):
    assert name not in names
    assert f'"{name}"' not in params_keys


def test_driver_monitoring_setting_is_default_on_search_only_and_session_state_is_internal(settings, params):
  by_name = {p["name"]: p for p in params}
  enabled = by_name["DriverMonitoringEnabled"]
  assert (enabled["min"], enabled["max"], enabled["default"]) == (0, 1, 1)
  assert enabled["control"] == "toggle"
  assert enabled["risk"] == "high"
  assert enabled["search_only"] is True
  assert "DM 카메라" in enabled["descr"] and "법규" in enabled["descr"]
  assert "DM camera" in enabled["edescr"] and "laws" in enabled["edescr"]
  assert "DriverMonitoringSessionDisabled" not in by_name

  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  driver_monitoring = next(group for group in vehicle["groups"] if group["id"] == "VEH_DM")
  assert driver_monitoring["params"][:2] == ["DriverMonitoringEnabled", "DriverMonitoringMode"]

  groups, indexed, _ = group_index(settings)
  categories = build_menu_categories(settings, indexed)
  driver_monitoring_view = next(
    group for category in categories for group in category["groups"] if group["id"] == "VEH_DM"
  )
  assert "DriverMonitoringEnabled" in driver_monitoring_view["sections"][0]["items"]
  assert driver_monitoring_view["count"] == sum(
    1 for name in driver_monitoring["params"]
    if not indexed[name].get("detail_parent") and not indexed[name].get("search_only")
  )
  assert enabled in groups[enabled["group"]]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"DriverMonitoringEnabled", {PERSISTENT, BOOL, "1"}}' in params_keys
  assert '{"DriverMonitoringSessionDisabled", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}}' in params_keys


def test_shared_indicators_are_only_in_vehicle_settings(settings):
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  vehicle = next(c for c in categories if c["id"] == "VEHICLE")
  [card] = [g for g in vehicle["groups"] if g["id"] == "VEH_INDICATORS"]
  assert {s["id"]: s["items"] for s in card["sections"]} == {
    "INDICATOR_AUTO": ["AutoBlinkerControl", "ManualLaneChangeIndicator", "ManualTurnIndicator",
                       "ModelDesireIndicator", "ModelPathIndicator"],
    "INDICATOR_OUTPUT": ["CanfdBlinkerKick", "CanfdBlinkerKickMode", "CanfdBlinkerKickModelMode", "CanfdBlinkerSpas2Only"],
    "LAB_BLINKER_HOLD": ["TunnelLaneChangeHold", "RoundaboutLaneChangeHold"],
    "INDICATOR_LEVER": ["BlinkerLatchedTurn", "LaneChangeLeverWait"],
  }
  names = [key for c in categories for g in c["groups"] for s in g["sections"] for key in s["items"]]
  for section in card["sections"]:
    for key in section["items"]:
      assert names.count(key) == 1
  assert by_name["AutoTurnControlRightLaneChange"]["detail_parent"] == "AutoTurnControl"


def test_atc_has_one_shared_control_group_and_stock_route_switches(settings):
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  driving = next(category for category in categories if category["id"] == "DRIVING")
  assert [c["id"] for c in categories] == ["DRIVING", "VEHICLE", "DISPLAY", "SYSTEM"]
  groups = {g["id"]: g for g in driving["groups"]}
  assert "VNAVI" not in groups
  general = groups["ATC_GENERAL"]
  assert [section["id"] for section in general["sections"]] == [
    "ATC_SHARED", "VNAVI_TBT", "VNAVI_CURVE", "VNAVI_JUNCTION", "ATC_MODEL",
  ]
  shared, tbt, curve, junction, nav_model = general["sections"]
  assert len(curve["items"]) == 5
  assert junction["items"] == ["VehicleNaviJunctionAssist"]
  assert not any(key.startswith("VehicleNaviAtc") for key in by_name)
  registry = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '"VehicleNaviAtc' not in registry
  for key in shared["items"] + tbt["items"]:
    assert f'"{key}"' in registry
  for key in ("AtcPreLaneChange", "VehicleNaviForkShadow"):
    assert by_name[key]["default"] == 0
    assert '{"' + key + '", {PERSISTENT, BOOL, "0"}}' in registry

  placements = {name: (cat["id"], group["id"], section["id"])
                for cat in categories for group in cat["groups"] for section in group["sections"] for name in section["items"]}
  listed = [name for cat in categories for group in cat["groups"] for section in group["sections"] for name in section["items"]]
  assert len(listed) == len(set(listed)) and set(listed) == set(by_name)
  steering = next(group for group in driving["groups"] if group["id"] == "STEER")
  lane_change = next(section for section in steering["sections"] if section["id"] == "STEER_LANECHANGE")
  assert {"LaneChangeNeedTorque", "LaneChangeDelay", "LaneChangeBsd", "LaneLineCheck"} <= set(lane_change["items"])
  assert not {"AutoTurnControl", "AutoTurnControlSpeedTurn", "AutoTurnControlTurnEnd", "AutoTurnMapChange", "AtcPreLaneChange", "UseHiPass"}.intersection(lane_change["items"])
  assert set(shared["items"]) == {
    "AutoTurnControlHighwaySpeed",
    "AutoTurnControl", "AutoTurnControlRightLaneChange", "AutoTurnControlSpeedTurn", "AutoTurnControlTurnEnd",
    "AutoTurnMapChange", "AtcPreLaneChange", "AtcPreLaneChangeDistance", "AtcCityPreLaneChangeDistance",
  }
  assert by_name["AutoTurnControlRightLaneChange"]["detail_parent"] == "AutoTurnControl"
  assert nav_model["items"] == ["MapCarHeading", "NavModelCommand", "NooLaneLineGuard", "NooSignalStop", "AtcLaneChangeTime", "AtcGapSeek"]
  assert general["count"] == 23
  assert [by_name[k]["default"] for k in ("NooLaneLineGuard", "NooSignalStop", "AtcLaneChangeTime", "AtcGapSeek")] == [0, 0, 8, 0]
  assert tbt["items"] == ["VehicleNaviRouteDrive", "VehicleNaviAllowWithoutLong", "UseHiPass"]
  assert "VehicleNaviForkAtc" not in by_name
  assert "UseHiPass" not in lane_change["items"]
  assert by_name["UseHiPass"]["default"] == 0
  assert by_name["UseHiPass"]["control"] == "toggle"
  assert '{"UseHiPass", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert placements["AutoTurnControlRightLaneChange"] == ("DRIVING", "ATC_GENERAL", "ATC_SHARED")


def test_shared_indicator_settings_are_listed_under_vehicle(settings):
  _, by_name, _ = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  placements = {name: (category["id"], group["id"], section["id"])
                for category in categories for group in category["groups"]
                for section in group["sections"] for name in section["items"]}
  for name in ("AutoBlinkerControl", "ManualLaneChangeIndicator", "ManualTurnIndicator",
               "ModelDesireIndicator", "ModelPathIndicator"):
    assert placements[name] == ("VEHICLE", "VEH_INDICATORS", "INDICATOR_AUTO")
  for name in ("CanfdBlinkerKick", "CanfdBlinkerKickMode"):
    assert placements[name] == ("VEHICLE", "VEH_INDICATORS", "INDICATOR_OUTPUT")
  assert placements["CanfdBlinkerKickModelMode"] == ("VEHICLE", "VEH_INDICATORS", "INDICATOR_OUTPUT")


USB2CAN_ONLY = {"ManualLaneChangeIndicator", "ManualTurnIndicator", "ModelDesireIndicator", "ModelPathIndicator"}


def test_usb2can_switch_is_a_developer_toggle(settings):
  _, by_name, _ = group_index(settings)
  menu = build_menu_categories(settings, by_name)
  locations = [(cat["id"], group["id"], section["id"]) for cat in menu for group in cat["groups"]
               for section in group["sections"] for key in section["items"] if key == "ShowUsb2canSettings"]
  assert locations == [("SYSTEM", "SYS_DEVELOPER", "DEV_MENU")]
  switch = by_name["ShowUsb2canSettings"]
  assert (switch["group"], switch["control"], switch["default"], switch["min"], switch["max"]) == ("개발자 설정", "toggle", 0, 0, 1)
  assert '{"ShowUsb2canSettings", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  # Only the external-device observers. Automatic control and every Panda/SPAS option stay listed.
  assert {name for name, item in by_name.items() if item.get("usb2can_only")} == USB2CAN_ONLY
  for name in USB2CAN_ONLY:
    assert by_name[name]["usb2can_only"] is True
    assert "USB2CAN" in by_name[name]["descr"] and "USB2CAN" in by_name[name]["edescr"] and "USB2CAN" in by_name[name]["cdescr"]


@pytest.mark.parametrize("shown", [True, False])
def test_usb2can_only_settings_follow_the_developer_switch(settings, shown):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered_groups, filtered_list, filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, "hyundai", fingerprint="KIA_EV4", angle_control=True, hda1_ccnc=True,
    show_usb2can=shown,
  )
  visible = {item["name"] for items in filtered_groups.values() for item in items}
  menu = {name for category in filtered_categories for group in category["groups"] for section in group["sections"]
          for name in section["items"]}
  assert (USB2CAN_ONLY <= visible) == shown and (USB2CAN_ONLY <= menu) == shown
  assert USB2CAN_ONLY.isdisjoint(visible) != shown and USB2CAN_ONLY.isdisjoint(menu) != shown
  assert (USB2CAN_ONLY <= hidden_names) != shown
  kept = {"AutoBlinkerControl", "CanfdBlinkerKick", "CanfdBlinkerKickMode", "CanfdBlinkerKickModelMode",
          "CanfdBlinkerSpas2Only", "BlinkerLatchedTurn", "LaneChangeLeverWait", "ShowUsb2canSettings"}
  assert kept <= visible and kept <= menu
  indicators = next(g for c in filtered_categories for g in c["groups"] if g["id"] == "VEH_INDICATORS")
  assert indicators["count"] == sum(len(s["items"]) for s in indicators["sections"])
  count = {g["group"]: g["count"] for g in filtered_list}["방향지시등"]
  assert count == len(filtered_groups["방향지시등"])
  # The cached source catalogue keeps every definition, so saved values remain readable.
  assert USB2CAN_ONLY <= {item["name"] for item in groups["방향지시등"]}


@pytest.mark.parametrize("shown", [True, False])
def test_external_hud_settings_follow_the_device_switch(settings, shown):
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  hud = {item["name"] for item in groups["외부 HUD"]}
  assert {"ClusterHud", "ClusterHudDebug", "ClusterNaviMapTheme", "ShowCameraWithCluster"} <= hud
  filtered_groups, filtered_list, filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, "hyundai", fingerprint="KIA_EV4", angle_control=True, hda1_ccnc=True,
    show_external_hud=shown,
  )
  visible = {item["name"] for items in filtered_groups.values() for item in items}
  menu = {name for category in filtered_categories for group in category["groups"] for section in group["sections"]
          for name in section["items"]}
  menu_groups = {group["id"] for category in filtered_categories for group in category["groups"]}
  assert hud.isdisjoint(visible) != shown and hud.isdisjoint(menu) != shown
  assert ("DISP_HUD" in menu_groups) == shown and ("외부 HUD" in {g["group"] for g in filtered_list}) == shown
  assert (hud <= hidden_names) != shown
  # Vehicle cluster options and the device screen settings are not external HUD settings.
  assert {"ShowModelView", "ShowCustomBrightness", "HyundaiCanfdClusterDirectTx"} <= visible
  # The cached source catalogue keeps every definition, so saved values remain readable.
  assert hud == {item["name"] for item in groups["외부 HUD"]}


def test_external_hud_switch_is_on_unless_explicitly_off():
  from openpilot.common.external_hud import external_hud_enabled

  class Fake:
    def __init__(self, value):
      self.value = value

    def get(self, key):
      assert key == "ExternalHudEnabled"
      return self.value

  assert '{"ExternalHudEnabled", {PERSISTENT, BOOL, "1"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert all(external_hud_enabled(Fake(value)) for value in (True, None, b"1"))
  assert not any(external_hud_enabled(Fake(value)) for value in (False, b"0"))
  assert external_hud_enabled(object())  # an unreadable store keeps the HUD


def test_usb2can_switch_reads_params():
  class Typed:
    def __init__(self, value):
      self.value = value

    def get(self, key):
      assert key == "ShowUsb2canSettings"
      return self.value

  class Native(Typed):
    def get_bool(self, key):
      assert key == "ShowUsb2canSettings"
      return self.value

  class Broken:
    def get_bool(self, key):
      raise RuntimeError("unreadable")

  assert usb2can_settings_visible(Native(True))
  assert not usb2can_settings_visible(Native(False))
  assert usb2can_settings_visible(Typed(True)) and usb2can_settings_visible(Typed(b"1"))
  assert not usb2can_settings_visible(Typed(None)) and not usb2can_settings_visible(Typed(b"0"))
  assert not usb2can_settings_visible(Broken())


def test_vehicle_navi_can_control_exposes_route_filter_modes(settings, params):
  by_name = {p["name"]: p for p in params}
  control = by_name["VehicleNaviCanControl"]
  assert (control["min"], control["max"], control["default"]) == (0, 3, 0)
  assert control["control"] == "select"
  assert all(len(control["options"][locale]) == 4 for locale in ("ko", "en", "zh"))
  assert control["risk"] == "high"
  assert "calculated route" in control["edescr"]
  assert "VehicleSpeedCameraControlMode" in control["related"]

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  camera = next(group for group in speed["groups"] if group["id"] == "SPEED_CAMERA")
  assert "VehicleNaviCanControl" in camera["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviCanControl", {PERSISTENT, INT, "0"}}' in params_keys


def test_speed_bump_early_release_distance_is_exposed_in_centimeters(settings, params):
  by_name = {p["name"]: p for p in params}
  distance = by_name["AutoNaviSpeedBumpEndDistance"]
  assert (distance["min"], distance["max"], distance["default"], distance["unit"]) == (0, 5000, 200, 10)
  assert distance["display_unit"] == "distanceCm"
  assert distance["risk"] == "high"

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  bump = next(group for group in speed["groups"] if group["id"] == "SPEED_BUMP")
  assert "AutoNaviSpeedBumpEndDistance" in bump["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"AutoNaviSpeedBumpEndDistance", {PERSISTENT, INT, "200"}}' in params_keys


def test_vehicle_navi_school_zone_control_is_opt_in(settings, params):
  by_name = {p["name"]: p for p in params}
  control = by_name["VehicleNaviSchoolZoneControl"]
  assert (control["min"], control["max"], control["default"]) == (0, 1, 0)
  assert control["control"] == "toggle"
  assert control["risk"] == "high"
  assert "PV5 미지원" in control["descr"]
  assert "Not yet supported on the PV5" in control["edescr"]

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  camera = next(group for group in speed["groups"] if group["id"] == "SPEED_CAMERA")
  assert "VehicleNaviSchoolZoneControl" in camera["params"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"VehicleNaviSchoolZoneControl", {PERSISTENT, BOOL, "0"}}' in params_keys


def test_speedcam_decel_cancel_and_section_average_settings_are_opt_in(settings, params):
  by_name = {p["name"]: p for p in params}
  master, children = "VehicleNaviDecelCancel", ("VehicleNaviDecelCancelBox", "VehicleNaviDecelCancelMobileZone",
                                                 "VehicleNaviDecelCancelBump")
  defaults = {master: 0, "VehicleNaviSectionAvgControl": 0, **{name: 1 for name in children},
              "VehicleNaviDecelCancelUnknown": 0,  # experimental: kind unknown, opt-in
              "VehicleNaviDecelCancelEarlyWarning": 0}  # experimental: wider lead window, opt-in
  for name, default in defaults.items():
    control = by_name[name]
    assert (control["min"], control["max"], control["default"]) == (0, 1, default)
    assert control["control"] == "toggle"
    assert control["risk"] == "high"
  # Per-kind toggles live in the master's detail screen; only the master is opt-in.
  assert not by_name[master].get("detail_parent")
  assert all(by_name[name]["detail_parent"] == master and by_name[name]["group"] == by_name[master]["group"]
             for name in (*children, "VehicleNaviDecelCancelUnknown",
                          "VehicleNaviDecelCancelEarlyWarning"))

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  speed = next(group for group in driving["groups"] if group["id"] == "SPEED")
  camera = next(group for group in speed["groups"] if group["id"] == "SPEED_CAMERA")
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name, default in defaults.items():
    assert name in camera["params"]
    assert f'{{"{name}", {{PERSISTENT, BOOL, "{default}"}}}}' in params_keys
  for removed in ("VehicleNaviSkipBoxCamera", "VehicleNaviSkipMobileZone", "VehicleNaviSectionAvgMargin"):
    assert removed not in by_name
    assert removed not in params_keys


def test_vehicle_navi_curve_control_settings_present(settings):
  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  vnavi = next(group for group in driving["groups"] if group["id"] == "ATC_GENERAL")
  curve = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_CURVE")
  expected = [
    "VehicleNaviCurveControl",
    "VehicleNaviCurveMppControl",
    "VehicleNaviRampCurveControl",
    "VehicleNaviCurveSpeedFactor",
    "VehicleNaviCurveCtrlEnd",
    "VehicleNaviJunctionAssist",
  ]
  junction = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_JUNCTION")
  assert curve["params"] == expected[:-1]
  assert junction["params"] == expected[-1:]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for name in expected:
    # A clean textual merge can duplicate persistent keys when local and
    # upstream implementations add the same feature in different positions.
    assert params_keys.count('{"' + name + '",') == 1


@pytest.mark.parametrize("name", ["VehicleNaviRouteDrive", "VehicleNaviAllowWithoutLong"])
def test_vehicle_navi_route_drive_setting_defaults_off(settings, params, name):
  by_name = {p["name"]: p for p in params}
  atc = by_name[name]
  assert (atc["control"], atc["min"], atc["max"], atc["default"]) == ("toggle", 0, 1, 0)
  category = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  vnavi = next(group for group in category["groups"] if group["id"] == "ATC_GENERAL")
  tbt = next(group for group in vnavi["groups"] if group["id"] == "VNAVI_TBT")
  assert name in tbt["params"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"' + name + '", {PERSISTENT, BOOL, "0"}}' in params_keys
  assert params_keys.count('{"' + name + '",') == 1


def test_tpms_position_setting_matches_device_support(params):
  by_name = {p["name"]: p for p in params}
  show_tpms = by_name["ShowTpms"]
  assert (show_tpms["min"], show_tpms["max"], show_tpms["default"]) == (0, 3, 1)
  assert "C4(MICI)는 해당 없음" in show_tpms["descr"]
  assert "Not applicable to C4 (MICI)" in show_tpms["edescr"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ShowTpms", {PERSISTENT, INT, "1"}}' in params_keys


def test_external_hud_brightness_and_orientation_use_catalog_controls(settings, params):
  by_name = {p["name"]: p for p in params}
  brightness = by_name["ClusterHudBrightness"]
  assert (brightness["min"], brightness["max"], brightness["default"]) == (0, 100, 0)
  assert "live_update" not in brightness
  scale = by_name["ClusterHudVehicleBrightnessScale"]
  assert (scale["min"], scale["max"], scale["default"], scale["unit"], scale["display_unit"]) == (10, 200, 100, 1, "percent")
  assert '{"ClusterHudVehicleBrightnessScale", {PERSISTENT, INT, "100"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for key, default in (("ClusterHudAutoBrightnessMin", 1), ("ClusterHudAutoBrightnessMax", 100)):
    limit = by_name[key]
    assert (limit["min"], limit["max"], limit["default"], limit["unit"]) == (1, 100, default, 1)
    assert limit["display_unit"] == "percent"
    assert f'{{"{key}", {{PERSISTENT, INT, "{default}"}}}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")

  orientation = by_name["ClusterHudOrientation"]
  assert (orientation["min"], orientation["max"], orientation["default"]) == (0, 3, 0)
  assert orientation["control"] == "select"
  assert orientation["descr"].endswith("0: 0도\n1: 미지원\n2: 180도\n3: 미지원")
  assert orientation["options"]["en"] == [
    "0 degrees",
    "Unsupported",
    "180 degrees",
    "Unsupported",
  ]
  panel_layout = by_name["ClusterHudPanelLayout"]
  assert (panel_layout["min"], panel_layout["max"], panel_layout["default"]) == (0, 1, 0)
  assert panel_layout["control"] == "select"
  assert panel_layout["options"]["en"] == [
    "Driving left / info right",
    "Info left / driving right",
  ]
  assert panel_layout["options"]["zh"] == ["左侧驾驶 / 右侧信息", "左侧信息 / 右侧驾驶"]
  screen_mode = by_name["ClusterHudScreenMode"]
  assert (screen_mode["min"], screen_mode["max"], screen_mode["default"]) == (-1, 9, 0)
  assert all(len(values) == 11 for values in screen_mode["options"].values())
  assert screen_mode["descr"].startswith("-1: 3D 전체화면\n0: 기본(내비/주행 리포트)")
  assert screen_mode["edescr"].startswith("-1: 3D fullscreen\n0: Default (navigation/driving report)")
  assert screen_mode["cdescr"].startswith("-1: 3D全屏\n0: 默认(导航/驾驶报告)")

  display = next(category for category in settings["menu"] if category["id"] == "DISPLAY")
  hud = next(group for group in display["groups"] if group["id"] == "DISP_HUD")
  basic = next(group for group in hud["groups"] if group["id"] == "HUD_BASIC")
  screen = next(group for group in hud["groups"] if group["id"] == "HUD_SCREEN")
  assert basic["params"][:7] == [
    "ClusterHud",
    "ClusterHudBrightness",
    "ClusterHudBrightnessSource",
    "ClusterHudVehicleBrightnessScale",
    "ClusterHudAutoBrightnessMin",
    "ClusterHudAutoBrightnessMax",
    "ClusterHudOrientation",
  ]
  assert screen["params"] == [
    "ClusterHudEncoder",
    "ClusterHudScreenMode",
    "ClusterHudSurroundFps",
    "ClusterHudPanelLayout",
    "ClusterHudCameraViewMode",
    "ShowCameraWithCluster",
  ]
  camera_view = by_name["ClusterHudCameraViewMode"]
  assert (camera_view["min"], camera_view["max"], camera_view["default"]) == (0, 4, 0)
  assert camera_view["control"] == "select"
  assert camera_view["options"]["ko"][2:] == ["일반 카메라", "광각 카메라", "속도 자동"]
  assert camera_view["options"]["en"][2:] == ["Standard camera", "Wide camera", "Auto by speed"]
  assert camera_view["options"]["zh"][2:] == ["普通摄像头", "广角摄像头", "按车速切换"]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ClusterHudBrightness", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"ClusterHudOrientation", {PERSISTENT, INT, "0"}}' in params_keys
  assert '{"ClusterHudPanelLayout", {PERSISTENT, INT, "0"}}' in params_keys


def test_cluster_camera_preference_is_separate_from_brightness(settings, params):
  by_name = {p["name"]: p for p in params}
  camera = by_name["ShowCameraWithCluster"]
  assert (camera["min"], camera["max"], camera["default"], camera["unit"]) == (0, 1, 0, 1)
  assert camera["descr"] == "0: 카메라 미표시(기본)\n1: 카메라 영상 표시"
  assert camera["edescr"] == "0: Hide camera (default)\n1: Show camera video"
  assert camera["cdescr"] == "0: 不显示摄像头（默认）\n1: 显示摄像头画面"

  display = next(category for category in settings["menu"] if category["id"] == "DISPLAY")
  brightness = next(group for group in display["groups"] if group["id"] == "DISP_BRIGHT")
  assert brightness["params"] == [
    "ShowCustomBrightness",
    "ShowModelView",
    "RealityView",
  ]

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"ShowCameraWithCluster", {PERSISTENT, INT, "0"}}' in params_keys


def test_ssikssik_radar_is_fixed_without_mode_or_sensitivity(settings, params):
  by_name = {p["name"]: p for p in params}
  for removed_name in (
    "RadarLeadModelMode",
    "RadarDPathMode",
    "RadarMotionMode",
    "SsikssikRadarMode",
    "SsikssikRadarCutInSensitivity",
  ):
    assert removed_name not in by_name
  vehicle = next(category for category in settings["menu"] if category["id"] == "VEHICLE")
  radar = next(group for group in vehicle["groups"] if group["id"] == "VEH_RADAR")
  assert radar["params"] == [
    "EnableRadarTracks",
    "RadarTrackFlip",
    "EnableCornerRadar",
    "RadarCutInLoadShed",
  ]


def test_parameter_names_are_unique(params):
  names = [p["name"] for p in params]
  assert len(names) == len(set(names))


def test_every_declared_display_unit_is_one_the_ui_knows(params):
  declared = {p["name"]: p["display_unit"] for p in params if "display_unit" in p}
  assert declared, "the migration should have left declarations behind"
  unknown = {name: unit for name, unit in declared.items() if unit not in KNOWN_DISPLAY_UNITS}
  assert unknown == {}


def test_fixed_point_units_use_integer_storage(params):
  for item in params:
    if 'display_decimals' in item:
      assert item['display_decimals'] in (0, 1, 2, 3)
      assert all(isinstance(item[key], int) for key in ('min', 'max', 'unit', 'default'))
      assert not item.get('options')


def test_every_declared_control_is_one_the_ui_knows(params):
  declared = {p["name"]: p["control"] for p in params if "control" in p}
  assert declared
  unknown = {name: kind for name, kind in declared.items() if kind not in KNOWN_CONTROL_KINDS}
  assert unknown == {}


# "raw" is the absence of a unit, so declaring it only adds noise.
def test_no_parameter_declares_the_empty_unit(params):
  assert [p["name"] for p in params if p.get("display_unit") == "raw"] == []


def test_a_percent_parameter_still_carries_its_unit(params):
  by_name = {p["name"]: p for p in params}
  # The parameter behind the cruise-speed incident; its unit must survive.
  assert by_name["ApplyModelSpeed"]["display_unit"] == "percent"
  assert by_name["TFollowDecelBoost"]["display_unit"] == "percent"


def test_steer_ratio_rate_has_safe_catalog_and_registry_defaults(params):
  by_name = {p["name"]: p for p in params}
  steer_ratio_rate = by_name["SteerRatioRate"]
  assert (steer_ratio_rate["min"], steer_ratio_rate["max"], steer_ratio_rate["default"]) == (30, 200, 100)
  assert steer_ratio_rate["display_unit"] == "percent"

  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"SteerRatioRate", {PERSISTENT, INT, "100"}}' in params_keys


def test_control_overrides_land_on_parameters_that_need_them(params):
  by_name = {p["name"]: p for p in params}
  # The language selector must stay a list regardless of range inference.
  assert by_name["SoundLanguageSetting"]["control"] == "select"


def test_declared_options_cover_every_value_in_range(params):
  """Labels are indexed from `min`, so a short list silently blanks a choice."""
  declared = {p["name"]: p for p in params if "options" in p}
  assert declared

  for name, p in declared.items():
    span = p["max"] - p["min"] + 1
    for language, labels in p["options"].items():
      assert language in {"ko", "en", "zh"}, f"{name}: unexpected language {language}"
      assert isinstance(labels, list), f"{name}.{language} must be a list"
      assert len(labels) == span, f"{name}.{language} has {len(labels)} labels for {span} values"
      assert all(isinstance(label, str) and label for label in labels), f"{name}.{language} has an empty label"


def test_option_labels_exist_in_every_supported_language(params):
  for p in (p for p in params if "options" in p):
    assert set(p["options"]) == {"ko", "en", "zh"}, p["name"]


def test_every_declared_risk_is_one_the_ui_knows(params):
  declared = {p["name"]: p["risk"] for p in params if "risk" in p}
  unknown = {name: level for name, level in declared.items() if level not in KNOWN_RISK_LEVELS}
  assert unknown == {}


def test_the_incident_parameter_is_flagged_risky(params):
  # ApplyModelSpeed at -1 pins cruise to 5 km/h — the parameter this whole
  # effort started from. It stays marked so its warning badge shows.
  by_name = {p["name"]: p for p in params}
  assert by_name["ApplyModelSpeed"].get("risk") == "high"


def test_declared_numeric_bounds_stay_intact(params):
  """The migration rewrote the whole file, so the values it did not touch
  have to be exactly what they were."""
  by_name = {p["name"]: p for p in params}
  assert (by_name["ApplyModelSpeed"]["min"], by_name["ApplyModelSpeed"]["max"]) == (-120, 120)
  assert by_name["ApplyModelSpeed"]["default"] == 0
  assert by_name["TFollowDecelBoost"]["unit"] == 10


def test_live_geometry_has_zero_default_and_no_enable_switch(settings, params):
  from openpilot.selfdrive.ssikssik.server.services.params import clamp_numeric
  by_name = {p['name']: p for p in params}
  assert 'CenterToFrontRatioEnabled' not in by_name
  ratio = by_name['CenterToFrontRatio']
  assert (ratio['min'], ratio['nonzero_min'], ratio['max'], ratio['default'], ratio['unit']) == (0, 31, 69, 0, 1)
  assert ratio['display_unit'] == 'percent'
  assert not ratio.get('detail_parent') and not ratio.get('hidden_brands')
  assert ratio['risk'] == 'high'
  keys = PARAMS_KEYS_PATH.read_text(encoding='utf-8')
  assert '{"CenterToFrontRatio", {PERSISTENT, INT, "0"}}' in keys
  assert '{"CenterToFrontRatioEnabled", {PERSISTENT, BOOL}}' in keys  # Migration only, no recreated default.
  categories = build_menu_categories(settings, by_name)
  driving = next(category for category in categories if category['id'] == 'DRIVING')
  section = next(section for group in driving['groups'] for section in group['sections'] if ratio['name'] in section['items'])
  assert section['id'] == 'STEER_FEEL'
  for raw, expected in ((0, 0), (1, 31), (30, 31), (40, 40), (60, 60), (99, 69)):
    assert clamp_numeric(raw, ratio) == expected
  assert clamp_numeric(1, by_name['SteerActuatorDelay']) == 1
  assert '재시작 없이' in ratio['descr']
  assert 'without restarting' in ratio['edescr']
  assert set(ratio['zero_label']) == {'ko', 'en', 'zh'}


def test_declared_nonzero_min_and_zero_labels_are_well_formed(params):
  for item in params:
    if 'nonzero_min' in item:
      assert item['min'] == item['default'] == 0
      assert 0 < item['nonzero_min'] <= item['max']
      assert set(item['zero_label']) == {'ko', 'en', 'zh'}


@pytest.mark.parametrize("hda1, shown", [(True, True), (False, False)])
def test_visible_hda1_shows_only_on_hda1_ccnc(settings, hda1, shown):
  # CcncLaneTypeDetection carries visible_hda1: listed only when vehicle.hda1_ccnc is True (hidden while unknown)
  groups, by_name, groups_list = group_index(settings)
  categories = build_menu_categories(settings, by_name)
  filtered_groups, _groups_list, filtered_categories, hidden_names = filter_settings_catalog_for_brand(
    groups, groups_list, categories, "hyundai", hda1_ccnc=hda1,
  )
  visible = {item["name"] for items in filtered_groups.values() for item in items}
  menu = {name for category in filtered_categories for group in category["groups"] for section in group["sections"]
          for name in section["items"]}
  assert ("CcncLaneTypeDetection" in visible) == shown and ("CcncLaneTypeDetection" in menu) == shown
  assert ("CcncLaneTypeDetection" in hidden_names) != shown


def test_current_hda1_ccnc_reads_car_params():
  from openpilot.cereal import car
  from opendbc.car.hyundai.values import HyundaiFlags

  def params_for(brand, flags):
    cp = car.CarParams.new_message(brand=brand, flags=int(flags))
    return type("P", (), {"get": lambda self, key: cp.to_bytes() if key == "CarParamsPersistent" else None})()

  def current_hda1_ccnc(params):
    return current_vehicle_settings_context(params).hda1_ccnc

  hda1 = HyundaiFlags.CANFD | HyundaiFlags.CAMERA_SCC
  assert current_hda1_ccnc(params_for("hyundai", hda1))
  assert not current_hda1_ccnc(params_for("hyundai", hda1 | HyundaiFlags.CANFD_HDA2))  # I5 PE / IONIQ 9 (CanfdHDA2=1)
  assert not current_hda1_ccnc(params_for("hyundai", HyundaiFlags.CANFD))  # radar SCC, no CCNC
  assert not current_hda1_ccnc(params_for("toyota", hda1))
  assert not current_hda1_ccnc(type("P", (), {"get": lambda self, key: None})())  # unknown car


def test_ej_lead2_assist_web_defaults_match_new_device_params(settings, params):
  by_name = {p["name"]: p for p in params}
  entry = by_name["Lead2PreDecelEnable"]
  assert (entry["min"], entry["max"], entry["default"], entry["unit"]) == (0, 1, 0, 1)
  assert entry["control"] == "toggle"
  assert entry["risk"] == "high"
  assert all(entry[key].strip() for key in ("title", "etitle", "ctitle", "descr", "edescr", "cdescr"))
  assert '{"Lead2PreDecelEnable", {PERSISTENT, BOOL, "0"}}' in PARAMS_KEYS_PATH.read_text(encoding="utf-8")

  driving = next(category for category in settings["menu"] if category["id"] == "DRIVING")
  cruise = next(item for item in driving["groups"] if item["id"] == "CRUISE")
  gap = next(group for group in cruise["groups"] if group["id"] == "CRUISE_GAP")
  assert "Lead2PreDecelEnable" in gap["params"]


def test_pre_lane_web_distances_are_persistent_integers(params):
  from types import SimpleNamespace
  from openpilot.selfdrive.ssikssik.server.services.params import clamp_numeric, put_typed

  by_key = {item["name"]: item for item in params}
  saved = {}
  store = SimpleNamespace(put_int=saved.__setitem__)
  for suffix, limit, default, step in (("PreLaneChangeDistance", 3500, 2000, 100),
                                        ("CityPreLaneChangeDistance", 1000, 500, 50)):
    key = "Atc" + suffix
    item = by_key[key]
    assert (item["min"], item["max"], item["default"], item["unit"]) == (0, limit, default, step)
    assert (item["control"], item["display_unit"]) == ("slider", "distanceM")
    assert f'{{"{key}", {{PERSISTENT, INT, "{default}"}}}}' in PARAMS_KEYS_PATH.read_text()
    for value in (-1, 0, step, default, limit, limit + 1):
      put_typed(store, key, clamp_numeric(value, item), item)
      assert saved[key] == min(limit, max(0, value))


def test_carrot_cruise_mode(params):
  assert all(p['name'] != 'CarrotParallaxV4' for p in params)
  item = next(p for p in params if p['name'] == 'SsikssikCruiseMode')
  assert (item['min'], item['default'], item['max'], item['unit']) == (0, 0, 3, 1)
  assert item['related'] == ['LfaButtonMode', 'ParallaxLaneAssist', 'SsikssikCruiseDecel', 'SsikssikCruiseAtcDecel']
  assist = next(p for p in params if p['name'] == 'ParallaxLaneAssist')
  assert (assist['min'], assist['default'], assist['max'], assist['control']) == (0, 1, 1, 'toggle')
  assert assist['related'] == ['SsikssikCruiseMode']
  assert '{"ParallaxLaneAssist", {PERSISTENT, BOOL, "1"}}' in PARAMS_KEYS_PATH.read_text(encoding='utf-8')
  assert 'PX 레디' in item['descr'] and '부팅 시 꺼짐' in item['descr']
  assert 'PX READY' in item['edescr'] and 'PX READY' in item['cdescr']
  for key in ('descr', 'edescr', 'cdescr'):
    assert [line[:2] for line in item[key].splitlines()[1:5]] == ['0:', '1:', '2:', '3:']
    assert 'Jetson' in item[key] and 'Parallax' in item[key]


def test_auto_overtake_menu_requires_oem_bsm(monkeypatch, settings_feature):
  from openpilot.cereal import car

  feature = settings_feature
  _, _, by_name, _ = feature.get_settings_cached()
  keys = {name for name in by_name if name.startswith("AutoOvertake")}
  assert len(keys) == 8
  monkeypatch.setattr(feature, "read_setting_favorites", lambda: {"favorites": sorted(keys)})
  monkeypatch.setattr(feature, "current_device_type", lambda: "mici")
  params = {}
  monkeypatch.setattr(feature, "current_vehicle_settings_context", lambda: current_vehicle_settings_context(params))
  for brand, enabled, rear, shown in (
    ("toyota", False, False, False), ("toyota", True, False, True),
    ("hyundai", True, False, False), ("hyundai", True, True, True),
    ("hyundai", False, True, False), ("", False, False, False),
  ):
    cp = car.CarParams.new_message(brand=brand, carFingerprint="KIA_EV4" if brand == "hyundai" else "TOYOTA_PRIUS",
                                  enableBsm=enabled, flags=1 << 13 if brand == "hyundai" else 0, extFlags=1 << 25 if rear else 0)
    params["CarParamsPersistent"] = cp.to_bytes() if brand else b"invalid"
    snapshot = feature._settings_snapshot_payload()
    catalog = snapshot["settings"]
    names = {item["name"] for items in catalog["items_by_group"].values() for item in items}
    menu_names = {k for cat in catalog["categories"] for group in cat["groups"] for section in group["sections"] for k in section["items"]}
    expected = keys if shown else set()
    assert keys & names == keys & menu_names == keys & snapshot["values"].keys() == set(snapshot["favorites"]) == expected
    assert "LaneChangeNeedTorque" in names


def test_shudder_setting_follows_damping_profile_without_mutating_catalog(monkeypatch):
  from opendbc.car import drive_profiles
  from openpilot.selfdrive.ssikssik.server.services.settings import read_settings_file

  groups, by_name, group_list = group_index(read_settings_file(str(SETTINGS_PATH)))
  name = "EV4ShudderDamping"

  def visible(brand, fingerprint):
    catalog, *_ = filter_settings_catalog_for_brand(groups, group_list, None, brand, fingerprint=fingerprint, angle_control=True)
    return {item["name"]: item for items in catalog.values() for item in items}.get(name)

  assert visible("hyundai", "KIA_EV4") == by_name[name]
  monkeypatch.setitem(drive_profiles._PROFILES, "TEST_CAR", drive_profiles.DriveProfile(narrow_curve=True))
  assert visible("hyundai", "TEST_CAR") is None
  monkeypatch.setitem(drive_profiles._PROFILES, "TEST_CAR", drive_profiles.DriveProfile(hyundai_angle_damping=True))
  assert visible("hyundai", "TEST_CAR") == by_name[name]
  assert visible("toyota", "TEST_CAR") is None
  assert visible("hyundai", "KIA_EV4") == by_name[name]
