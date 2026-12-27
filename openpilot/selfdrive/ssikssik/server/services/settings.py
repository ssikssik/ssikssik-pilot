import json
import os
from copy import deepcopy
from dataclasses import dataclass
from typing import Any, Dict, List, Tuple

from ..config import DEFAULT_SETTINGS_PATH


# mtime-based cache for ssikssik_settings.json
# - "path" is mutated by ssikssik_server.py at startup if --settings is passed
# - "mtime" tracks the last loaded file mtime so reload happens only on change
settings_cache: dict = {
  "path": DEFAULT_SETTINGS_PATH,
  "mtime": 0,
  "data": None,        # full json
  "groups": None,      # {group: [param,...]}
  "by_name": None,     # {name: param}
  "groups_list": None, # [{group, egroup, count}, ...]
  "categories": None,  # 대>중>소 트리 ([{id,ko,en,zh,groups:[...]}]) or None when no "menu"
}


def _param_text(value) -> str:
  if isinstance(value, bytes):
    return value.decode("utf-8", errors="ignore").strip()
  return str(value or "").strip()


@dataclass(frozen=True)
class VehicleSettingsContext:
  brand: str = ""
  ray_pedal_control: bool = False
  hda1_ccnc: bool = False
  fingerprint: str = ""
  torque_available: bool | None = None
  angle_control: bool = False
  hidden_settings: frozenset[str] = frozenset()
  oem_rear_bsm: bool = False


def _unavailable_vehicle_settings(cp, brand: str, fingerprint: str, angle_control: bool) -> frozenset[str]:
  from opendbc.car.hyundai.values import CAR, DASHED_LANE_CARS, PEDAL_INTERCEPTOR_PARAMS, HyundaiFlags, HyundaiSafetyFlags

  if not fingerprint:
    return frozenset()
  if brand != "hyundai":
    # Other brands can set a minimum steering speed dynamically in their interface.
    return frozenset({"IsLdwsCar", "MaxAngleFrames", "CommaPedalEnabled", "Ioniq9ClusterTest", "PalisadeBlinkerTest",
                      "CanfdReverseBvmSide"})

  model = CAR.__members__.get(fingerprint)
  if model is None:
    return frozenset()
  flags = model.config.flags | int(cp.flags)
  canfd = bool(flags & HyundaiFlags.CANFD)
  hidden = set()
  # The override itself zeroes cp.minSteerSpeed. Keep the switch available to undo it.
  if model.config.specs.minSteerSpeed == 0 and cp.minSteerSpeed == 0:
    hidden.add("DisableMinSteerSpeed")
  if canfd:
    hidden.add("IsLdwsCar")
  else:
    hidden.add("CanfdReverseBvmSide")
  if angle_control:
    hidden.add("MaxAngleFrames")
  # A supported adapter must be selectable before the pedal is enabled.
  pedal_incompatible = HyundaiFlags.CANFD | HyundaiFlags.LEGACY | HyundaiFlags.CAMERA_SCC
  if model not in PEDAL_INTERCEPTOR_PARAMS or not flags & HyundaiFlags.CC_ONLY_CAR or flags & pedal_incompatible:
    hidden.add("CommaPedalEnabled")
  ccnc_output = canfd and bool(flags & HyundaiFlags.CAMERA_SCC) and cp.openpilotLongitudinalControl
  if not ccnc_output or model in DASHED_LANE_CARS:
    hidden.add("Ioniq9ClusterTest")
  if canfd or not cp.safetyConfigs or not cp.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.PALISADE_CGW_TEST:
    hidden.add("PalisadeBlinkerTest")
  return frozenset(hidden)


def current_vehicle_settings_context(params=None) -> VehicleSettingsContext:
  """Use one CarParams snapshot for every vehicle-dependent menu decision."""
  if params is None:
    from .params import HAS_PARAMS, Params
    if not HAS_PARAMS or Params is None:
      return VehicleSettingsContext()
    params = Params()

  try:
    cp_bytes = params.get("CarParamsPersistent")
    if cp_bytes:
      from openpilot.cereal import car
      from openpilot.common.oem_bsd import has_oem_rear_bsm
      from opendbc.car.hyundai.values import is_hda1_ccnc, is_ray_pedal_control
      with car.CarParams.from_bytes(cp_bytes) as cp:
        brand = _param_text(cp.brand).lower()
        if brand and brand != "mock" and not cp.notCar:
          fingerprint = _param_text(cp.carFingerprint)
          angle_control = cp.steerControlType == car.CarParams.SteerControlType.angle
          torque_available = None
          if fingerprint:
            # Match controlsd. Volt and CT6 can select torque on the next start even while running PID.
            switchable = brand == "gm" and fingerprint in ("CHEVROLET_VOLT", "CADILLAC_CT6_ACC")
            torque_available = (cp.steerControlType == car.CarParams.SteerControlType.torque and
                                (cp.lateralTuning.which() == "torque" or switchable))
          return VehicleSettingsContext(brand, is_ray_pedal_control(cp), is_hda1_ccnc(cp), fingerprint, torque_available,
                                        angle_control=angle_control, oem_rear_bsm=has_oem_rear_bsm(cp),
                                        hidden_settings=_unavailable_vehicle_settings(cp, brand, fingerprint, angle_control))
  except Exception:
    pass

  # CarName is available after fingerprinting and keeps the settings UI safe
  # if a damaged or older CarParamsPersistent value cannot be decoded.
  try:
    car_name = _param_text(params.get("CarName")).upper()
  except Exception:
    car_name = ""
  if car_name.startswith(("HYUNDAI", "KIA", "GENESIS")):
    return VehicleSettingsContext(brand="hyundai")
  return VehicleSettingsContext()


def usb2can_settings_visible(params=None) -> bool:
  """Developer ShowUsb2canSettings switch; hidden unless it is readably on."""
  if params is None:
    from .params import HAS_PARAMS, Params
    if not HAS_PARAMS or Params is None:
      return False
    params = Params()
  try:
    if hasattr(params, "get_bool"):
      return bool(params.get_bool("ShowUsb2canSettings"))
    value = params.get("ShowUsb2canSettings")
    return value is True or _param_text(value) == "1"
  except Exception:
    return False


def current_vehicle_brand(params=None) -> str:
  return current_vehicle_settings_context(params).brand


def read_settings_file(path: str) -> Dict[str, Any]:
  with open(path, "r", encoding="utf-8") as f:
    data = json.load(f)

  # Older or device-local catalogs may still declare 5% as the minimum.
  # Use the same corrected bounds for the UI and parameter writes.
  for setting in data.get("params", []):
    if setting.get("name") == "TFollowPreset":
      from openpilot.selfdrive.ssikssik.t_follow import GAP_PRESETS_CS
      setting["gap_times_cs"] = GAP_PRESETS_CS
    if setting.get("name") in ("SoundVolumeAdjust", "SoundVolumeAdjustEngage") and setting.get("min") == 5:
      setting["min"] = 0
  return data


def group_index(settings: Dict[str, Any]) -> Tuple[Dict[str, list], Dict[str, Dict[str, Any]], List[Dict[str, Any]]]:
  groups: Dict[str, list] = {}
  by_name: Dict[str, Dict[str, Any]] = {}
  groups_list: List[Dict[str, Any]] = []

  params = settings.get("params", [])
  for p in params:
    g = p.get("group", "기타")
    if g == "기타":
        if "egroup" not in p: p["egroup"] = "Other"
        if "cgroup" not in p: p["cgroup"] = "其他"

    groups.setdefault(g, []).append(p)
    n = p.get("name")
    if n:
      by_name[n] = p

  # group list with egroup/cgroup guess
  for g, items in groups.items():
    egroup = None
    cgroup = None
    for it in items:
      if not egroup and it.get("egroup"):
        egroup = it.get("egroup")
      if not cgroup and it.get("cgroup"):
        cgroup = it.get("cgroup")
      if egroup and cgroup:
        break
    groups_list.append({
      "group": g,
      "egroup": egroup,
      "cgroup": cgroup,
      "count": sum(1 for item in items if not item.get("detail_parent") and not item.get("search_only")),
    })

  return groups, by_name, groups_list


def _label(node: Dict[str, Any]) -> Dict[str, Any]:
  return {"ko": node.get("ko"), "en": node.get("en"), "zh": node.get("zh")}


def build_menu_categories(data: Dict[str, Any], by_name: Dict[str, Dict[str, Any]]) -> List[Dict[str, Any]] | None:
  """Build the 대>중>소 tree from the optional top-level "menu" block.

  Returns None when no "menu" is present so the frontend falls back to the
  flat group_index view. Leaf "items" carry param *names* only; the frontend
  resolves definitions from items_by_group to avoid duplicating param data.

  Shape:
    [ {id, ko, en, zh,
       groups: [ {id, ko, en, zh, count,
                  sections: [ {id, ko, en, zh, items:[name,...]} ]} ]} ]

  A 중-group whose menu node holds params directly (no nested "groups") is
  normalized to a single label-less section.
  """
  menu = data.get("menu")
  if not menu:
    return None

  def join_labels(nodes: List[Dict[str, Any]], key: str) -> str | None:
    parts = [str(n.get(key) or "").strip() for n in nodes]
    parts = [p for p in parts if p]
    return " · ".join(parts) if parts else None

  def sections_from(nodes: List[Dict[str, Any]], parents: List[Dict[str, Any]] | None = None) -> List[Dict[str, Any]]:
    sections: List[Dict[str, Any]] = []
    parents = parents or []
    for node in nodes:
      path = parents + [node]
      children = node.get("groups") or []
      if children:
        sections.extend(sections_from(children, path))
        continue
      items = [n for n in node.get("params", []) if n in by_name]
      if not items:
        continue
      sections.append({
        "id": "__".join(str(n.get("id") or "") for n in path if n.get("id")),
        "ko": join_labels(path, "ko"),
        "en": join_labels(path, "en"),
        "zh": join_labels(path, "zh"),
        "items": items,
      })
    return sections

  cats: List[Dict[str, Any]] = []
  for cat in menu:
    groups_out: List[Dict[str, Any]] = []
    for grp in cat.get("groups", []):
      if "groups" in grp:
        sections = sections_from(grp["groups"])
      else:
        # params directly under the 중-group → single label-less section
        sections = [{"id": grp.get("id"), "ko": None, "en": None, "zh": None,
                     "items": [n for n in grp.get("params", []) if n in by_name]}]
      count = sum(
        1
        for section in sections
        for name in section["items"]
        if not by_name[name].get("detail_parent") and not by_name[name].get("search_only")
      )
      groups_out.append({**_label(grp), "id": grp.get("id"), "count": count, "sections": sections})
    cats.append({**_label(cat), "id": cat.get("id"), "groups": groups_out})
  return cats


def _ev4_setting(item: dict) -> dict:
  """Show effective EV4 limits without mutating shared metadata or saved preferences."""
  name = item.get("name")
  if name == "TFollowDecelBoost":
    return dict(item,
                descr="EV4는 최소 20%를 적용합니다. 더 큰 값은 유지합니다. 감속 강도에 따른 여유를 한 번만 더하고 감속이 약해지면 서서히 줄입니다.",
                edescr="EV4 uses at least 20%, retaining higher settings. Braking margin is added once and released gradually.",
                cdescr="EV4 至少应用 20%，包括设置为 0% 时。更高的设置保持不变。减速余量只增加一次，随后逐渐释放。")
  if name == "AutoOvertakeMaxDropPct":
    return dict(item,
                descr="설정 속도보다 이 비율 이상 느리면 자동 추월을 보류합니다. EV4는 0%나 40% 초과 시 40%를 적용합니다. 복귀는 그대로입니다.",
                edescr="Block new passes at this speed drop below cruise. EV4 uses 40% for 0% or values above 40%. Returns are unaffected.",
                cdescr="当前车速比设定速度降低达到此比例时不开始自动超车。EV4 在设为 0% 或超过 40% 时使用 40%。不影响返回原车道。")
  return item


def filter_settings_catalog_for_brand(
  groups: Dict[str, list],
  groups_list: List[Dict[str, Any]],
  categories: List[Dict[str, Any]] | None,
  brand: str,
  *,
  ray_pedal_control: bool = False,
  hda1_ccnc: bool = False,
  device_type: str = "",
  fingerprint: str = "",
  torque_available: bool | None = None,
  angle_control: bool = False,
  hidden_settings: frozenset[str] = frozenset(),
  show_usb2can: bool = True,
  show_auto_overtake: bool = True,
  show_external_hud: bool = True,
) -> tuple[Dict[str, list], List[Dict[str, Any]], List[Dict[str, Any]] | None, set[str]]:
  """Return a catalog view with brand- and device-restricted settings removed.

  The process cache remains brand-neutral because the same server helpers are
  also used by tests and tools. Filtering copies only the response structures
  that need changes and never mutates the cached source catalog.
  """
  normalized_brand = str(brand or "").strip().lower()
  hidden_names = {
    str(item.get("name"))
    for items in groups.values()
    for item in items
    if normalized_brand and normalized_brand in {
      str(hidden_brand).strip().lower()
      for hidden_brand in item.get("hidden_brands", [])
    }
  }
  if normalized_brand == "hyundai" and ray_pedal_control:
    hidden_names.difference_update(("LongTuningKpV", "LongTuningKiV", "LongTuningKf"))
  hidden_names.update(hidden_settings)
  # visible_hda1 (joongyu01): an HDA1 CCNC-only setting shows only on such a car (VehicleSettingsContext.hda1_ccnc), hidden while unknown
  if not hda1_ccnc:
    hidden_names.update(str(item.get("name")) for items in groups.values() for item in items if item.get("visible_hda1"))
  if device_type:
    hidden_names.update(item["name"] for items in groups.values() for item in items
                        if device_type in item.get("hidden_devices", ()))
  if not show_auto_overtake:
    hidden_names.update(item["name"] for items in groups.values() for item in items if item["name"].startswith("AutoOvertake"))
  # usb2can_only: external-device indicator settings, listed only with the developer ShowUsb2canSettings switch
  if not show_usb2can:
    hidden_names.update(item["name"] for items in groups.values() for item in items if item.get("usb2can_only"))
  # The Device tab ExternalHudEnabled switch hides the whole external HUD menu.
  if not show_external_hud:
    hidden_names.update(item["name"] for item in groups.get("외부 HUD", []))
  # A brand fallback alone cannot establish the vehicle's steering capabilities.
  if fingerprint and normalized_brand:
    if normalized_brand != "tesla":
      hidden_names.update(item["name"] for items in groups.values() for item in items if item["name"].startswith("Tesla"))
    if normalized_brand != "hyundai" or fingerprint != "KIA_EV4":
      hidden_names.update(("EV4ShudderDamping", "EV4TurnGuide"))
    if angle_control:
      # The full group includes NNFF and steering limits as well as the torque coefficients.
      hidden_names.update(item["name"] for item in groups.get("조향토크", []))
    elif torque_available is False:
      hidden_names.update(item["name"] for items in groups.values() for item in items if item["name"].startswith("LateralTorque"))
  if normalized_brand == "hyundai" and fingerprint == "KIA_EV4":
    groups = {group: [_ev4_setting(item) for item in items] for group, items in groups.items()}
  if not hidden_names:
    return dict(groups), list(groups_list), categories, set()

  filtered_groups = {
    group: [item for item in items if item.get("name") not in hidden_names]
    for group, items in groups.items()
  }
  for group in ("조향토크", "외부 HUD"):
    if not filtered_groups.get(group):
      filtered_groups.pop(group, None)
  detail_names = {
    str(item.get("name"))
    for items in filtered_groups.values()
    for item in items
    if item.get("detail_parent")
  }
  search_only_names = {
    str(item.get("name"))
    for items in filtered_groups.values()
    for item in items
    if item.get("search_only")
  }
  filtered_groups_list = [
    {
      **group,
      "count": sum(
        1 for item in filtered_groups.get(group.get("group"), [])
        if not item.get("detail_parent") and not item.get("search_only")
      ),
    }
    for group in groups_list if group.get("group") in filtered_groups
  ]

  filtered_categories = deepcopy(categories) if categories is not None else None
  if filtered_categories is not None:
    for category in filtered_categories:
      visible_groups = []
      for group in category.get("groups", []):
        visible_sections = []
        for section in group.get("sections", []):
          section["items"] = [name for name in section.get("items", []) if name not in hidden_names]
          if section["items"]:
            visible_sections.append(section)
        group["sections"] = visible_sections
        group["count"] = sum(
          1
          for section in visible_sections
          for name in section["items"]
          if name not in detail_names and name not in search_only_names
        )
        if group["count"]:
          visible_groups.append(group)
      category["groups"] = visible_groups

  return filtered_groups, filtered_groups_list, filtered_categories, hidden_names


def get_settings_cached() -> Tuple[Dict[str, Any], Dict[str, list], Dict[str, Dict[str, Any]], List[Dict[str, Any]]]:
  path = settings_cache["path"]
  st = os.stat(path)
  mtime = int(st.st_mtime)
  if settings_cache["data"] is None or settings_cache["mtime"] != mtime:
    data = read_settings_file(path)
    groups, by_name, groups_list = group_index(data)
    settings_cache.update({
      "mtime": mtime,
      "data": data,
      "groups": groups,
      "by_name": by_name,
      "groups_list": groups_list,
      "categories": build_menu_categories(data, by_name),
    })
  return (
    settings_cache["data"],
    settings_cache["groups"],
    settings_cache["by_name"],
    settings_cache["groups_list"],
  )
