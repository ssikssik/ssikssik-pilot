"""Cross-check the native service catalog without importing hardware, Params or starting any process."""
import ast
import json
from itertools import product
import os
import subprocess
import sys
import tempfile
from enum import IntFlag
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch  # noqa: TID251 - standalone ARM64 probe uses stdlib mocks without a test runner

ROOT = Path(__file__).resolve().parents[2]


def definitions(path, names, **bindings):
  """Extract only pure source definitions so hardware imports never run on the host."""
  tree = ast.parse((ROOT / path).read_text())
  tree.body = [node for node in tree.body if getattr(node, "name", None) in names or
               isinstance(node, ast.Assign) and any(getattr(t, "id", None) in names for t in node.targets)]
  exec(compile(tree, path, "exec"), bindings)
  return SimpleNamespace(**{name: bindings[name] for name in names})


HYUNDAI = definitions("opendbc_repo/opendbc/car/hyundai/values.py", {"HyundaiFlags", "is_hda1_ccnc"}, IntFlag=IntFlag)
MODEM = definitions("openpilot/common/modem.py", {"uses_qmi_modem"})
LANE = definitions("openpilot/selfdrive/ssikssik/lane_type/marking.py", {"RATES"})
SIGNAL = definitions("openpilot/selfdrive/ssikssik/signal_mode.py", {"read_mode"}, PARAM="SignalAssistMode")


class Process:
  def __init__(self, name, module, predicate, enabled=True, sigkill=False, restart_if_crash=False, spawn=False):
    self.name, self.enabled, self.restart, self.predicate = name, enabled, restart_if_crash, predicate
    self.proc = None


class Native(Process):
  def __init__(self, name, cwd, argv, predicate, enabled=True, sigkill=False):
    super().__init__(name, cwd, predicate, enabled, sigkill)


def python_plan(case):
  # Load the actual list, classes and predicate functions, including the BT2
  # timer. Replace process constructors and external inputs, never the list.
  path = ROOT / "openpilot/system/manager/process_config.py"
  tree = ast.parse(path.read_text())
  tree.body = tree.body[next(i for i, node in enumerate(tree.body) if isinstance(node, ast.FunctionDef)):]
  device = case["device"]
  pc = device in ("linux", "darwin")
  frame = case["frames"][0]
  params = SimpleNamespace(get_bool=lambda k: values.get(k, 0) == 1, get_int=lambda k: values.get(k, 0),
                           put_bool=lambda k, v: values.update({k: int(v)}))
  api = SimpleNamespace(should_run=lambda *args: True)
  jet = definitions("openpilot/jetlink_adapter.py", {"OWNER", "USB_KEY", "should_run"},
                    hooks=lambda: api if frame["jetlink"] else None)
  config = {"PC": pc, "TICI": not pc, "WEBCAM": case["webcam"], "BODYTELEOP_AVAILABLE": case["bodyteleop"],
            "SSIKSSIK_WEB_EXTERNAL": case["external"], "HARDWARE": SimpleNamespace(get_device_type=lambda: device),
            "uses_qmi_modem": MODEM.uses_qmi_modem,
            "sys": sys, "platform": SimpleNamespace(system=lambda: "Darwin" if device == "darwin" else "Linux"),
            "time": SimpleNamespace(monotonic=lambda: frame["now"] / 1000),
            "os": SimpleNamespace(path=SimpleNamespace(exists=lambda path: {
              "/dev/ttyHS0": frame["tty"], "/persist/comma/use-quectel-gps": frame["quectel"]}[path],
              isfile=lambda path: path == "/usr/lib/systemd/system/modem.service" and case.get("os_modem", False))),
            "bt2_status": lambda: "waiting" if frame["waiting"] else None, "comma_connect_enabled": lambda: case["connect"],
            "car": SimpleNamespace(CarParams=object), "Params": object, "jetlink_adapter": jet, "runtime_binaries": dict,
            "PythonProcess": Process, "NativeProcess": Native,
            "DaemonProcess": lambda name, module, key, enabled: Process(name, module, lambda *_: True, enabled)}
  exec(compile(tree, str(path), "exec"), config)
  # Native packages contain compiled models, so only the Python manager prepares them.
  procs = [p for p in config["procs"] if p.name != "prepare_internal"]
  entries = [[p.name, p.enabled, p.restart] for p in procs]
  decisions = []
  modules = {"opendbc.car.hyundai.values": HYUNDAI, "openpilot.selfdrive.ssikssik.lane_type.marking": LANE,
             "openpilot.selfdrive.modeld.signal_color_shadow": SimpleNamespace(requested=lambda: SIGNAL.read_mode(params) > 0)}
  with patch.dict(sys.modules, modules):
    for frame in case["frames"]:
      values = dict(frame["params"])
      cp = SimpleNamespace(notCar=frame["not_car"], brand=frame["brand"], flags=frame["flags"])
      config["managed_processes"]["ssikssik_bt2"].proc = object() if frame["running"] else None
      run = [p.name for p in procs if p.enabled and p.predicate(frame["started"], params, cp)]
      decisions.append([run, params.get_bool("UbloxAvailable")])
  return {"entries": entries, "decisions": decisions}


def cases():
  keys = ("DisableLogging", "JoystickDebugMode", "LongitudinalManeuverMode", "LateralManeuverMode", "IsDriverViewEnabled",
          "DriverMonitoringEnabled", "DriverMonitoringSessionDisabled", "ShareData", "SsikssikVisionEnabled", "HardwareC3xLite",
          "SoftwareMenu", "ObdBleDongle", "SsikssikJetlinkUSB", "UbloxAvailable")
  for device in ("mici", "tici", "tizi", "C3", "comma c3", "COMMA TICI", "C3X", "linux", "darwin"):
    for variant in range(4):
      frames = []
      for i in range(96):
        # Pairwise variation plus explicit parked/update transitions.
        params = {k: ((i * 37 + j * 13 + variant * 7) >> (j % 6)) & 1 for j, k in enumerate(keys)}
        params.update(SignalAssistMode=i % 5-1, ClusterHud=i % 3, CcncLaneTypeDetection=i % 5)
        frames.append({"now": i * 5000, "started": 8 <= i < 55, "not_car": i % 7 == 0,
                       "brand": "hyundai" if i % 6 else "other", "flags": (0, 8200, 8201, 8192)[i % 4],
                       "tty": bool(i & 1), "quectel": bool(i & 2), "jetlink": i % 3 != 0,
                       "waiting": device == "mici" and variant == 0 and i < 69, "running": i in (4, 5, 8), "params": params})
      yield {"device": device, "os_modem": variant == 1, "webcam": variant == 1, "external": variant == 2, "connect": variant == 3,
             "bodyteleop": variant % 2 == 0, "frames": frames}


def binary_names():
  build = json.loads((ROOT / "rust/ci/runtime/build-args.json").read_text())
  binaries = {build[i+1] for i, arg in enumerate(build) if arg == "--bin"}
  if not binaries or any(Path(name).name != name or name in ("", "..") for name in binaries):
    raise ValueError("invalid native build list")
  return binaries


def full_commands(root, directory):
  """Independent contract for the 35 standalone-only entries, including disabled _pandad."""
  def cmd(binary, *args):
    return [str(directory / binary), *map(str, args)]

  direct = ("selfdrived", "radard", "dmonitoringd", "signalcolord", "realityviewd", "camerad", "encoderd", "mapsd", "hardwared",
            "modem", "qcomgpsd", "updated", "joystick", "joystickd")
  dbc = directory / "radarcan-dbc"
  return {name: cmd(f"openpilot-{name}") for name in direct} | {
    "card": cmd("openpilot-card", "--root", root, "--dbc", dbc, "--numerics", directory / "card-numerics"),
    "controlsd": cmd("openpilot-controlsd", "--numerics", directory / "controlsd-numerics", "--assets", root / "opendbc/car/torque_data"),
    "plannerd": cmd("openpilot-plannerd", "--solver", directory / "plannerd-acados"),
    "torqued": cmd("openpilot-torqued", "--numerics", directory / "torqued-numerics"),
    "radarcan": cmd("openpilot-radarcan", "--numerics", directory / "radarcan-numerics", "--dbc", dbc),
    "pandad": cmd("openpilot-pandad-supervisor", "--basedir", root, "--firmware", root / "panda/board/obj"),
    "_pandad": cmd("openpilot-pandad"),
    "ssikssik_man": cmd("openpilot-ssikssik-man"),
    "modeld": cmd("openpilot-driving-modeld", "--trusted-catalog", directory / "driving-models"),
    "dmonitoringmodeld": cmd("openpilot-dmonitoringmodeld", "--trusted-catalog", directory / "driver-models"),
    "stream_encoderd": cmd("openpilot-encoderd", "--stream"),
    "ssikssik_vision_encoderd": cmd("openpilot-encoderd", "--carrot-vision-road"),
    "jetlinkd": cmd("jetlinkd-rs", "--run"),
    "ui": cmd("openpilot-ui", "--source-root", root),
    "ssikssik_cluster": cmd("openpilot-cluster-autorun", "--root", root),
    "ssikssik_server": cmd("openpilot-ssikssik-server"),
    "beep": cmd("openpilot-beepd"),
    "ssikssik_bt2": cmd("ssikssik-bt2", "--auto"),
    "manage_athenad": cmd("openpilot-manage-athenad"),
    "webjoystick": cmd("openpilot-webjoystick", "--root", root, "--openssl", directory / "openssl"),
    "maneuversd": cmd("openpilot-longitudinal-maneuversd"),
    "lateral_maneuversd": cmd("openpilot-lateral-maneuversd"),
  }


def check_full_entry(entry, argv, expected, root):
  name = entry["name"]
  if argv != expected:
    raise ValueError(f"{name}: expected {expected}, got {argv}")
  cwd = {"_pandad": "openpilot/selfdrive/pandad", "camerad": "openpilot/system/camerad",
         "encoderd": "openpilot/system/loggerd", "stream_encoderd": "openpilot/system/loggerd",
         "ssikssik_vision_encoderd": "openpilot/system/loggerd"}
  if Path(entry["cwd"]) != root / cwd.get(name, "."):
    raise ValueError(f"{name}: incorrect working directory")
  if entry["pid_key"] != ("AthenadPid" if name == "manage_athenad" else None):
    raise ValueError(f"{name}: unexpected persistence policy")
  if name == "_pandad" and entry["enabled"]:
    raise ValueError("the supervised Panda child must never be started independently")


def check_missing_services(root, directory, commands, env):
  """Drop one provider at a time in a temporary view. No packaged files or services are touched."""
  with tempfile.TemporaryDirectory() as tmp:
    view = Path(tmp)
    for item in directory.iterdir():
      (view / item.name).symlink_to(item)
    check = [directory / "openpilot-manager", "--check-services", "--root", root, "--bin-dir", view]
    subprocess.run(check, env=env, check=True, stdout=subprocess.DEVNULL)
    providers = sorted({Path(argv[0]) for argv in commands.values()})
    for binary in providers:
      link = view / binary.name
      link.unlink()
      result = subprocess.run(check, env=env, capture_output=True, text=True)
      if result.returncode != 1 or str(link) not in result.stderr:
        raise ValueError(f"{binary.name}: missing provider was not rejected as expected: {result.stderr}")
      link.symlink_to(binary)
    subprocess.run(check, env=env, check=True, stdout=subprocess.DEVNULL)
  print(f"{len(providers)} distinct missing providers rejected and restored")


def ownership_cases():
  # Vary independently. The regular replay correlates several flags by design.
  for web in (False, True):
    frames = []
    for started, body, test, long, lat, tty, quectel in product((False, True), repeat=7):
      params = {"JoystickDebugMode": int(test), "LongitudinalManeuverMode": int(long),
                "LateralManeuverMode": int(lat), "UbloxAvailable": int(not tty)}
      frames.append({"now": len(frames) * 1000, "started": started, "not_car": body, "brand": "hyundai", "flags": 0,
                     "tty": tty, "quectel": quectel, "jetlink": False, "waiting": False, "running": False, "params": params})
    yield {"device": "mici", "webcam": False, "external": False, "connect": False, "bodyteleop": web, "frames": frames}


def check_owners(case, frame, running):
  """Check mutual exclusion independently of Python/Rust agreement."""
  params = frame["params"]
  expected = set()
  if frame["started"]:
    body = frame["not_car"]
    joystick = params.get("JoystickDebugMode") == 1
    expected.add("joystickd" if body or joystick else "controlsd")
    if body and case["bodyteleop"]:
      expected.add("webjoystick")
    if not body and joystick:
      expected.add("joystick")
    expected.add("maneuversd" if params.get("LongitudinalManeuverMode") == 1 else "plannerd")
    if params.get("LateralManeuverMode") == 1:
      expected.add("lateral_maneuversd")
    if case["device"] not in ("linux", "darwin"):
      expected.update(("pigeond", "ubloxd") if frame["tty"] and not frame["quectel"] else ("qcomgpsd",))
  watched = {"joystickd", "controlsd", "joystick", "webjoystick", "plannerd", "maneuversd", "lateral_maneuversd",
             "pigeond", "ubloxd", "qcomgpsd", "_pandad"}
  if len(running) != len(set(running)) or set(running) & watched != expected:
    raise ValueError(f"unexpected input owners: {set(running) & watched}, expected {expected}")


def check_plans(release):
  scenarios = [*cases(), *ownership_cases()]
  run = subprocess.run([release / "examples/ssikssik_plan"], input="".join(json.dumps(c) + "\n" for c in scenarios),
                       capture_output=True, text=True, check=True)
  comparisons = 0
  c4_selected = set()
  for i, (case, data) in enumerate(zip(scenarios, run.stdout.splitlines(), strict=True)):
    rust, python = json.loads(data), python_plan(case)
    for key in python:
      for j, (want, got) in enumerate(zip(python[key], rust[key], strict=True)):
        if want != got:
          raise ValueError(f"{case['device']} {i}/{key}/{j}: Python={want}, Rust={got}")
    for frame, (running, _) in zip(case["frames"], rust["decisions"], strict=True):
      check_owners(case, frame, running)
    if case["device"] == "mici":
      for running, _ in rust["decisions"]:
        c4_selected.update(running)
    comparisons += len(python["entries"]) * len(python["decisions"])
  names = [name for name, _, _ in python["entries"]]
  return names, c4_selected, comparisons


def check(release, *, package=None):
  binaries = binary_names()
  directory = release if package is None else package / "rust/bin"
  for name in sorted(binaries):
    path = directory / name
    with path.open("rb") as stream:
      header = stream.read(20)
    if not os.access(path, os.X_OK) or header[:6] != b"\x7fELF\x02\x01" or header[18:20] != b"\xb7\x00":
      raise ValueError(f"not an executable ARM64 target: {name}")
  print(f"{len(binaries)} ARM64 executables verified")
  names, c4_selected, comparisons = check_plans(release)
  full = full_commands(package or ROOT, directory)
  if len(full) != 35 or not full.keys() <= set(names) or set(names) - c4_selected != {"_pandad"}:
    raise ValueError(f"incomplete C4 coverage: {set(names) - c4_selected}, missing commands: {full.keys() - set(names)}")
  env = None if package is None else dict(os.environ, LD_LIBRARY_PATH=str(directory / "lib"))
  inspection = json.loads(subprocess.check_output([directory / "openpilot-manager", "--inspect",
                                                  "--root", package or ROOT, "--bin-dir", directory], env=env))
  if [e["name"] for e in inspection] != names or len(set(names)) != len(names):
    raise ValueError("native manager registration differs from Python")
  missing = [e["name"] for e in inspection if "argv" not in e]
  if missing:
    raise ValueError(f"check native coverage {missing}")
  launcher = ["--launcher", str(directory / "openpilot-process-child")]
  peripherals = {"ssikssik_bt2": "ssikssik-bt2", "ccnc_lane_type": "ssikssik-ccnc-lane-type", "obdd": "ssikssik-obdd"}
  extra = {"obdd": [], "ccnc_lane_type": [], "sensord": launcher, "pigeond": launcher, "deleter": ["--whole-segments"]}
  for entry in inspection:
    # Rust serializes OsString losslessly as Unix bytes on this platform.
    argv = [os.fsdecode(bytes(arg["Unix"])) for arg in entry["argv"]]
    if entry["name"] in full:
      check_full_entry(entry, argv, full[entry["name"]], package or ROOT)
    binary = Path(argv[0])
    if binary.parent != directory or binary.name not in binaries:
      raise ValueError(f"missing binary for {entry['name']}")
    if entry["name"] in peripherals and (binary.name != peripherals[entry["name"]] or not entry["ready"]):
      raise ValueError(f"check executable and required files for {entry['name']}")
    if entry["name"] in extra and argv[1:] != extra[entry["name"]]:
      raise ValueError(f"incorrect arguments for {entry['name']}")
  print(f"{len(full)} standalone commands verified, {len(c4_selected)} C4 services selected across scenarios, _pandad disabled")
  print(f"{comparisons} service decisions match, {len(names)-len(missing)}/{len(names)} native bindings")
  unavailable = [e for e in inspection if not e["ready"]]
  print(f"{len(names) - len(unavailable)}/{len(names)} services ready for startup checks")
  if unavailable:
    if package is not None:
      raise ValueError("\n".join(f"{e['name']}: {e['error']}" for e in unavailable))
    print("Missing companion files:", ", ".join(e["name"] for e in unavailable))
  elif package is not None:
    check_missing_services(package, directory, full, env)


if __name__ == "__main__":
  check(Path(sys.argv[1]).resolve())
