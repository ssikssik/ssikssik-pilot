"""Event and message fixtures for C4 alert layout tests."""
import ast
import bisect
import copy
import importlib.util
import math
import os
import re
from enum import IntEnum
from pathlib import Path
from types import SimpleNamespace

from openpilot.selfdrive.selfdrived import alert_presentation as presentation

ROOT = Path(__file__).resolve().parents[3]
EVENTS_PATH = ROOT / "selfdrive/selfdrived/events.py"


class Messages(dict):
  @property
  def data(self):
    return self

  def all_checks(self, services):
    return not any(s in ("roadCameraState", "modelV2") for s in services)


def callback_args(soft_time=100, metric=True):
  sm = Messages(
    liveCalibration=SimpleNamespace(calStatus=0, calPerc=87, rpyCalib=[0, .02, -.03]),
    liveParameters=SimpleNamespace(angleOffsetValid=False, angleOffsetDeg=2.5, steerRatioValid=True,
                                   steerRatio=15.0, stiffnessFactorValid=True, stiffnessFactor=1.0),
    deviceState=SimpleNamespace(memoryUsagePercent=93, cpuTempC=[76], gpuTempC=[72], memoryTempC=65,
                               freeSpacePercent=12, cpuUsagePercent=[22, 45]),
    carControl=SimpleNamespace(actuators=SimpleNamespace(accel=-2., torque=.25)),
    modelV2=SimpleNamespace(frameDropPerc=12.3, velocity=SimpleNamespace(x=[10.])),
    audioFeedback=SimpleNamespace(blockNum=1),
    managerState=SimpleNamespace(processes=[SimpleNamespace(name="testd", running=False, shouldBeRunning=True)]),
    alertDebug=SimpleNamespace(alertText1="Active maneuver", alertText2="Keep clear"),
    roadCameraState=SimpleNamespace(), driverCameraState=SimpleNamespace(), wideRoadCameraState=SimpleNamespace(),
  )
  return [SimpleNamespace(minSteerSpeed=10., minEnableSpeed=5., brand="mock", flags=0),
          SimpleNamespace(vEgo=10.), sm, metric, soft_time, "standard"]


def load_events(device="mici"):
  tree = ast.parse(EVENTS_PATH.read_text())
  schema = (ROOT / "cereal/log.capnp").read_text().split("struct OnroadEvent", 1)[1].split("enum EventName", 1)[1].split("}", 1)[0]
  enumerants = {name: int(value) for name, value in re.findall(r"^\s+(\w+)\s+@(\d+);", schema, re.M)}
  assert len(enumerants) == len(set(enumerants.values()))
  enum = SimpleNamespace(**enumerants, schema=SimpleNamespace(enumerants=enumerants))
  ns = {
    "__name__": "isolated_events", "bisect": bisect, "copy": copy, "math": math, "os": os, "IntEnum": IntEnum,
    "EventName": enum, "DT_CTRL": .01, "MIN_SPEED_FILTER": 15 / 3.6, "FEEDBACK_MAX_DURATION": 60,
    "SAMPLE_BUFFER": 48000, "SAMPLE_RATE": 48000,
    "HARDWARE": SimpleNamespace(get_device_type=lambda: device),
    "tr": lambda text: text, "tr_noop": lambda text: text, "trn": lambda a, b, count: a if count == 1 else b,
    "get_short_branch": lambda: "test", "Params": lambda: {"NNFFModelName": "TEST CAR"},
    "CV": SimpleNamespace(MS_TO_KPH=3.6, MS_TO_MPH=2.236936, KPH_TO_MS=1 / 3.6), "alert_presentation": presentation,
    "log": SimpleNamespace(LiveCalibrationData=SimpleNamespace(Status=SimpleNamespace(recalibrating=1))),
  }
  for name, members in {
    "AlertSize": ["none", "small", "mid", "full"], "AlertStatus": ["normal", "userPrompt", "critical"],
    "VisualAlert": sorted({n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute) and
                           isinstance(n.value, ast.Name) and n.value.id == "VisualAlert"}),
    "AudibleAlert": sorted({n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute) and
                            isinstance(n.value, ast.Name) and n.value.id == "AudibleAlert"}),
  }.items():
    ns[name] = SimpleNamespace(**{name: i for i, name in enumerate(members)})
  if importlib.util.find_spec("capnp") is not None:
    from openpilot.cereal import log, car
    assert enumerants == log.OnroadEvent.EventName.schema.enumerants
    ns.update(log=log, car=car, EventName=log.OnroadEvent.EventName,
              AlertSize=log.SelfdriveState.AlertSize, AlertStatus=log.SelfdriveState.AlertStatus,
              VisualAlert=car.CarControl.HUDControl.VisualAlert, AudibleAlert=car.CarControl.HUDControl.AudibleAlert)
  excluded = {"AlertSize", "AlertStatus", "VisualAlert", "AudibleAlert", "EventName", "AlertCallbackType"}
  body = [ast.ImportFrom(module="__future__", names=[ast.alias(name="annotations")], level=0)]
  for node in tree.body:
    if isinstance(node, (ast.Import, ast.ImportFrom)):
      continue
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in excluded for t in node.targets):
      continue
    body.append(node)
  exec(compile(ast.fix_missing_locations(ast.Module(body=body, type_ignores=[])), str(EVENTS_PATH), "exec"), ns)
  return SimpleNamespace(**ns)
