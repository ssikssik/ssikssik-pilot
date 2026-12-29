import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car import car_specific
from openpilot.selfdrive.selfdrived.state import StateMachine


@pytest.mark.parametrize("gear", ["unknown", "sport", "eco", "low", "manumatic", "drive", "neutral", "park", "reverse"])
@pytest.mark.parametrize("model", ["KIA_EV4", "KIA_EV6", ""])
def test_drive_gear_required_only_by_registered_profile(monkeypatch, model, gear):
  monkeypatch.setattr(car_specific, "Params", object)
  cp = car.CarParams.new_message(brand="hyundai", carFingerprint=model)
  checker = car_specific.CarSpecificEvents(cp)
  cs = car.CarState.new_message(gearShifter=gear, cruiseState={"available": True})
  events = checker.create_common_events(cs, cs)
  expected = gear in ("neutral", "park") or (model == "KIA_EV4" and gear not in ("drive", "reverse"))
  assert (log.OnroadEvent.EventName.wrongGear in events.names) == expected
  assert (log.OnroadEvent.EventName.reverseGear in events.names) == (gear == "reverse")


def test_d_recovery_does_not_replay_enable_from_unconfirmed_gear(monkeypatch):
  monkeypatch.setattr(car_specific, "Params", object)
  checker = car_specific.CarSpecificEvents(car.CarParams.new_message(brand="hyundai", carFingerprint="KIA_EV4"))
  machine = StateMachine()

  def tick(gear, enable=False):
    cs = car.CarState.new_message(gearShifter=gear, buttonEnable=enable, cruiseState={"available": True})
    return machine.update(checker.create_common_events(cs, cs, pcm_enable=False))

  assert tick("drive", True) == (True, True)
  assert tick("unknown") == (False, False)
  assert tick("unknown", True) == (False, False)
  assert tick("drive") == (False, False)
  assert tick("drive", True) == (True, True)
