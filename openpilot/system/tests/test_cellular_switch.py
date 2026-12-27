import subprocess
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ssikssik.server.services import device_info
from openpilot.system.hardware.tici import modem_service
from openpilot.system.hardware.tici.modem import Modem, State


@pytest.fixture
def service(monkeypatch, tmp_path):
  for name in ("SERVICE", "DROP_IN", "PARAM", "BLOCKED_PARAM"):
    monkeypatch.setattr(modem_service, name, str(tmp_path / name))
  (tmp_path / "SERVICE").touch()
  # run the real script without root; systemctl only records that it was called
  systemctl = f'systemctl() {{ echo "$@" >> {tmp_path}/calls; }}; '
  real_run = subprocess.run

  def run(command, **kwargs):
    assert command[:4] == ["sudo", "-n", "sh", "-c"]
    return real_run(["sh", "-c", systemctl + command[4], *command[5:]], **kwargs)

  monkeypatch.setattr(modem_service.subprocess, "run", run)
  return tmp_path


def test_os_modem_service_follows_the_switch(service):
  switch, drop_in, param = modem_service.ModemService(), service / "DROP_IN", service / "PARAM"
  assert not switch.update()  # on by default
  param.write_text("0")
  assert switch.update()
  assert drop_in.read_text() == modem_service.HOLD
  assert (service / "calls").read_text() == "daemon-reload\nrestart --no-block modem\n"
  assert not switch.update()
  switch = modem_service.ModemService()  # hardwared restarted: a leftover file is not proof, so apply once more
  assert switch.update()
  assert not switch.update()
  param.write_text("1")
  assert switch.update()
  assert not drop_in.exists()


def test_the_monthly_limit_holds_the_modem_too(service):
  switch, param, blocked = modem_service.ModemService(), service / "PARAM", service / "BLOCKED_PARAM"
  param.write_text("1")
  blocked.write_text("1")
  assert switch.update()
  assert (service / "DROP_IN").exists()
  param.write_text("0")
  blocked.write_text("0")
  assert not switch.update()  # still off by the switch
  param.write_text("1")
  assert switch.update()
  assert not (service / "DROP_IN").exists()


def test_a_failed_change_is_retried(service, monkeypatch):
  (service / "PARAM").write_text("0")
  switch = modem_service.ModemService()
  with monkeypatch.context() as patch:
    patch.setattr(modem_service.subprocess, "run", lambda *a, **k: (_ for _ in ()).throw(subprocess.TimeoutExpired("sudo", 20)))
    with pytest.raises(subprocess.TimeoutExpired):
      switch.update()
  assert switch.update()


def test_devices_without_the_os_service_are_left_alone(service):
  (service / "SERVICE").unlink()
  (service / "PARAM").write_text("0")
  assert not modem_service.ModemService().update()


def test_own_modem_hangs_up_and_does_not_dial():
  values = {"GsmEnabled": "0"}
  modem = SimpleNamespace(S={"sim_state": "READY"}, _read_param=lambda key: values.get(key, ""), _searching_idle=lambda: State.SEARCHING)
  modem._is_enabled = lambda: Modem._is_enabled(modem)
  assert Modem._do_searching(modem) == State.SEARCHING
  assert Modem._params_changed(modem)
  modem._sim_change = False
  modem._ppp = None  # dialing would use it
  assert Modem._do_connecting(modem) == State.SEARCHING
  assert Modem._handle_pppd_exit(modem) == State.DISCONNECTING
  values.clear()
  assert modem._is_enabled()
  values["GsmDataBlocked"] = "1"
  assert not modem._is_enabled()


@pytest.mark.parametrize("device, value, expected", [
  ("mici", None, True), ("mici", True, True), ("tizi", False, False), ("tici", False, None),
])
def test_web_reports_the_switch_only_where_it_works(monkeypatch, device, value, expected):
  monkeypatch.setattr(device_info, "current_device_type", lambda: device)
  monkeypatch.setattr(device_info, "HAS_PARAMS", True)
  monkeypatch.setattr(device_info, "Params", lambda: SimpleNamespace(get=lambda key: value))
  assert device_info._cellular_enabled() is expected
