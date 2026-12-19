import os
import pytest
import signal
import time

from openpilot.cereal import car
from openpilot.common.params import Params
import openpilot.system.manager.manager as manager
from openpilot.system.manager.process import ensure_running
from openpilot.system.manager.process_config import managed_processes, procs
from openpilot.system.hardware import HARDWARE

os.environ['FAKEUPLOAD'] = "1"

MAX_STARTUP_TIME = 3
BLACKLIST_PROCS = ['manage_athenad', 'pandad', 'pigeond']


class TestManager:
  def setup_method(self):
    HARDWARE.set_power_save(False)

    # ensure clean CarParams
    params = Params()
    params.clear_all()

  def teardown_method(self):
    manager.manager_cleanup()

  def test_manager_prepare(self):
    os.environ['PREPAREONLY'] = '1'
    manager.main()

  def test_duplicate_procs(self):
    assert len(procs) == len(managed_processes), "Duplicate process names"

  def test_driver_monitoring_setting_stops_model_and_session_disable_keeps_it(self):
    CP = car.CarParams.new_message()
    params = Params()
    params.put_bool("IsDriverViewEnabled", False)
    params.put_bool("DriverMonitoringEnabled", True)

    params.remove("DriverMonitoringSessionDisabled")
    assert managed_processes["dmonitoringmodeld"].should_run(True, params, CP)
    assert managed_processes["dmonitoringd"].should_run(True, params, CP)

    # The session marker pauses inference in-process: restarting the model mid-drive forks the manager (12-14 freeze).
    params.put_bool("DriverMonitoringSessionDisabled", True)
    assert managed_processes["dmonitoringmodeld"].should_run(True, params, CP)
    assert managed_processes["dmonitoringd"].should_run(True, params, CP)
    assert not managed_processes["dmonitoringmodeld"].should_run(False, params, CP)
    assert not managed_processes["dmonitoringd"].should_run(False, params, CP)

    params.remove("DriverMonitoringSessionDisabled")
    params.put_bool("DriverMonitoringEnabled", False)
    assert not managed_processes["dmonitoringmodeld"].should_run(True, params, CP)
    assert managed_processes["dmonitoringd"].should_run(True, params, CP)

    params.put_bool("IsDriverViewEnabled", True)
    assert managed_processes["dmonitoringmodeld"].should_run(False, params, CP)
    assert managed_processes["dmonitoringd"].should_run(False, params, CP)

  @pytest.mark.parametrize("dongle_id, auto_disabled", [
    ("c12f3d0cc306ec8d", True),
    ("e0c2c7a8e704c70d", True),
    ("c12f3d0cc306ec8e", False),
    ("UnregisteredDevice", False),
    (None, False),
  ])
  def test_ignition_reset_applies_dongle_session_policy(self, monkeypatch, dongle_id, auto_disabled):
    events = []

    class FakeDmProcess:
      def stop(self, block=True):
        events.append(("stop", block))

    class FakeParams:
      def clear_all(self, flag):
        events.append(("clear", flag))

      def get(self, key):
        assert key == "DongleId"
        return dongle_id

      def put_bool(self, key, value):
        events.append(("put", key, value))

    monkeypatch.setitem(manager.managed_processes, "dmonitoringd", FakeDmProcess())
    manager.clear_ignition_on_params(FakeParams())

    expected = [
      ("stop", True),
      ("clear", manager.ParamKeyFlag.CLEAR_ON_IGNITION_ON),
    ]
    if auto_disabled:
      expected.append(("put", "DriverMonitoringSessionDisabled", True))
    assert events == expected


  def test_radard_is_always_ssikssik_radar(self):
    CP = car.CarParams.new_message()
    params = Params()
    process = managed_processes["radard"]

    assert "radard_dpath" not in managed_processes
    assert process.module == "openpilot.selfdrive.ssikssik.radar.radard_dpath"
    assert not process.should_run(False, params, CP)
    assert process.should_run(True, params, CP)

  def test_ssikssik_navi_is_permanent_7714_owner(self):
    process = managed_processes["ssikssik_navi"]
    CP = car.CarParams.new_message()
    params = Params()

    params.put("ClusterHud", "0")
    assert process.should_run(False, params, CP)
    params.put("ClusterHud", "1")
    assert process.should_run(False, params, CP)

  def test_cluster_hud_allows_ssikssik_vision_processes(self):
    CP = car.CarParams.new_message()
    CP.notCar = False
    params = Params()
    params.put_bool("SsikssikVisionEnabled", True)
    params.put_bool("SsikssikVisionActive", False)

    params.put("ClusterHud", "0")
    assert not managed_processes["ssikssik_vision_encoderd"].should_run(False, params, CP)
    assert managed_processes["ssikssik_webrtcd"].should_run(True, params, CP)
    assert managed_processes["ssikssik_vision_encoderd"].should_run(True, params, CP)
    params.put_bool("SsikssikVisionActive", True)
    assert managed_processes["ssikssik_vision_encoderd"].should_run(True, params, CP)

    params.put("ClusterHud", "1")
    assert managed_processes["ssikssik_cluster"].should_run(True, params, CP)
    assert managed_processes["ssikssik_webrtcd"].should_run(True, params, CP)
    assert managed_processes["ssikssik_vision_encoderd"].should_run(True, params, CP)
    assert not managed_processes["ssikssik_vision_encoderd"].should_run(False, params, CP)

    params.put_bool("SsikssikVisionActive", False)
    assert managed_processes["ssikssik_vision_encoderd"].should_run(True, params, CP)
    params.put_bool("SsikssikVisionEnabled", False)
    assert managed_processes["ssikssik_cluster"].should_run(True, params, CP)
    assert not managed_processes["ssikssik_webrtcd"].should_run(True, params, CP)
    assert not managed_processes["ssikssik_vision_encoderd"].should_run(True, params, CP)

  def test_external_hud_switch_stops_the_cluster_hud(self):
    CP = car.CarParams.new_message()
    params = Params()
    params.put("ClusterHud", 1)
    for enabled in (False, True):
      params.put_bool("ExternalHudEnabled", enabled)
      assert managed_processes["ssikssik_cluster"].should_run(True, params, CP) == enabled

  def test_removed_cluster_hud_mode_is_inactive(self):
    CP = car.CarParams.new_message()
    CP.notCar = False
    params = Params()
    params.put_bool("SsikssikVisionEnabled", True)
    params.put_bool("SsikssikVisionActive", True)
    params.put("ClusterHud", "2")

    assert not managed_processes["ssikssik_cluster"].should_run(True, params, CP)
    assert managed_processes["ssikssik_webrtcd"].should_run(True, params, CP)
    assert managed_processes["ssikssik_vision_encoderd"].should_run(True, params, CP)

  def test_blacklisted_procs(self):
    # TODO: ensure there are blacklisted procs until we have a dedicated test
    assert len(BLACKLIST_PROCS), "No blacklisted procs to test not_run"

  def test_set_params_with_default_value(self):
    params = Params()
    params.clear_all()

    os.environ['PREPAREONLY'] = '1'
    manager.main()
    for k in params.all_keys():
      default_value = params.get_default_value(k)
      if default_value is not None:
        assert params.get(k) == default_value
    assert params.get("OpenpilotEnabledToggle")
    assert params.get("RouteCount") == 0

  @pytest.mark.skip("this test is flaky the way it's currently written, should be moved to test_onroad")
  def test_clean_exit(self, subtests):
    """
      Ensure all processes exit cleanly when stopped.
    """
    HARDWARE.set_power_save(False)
    manager.manager_init()

    CP = car.CarParams.new_message()
    procs = ensure_running(managed_processes.values(), True, Params(), CP, not_run=BLACKLIST_PROCS)

    time.sleep(10)

    for p in procs:
      with subtests.test(proc=p.name):
        state = p.get_process_state_msg()
        assert state.running, f"{p.name} not running"
        exit_code = p.stop(retry=False)

        assert p.name not in BLACKLIST_PROCS, f"{p.name} was started"

        assert exit_code is not None, f"{p.name} failed to exit"

        # TODO: interrupted blocking read exits with 1 in cereal. use a more unique return code
        exit_codes = [0, 1]
        if p.sigkill:
          exit_codes = [-signal.SIGKILL]
        assert exit_code in exit_codes, f"{p.name} died with {exit_code}"
