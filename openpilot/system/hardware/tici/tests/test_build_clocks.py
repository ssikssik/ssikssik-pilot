from types import SimpleNamespace

import pytest

from openpilot.system.hardware.tici import build_clocks
from openpilot.system.hardware.tici.build_clocks import monitor


@pytest.fixture(autouse=True)
def fan_gpio(mocker):
  direction, value = mocker.Mock(), mocker.Mock()
  direction.read_text.return_value, value.read_text.return_value = "in", "1"

  def set_direction(state):
    direction.read_text.return_value = "in" if state == "in" else "out"
    if state != "in":
      value.read_text.return_value = "1" if state == "high" else "0"

  direction.write_text.side_effect = set_direction
  pin = mocker.MagicMock()
  pin.__truediv__.side_effect = {"direction": direction, "value": value}.__getitem__
  mocker.patch.object(build_clocks, "FAN_GPIO", pin)
  return direction, value


def hardware_with_temp(mocker, sample):
  board = mocker.Mock()
  board.get_device_type.return_value = "mici"
  zone = mocker.Mock()
  zone.read.side_effect = sample
  board.get_thermal_config.return_value = SimpleNamespace(cpu=[zone], gpu=[], memory=mocker.Mock(read=lambda: 50), pmic=[])
  return board


def test_build_clocks_follow_heat_then_restore_independent_modes(mocker, tmp_path):
  board = hardware_with_temp(mocker, [65, 75, 80, 76, 70, 66])
  (tmp_path / "CpuClockMode").write_text("1")
  (tmp_path / "GpuClockMode").write_text("0")
  monitor(board, mocker.Mock(side_effect=[False, False, False, False, False, True]), tmp_path)
  assert board.apply_clock_modes.call_args_list == [
    mocker.call(2, 2, thermal_capped=False), mocker.call(2, 2, thermal_capped=True),
    mocker.call(2, 2, thermal_capped=False), mocker.call(1, 0, thermal_capped=False),
  ]


@pytest.mark.parametrize("bad_temp", [0, 83, OSError(), ValueError()])
def test_unavailable_or_hot_sensor_stays_capped_even_on_exit(mocker, tmp_path, bad_temp):
  board = hardware_with_temp(mocker, [bad_temp, bad_temp])
  (tmp_path / "GpuClockMode").write_text("invalid")
  monitor(board, mocker.Mock(side_effect=[False, True]), tmp_path)
  assert board.apply_clock_modes.call_args_list == [mocker.call(2, 2, thermal_capped=True), mocker.call(0, 0, thermal_capped=True)]


def test_clock_write_failure_keeps_fan_on_and_rechecks_temperature(fan_gpio, mocker, tmp_path):
  direction, value = fan_gpio
  direction.read_text.return_value = "in"
  board = hardware_with_temp(mocker, [60, 83, 66])
  board.apply_clock_modes.side_effect = [OSError(22, "offline"), None, None]
  reads = []
  def finished(timeout):
    if timeout:
      reads.append(value.read_text())
    return len(reads) == 2
  monitor(board, finished, tmp_path)
  assert reads == ["1", "1"]
  assert board.apply_clock_modes.call_args_list == [
    mocker.call(2, 2, thermal_capped=False), mocker.call(2, 2, thermal_capped=True), mocker.call(0, 0, thermal_capped=False),
  ]
  assert direction.write_text.call_args_list == [mocker.call("high"), mocker.call("in")]


def test_clock_write_failure_still_caps_other_domains(mocker):
  board = build_clocks.Tici()
  cpu = mocker.patch.object(board, "_apply_cpu_max_freq", side_effect=[OSError(22, "offline"), None])
  gpu = mocker.patch.object(board, "_apply_gpu_pwrlevel")
  with pytest.raises(OSError, match="offline"):
    board.apply_clock_modes(2, 2, thermal_capped=True)
  assert cpu.call_args_list == [mocker.call("0", True, cpu_mode=2), mocker.call("4", True, cpu_mode=2)]
  gpu.assert_called_once_with(True, gpu_mode=2)


def test_failure_restores_latest_preferences(mocker, tmp_path):
  board = hardware_with_temp(mocker, [60, 60])
  def interrupted(timeout):
    if timeout:
      (tmp_path / "GpuClockMode").write_text("2")
      raise InterruptedError
    return False
  with pytest.raises(InterruptedError):
    monitor(board, interrupted, tmp_path)
  board.apply_clock_modes.assert_called_with(0, 2, thermal_capped=False)


@pytest.mark.parametrize("model,finished", [("mici", True), ("tici", False)])
def test_finished_build_and_other_boards_do_not_change_clocks(mocker, model, finished, tmp_path):
  board = hardware_with_temp(mocker, [])
  board.get_device_type.return_value = model
  monitor(board, lambda _: finished, tmp_path)
  board.apply_clock_modes.assert_not_called()


@pytest.mark.parametrize("initial,level,restore", [("in", "1", "in"), ("out", "0", "low"), ("out", "1", "high")])
def test_boot_fan_restores_gpio_even_on_build_failure(fan_gpio, mocker, initial, level, restore):
  direction, value = fan_gpio
  direction.read_text.return_value, value.read_text.return_value = initial, level
  with pytest.raises(InterruptedError), build_clocks.boot_fan() as enabled:
    assert enabled and value.read_text() == "1"
    raise InterruptedError
  assert direction.write_text.call_args_list == [mocker.call("high"), mocker.call(restore)]


def test_build_stays_capped_if_fan_request_fails(fan_gpio, mocker, tmp_path):
  direction, _ = fan_gpio
  direction.write_text.side_effect = PermissionError
  board = hardware_with_temp(mocker, [55])
  monitor(board, mocker.Mock(side_effect=[False, True]), tmp_path)
  board.apply_clock_modes.assert_any_call(2, 2, thermal_capped=True)
  assert mocker.call(2, 2, thermal_capped=False) not in board.apply_clock_modes.call_args_list
