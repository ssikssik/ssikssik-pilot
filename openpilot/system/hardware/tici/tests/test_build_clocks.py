from types import SimpleNamespace

import pytest

from openpilot.system.hardware.tici.build_clocks import monitor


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
