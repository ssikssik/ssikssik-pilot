import hashlib
from pathlib import Path

from openpilot.selfdrive.modeld.get_model_metadata import make_metadata_dict


def test_ssikssik_driver_monitoring_artifact_and_runtime_contract():
  path = Path(__file__).parents[1] / 'models/dmonitoring_model.onnx'
  # ssikssik-pilot pins the 0.11.3 driver model from commaai/openpilot@825e2ae257.
  # Match the upstream LFS object's size and digest before checking the runtime layout.
  assert path.stat().st_size == 7844470
  assert hashlib.sha256(path.read_bytes()).hexdigest() == '107163fb8f7846310db4e4b1a2354dd9cd19ef707647463225c8049c3b5c2af0'
  metadata = make_metadata_dict(path)
  assert metadata['model_checkpoint'] == '524275eb-481a-4ac6-a68e-7196544e5407'
  assert metadata['input_shapes'] == {'input_img': (1, 1382400), 'calib': (1, 3)}
  assert metadata['output_shapes'] == {'outputs': (1, 553)}
  slices = metadata['output_slices']
  assert slices['sleep_prob_lhd'] == slice(19, 20)
  assert slices['sleep_prob_rhd'] == slice(39, 40)
  assert slices['wheel_on_right'] == slice(40, 41)
