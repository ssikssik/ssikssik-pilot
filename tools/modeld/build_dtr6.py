#!/usr/bin/env python3
"""Join the two pinned comma DTR6 ONNX files offline. No new runtime on the device."""
import argparse
import base64
import hashlib
from pathlib import Path
import pickle

import onnx
from onnx import TensorProto as T, helper as h

# commaai/openpilot 8deb1bf285b5e7053dfe35c0ef7bc4a492fda364, also
# sunnypilot DTRV6 ref a6cf39c07a67dbc346af03010093fe4788c402d0.
VISION = 'c824f68646a3b94f117f01c70dc8316fb466e05fbd42ccdba440b8a8dc86914b'
POLICY = '1af87c38492444521632a0e75839b5684ee46bf255b3474773784bffb9fe4f57'


def source(path, digest, prefix):
  data = path.read_bytes()
  if hashlib.sha256(data).hexdigest() != digest:
    raise ValueError(f'Incorrect DTR6 source: {path}')
  model = onnx.load_model_from_string(data)
  meta = {v.key: v.value for v in model.metadata_props}
  # Only decode metadata after verifying the exact upstream bytes.
  slices = pickle.loads(base64.b64decode(meta['output_slices']))
  slices.pop('pad')
  return onnx.compose.add_prefix(model, prefix).graph, slices, meta['model_checkpoint']


def build(vision_path, policy_path):
  vision, slices, v_id = source(vision_path, VISION, 'v/')
  policy, policy_slices, p_id = source(policy_path, POLICY, 'p/')
  for key, section in policy_slices.items():
    slices[key] = slice(1536 + section.start, 1536 + section.stop)

  # Keep the native temporal queues. The policy sees 24 past features plus
  # the current vision output. The upstream curvature feedback input is zero.
  inputs = [
    h.make_tensor_value_info('img', T.UINT8, [1, 12, 128, 256]),
    h.make_tensor_value_info('big_img', T.UINT8, [1, 12, 128, 256]),
    h.make_tensor_value_info('desire_pulse', T.FLOAT16, [1, 25, 8]),
    h.make_tensor_value_info('traffic_convention', T.FLOAT16, [1, 2]),
    h.make_tensor_value_info('lateral_control_params', T.FLOAT16, [1, 2]),
    h.make_tensor_value_info('features_buffer', T.FLOAT16, [1, 24, 512]),
  ]
  names = {'v/img': 'img', 'v/big_img': 'big_img', 'p/desire': 'desire_pulse',
           'p/traffic_convention': 'traffic_convention', 'p/lateral_control_params': 'lateral_control_params'}
  for graph in (vision, policy):
    for node in graph.node:
      for i, name in enumerate(node.input):
        if name in names:
          node.input[i] = names[name]

  hidden = slices['hidden_state']
  initializers = [
    *vision.initializer, *policy.initializer,
    h.make_tensor('start', T.INT64, [1], [hidden.start]),
    h.make_tensor('end', T.INT64, [1], [hidden.stop]),
    h.make_tensor('axis', T.INT64, [1], [1]),
    h.make_tensor('p/prev_desired_curv', T.FLOAT16, [1, 25, 1], [0.] * 25),
  ]
  nodes = [
    *vision.node,
    h.make_node('Slice', ['v/outputs', 'start', 'end', 'axis'], ['hidden']),
    h.make_node('Unsqueeze', ['hidden', 'axis'], ['current_hidden']),
    h.make_node('Concat', ['features_buffer', 'current_hidden'], ['p/features_buffer'], axis=1),
    *policy.node,
    h.make_node('Concat', ['v/outputs', 'p/outputs'], ['outputs'], axis=1),
  ]
  graph = h.make_graph(nodes, 'DTR6', inputs, [h.make_tensor_value_info('outputs', T.FLOAT16, [1, 6504])], initializers)
  combined = h.make_model(graph, ir_version=8, opset_imports=[h.make_opsetid('', 17)])
  h.set_model_props(combined, {'model_checkpoint': f'{v_id}+{p_id}',
                              'output_slices': base64.b64encode(pickle.dumps(slices, protocol=4)).decode()})
  onnx.checker.check_model(combined)
  return combined


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('vision', type=Path)
  parser.add_argument('policy', type=Path)
  parser.add_argument('output', type=Path)
  args = parser.parse_args()
  args.output.write_bytes(build(args.vision, args.policy).SerializeToString(deterministic=True))
