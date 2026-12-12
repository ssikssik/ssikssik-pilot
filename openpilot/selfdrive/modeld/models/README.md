## Neural networks in openpilot
To view the architecture of the ONNX networks, you can use [netron](https://netron.app/)

## DTR6 internal model

The repository includes `driving_dtr6.onnx`. The device compiles it on first use.
To reproduce it offline, download the two full ONNX files from
[comma.ai's Down To Ride release](https://github.com/commaai/openpilot/tree/8deb1bf285b5e7053dfe35c0ef7bc4a492fda364/selfdrive/modeld/models).
Run this command at the repository root with the ONNX Python package installed.

```sh
python3 tools/modeld/build_dtr6.py driving_vision.onnx driving_policy.onnx openpilot/selfdrive/modeld/models/driving_dtr6.onnx
```

The builder verifies both source hashes before reading their metadata.
The policy receives the current vision features and 24 previous samples.
It takes speed and steering delay as inputs and ranks five possible trajectories.
The CD210 traffic light comparison model stays off when DTR6 is selected.
