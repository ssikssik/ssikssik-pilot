# Parallax V4.4.6 for ssikssik Cruise

The [Korean guide](../../../../docs/carrot_parallax_guide.ko.md) covers setup, automatic sections and the onroad indicators. The two JetLink protocols run the same Parallax head in different places.

The comma runs [upstream V4.4.6](https://github.com/commaai/openpilot/commit/b03bf96210). It was trained on 143 drives through 2026-12-28 plus two rounds of simulator practice (1,287 drives at 598 places and 657 drives at 587 places), then continued for 500 more steps (1,904 total) on the same practice. JetLink V3 reads a wider view of the road without using driver camera images. The model may start early at red lights and may not change lanes with the blinker on; exits and U-turns still fail. CarrotPilot’s signed V2 packages still contain [V4.2.14](https://github.com/commaai/openpilot/commit/3b8ffce9ffd4634b9474bbe4ced3de23a582bdd4). Their capability names and weight hash stay in `jetlink/parallax_wire.py`, and `modelV2.parallaxHead` reports the version that ran. Upstream’s change to `curve_speed.py` is not included. ssikssik runs Parallax without a map. NOO v8 keeps its separate route input. The model may change lanes or turn unexpectedly and may take an exit from the wrong lane. ssikssik does not issue blinker or reverse requests. Training uses a warm start for Big features and a request loss weight of 0.1 in both stages. Assisted driving is excluded from the personal dataset. The long-standstill rule applies only to personal training. US samples account for half of the fleet data in base training. The opt-in NOO study still evaluates V4.2.7 separately. The vision ONNX, feature layout and control eligibility are unchanged. Update both devices together. The standard and NOO v8 packages require `carrot_parallax_v4214_bsd` and `carrot_springbock_noo_v8_px4214_bsd`, respectively. The 2,214 floats in the reply include 144 scene values. Watch for running wide in fast bends, moving over less than a driver would, unrequested turns, highway lane drift and failure to stop for pedestrians.

## Map input

The upstream Navigation Alpha encoder uses the car’s GPS position and course, including when no destination is set. It takes three 256×256 channels and 45 values, including seven for joining a route. It produces a 192-value feature. The JetLink interface has no Navigation Alpha source or switch. Both hosts pass no map to the head, which skips the map term entirely. Do not substitute the NOO v8 raster or a vector of zeros. The optional encoder is covered by the upstream training fixtures.

## Policy source

Use the [commaai/openpilot parallax branch](https://github.com/commaai/openpilot/tree/parallax/openpilot/selfdrive/modeld/parallax/heads) for policy updates. Pin a reviewed commit and copy `parallax_v4.npz`, `parallax_v4.json` and `model_card.json` from that same commit. Check the upstream head and context changes before updating the Python and Rust paths. Regenerate the Rust test vectors with the NumPy head, and test the V2 handshake separately from local V3 inference.

## Missing camera frames

The [source frame fix](https://github.com/commaai/openpilot/commit/0417b2f2582d4ea9cbafdf45c918433bc19414ed) keeps the ID and timestamp of the most recent real input across a gap within the configured limit. A context that bridges two missing frames now uses the real frame before the gap for its history. Both Jetson hosts still bridge at most one missing frame. With two consecutive frames missing, they reset the context and warm up again. The model weights and USB format are unchanged.

| Connection | Jetson | comma |
|---|---|---|
| ssikssik JetLink V3 | Runs the existing Parallax camera engine and returns 22,040 floats for `WANT_HIDDEN` | Runs V4.4.6 locally, including history, sensor inputs, control candidates and scene geometry |
| Signed JetLink V2 | Runs the camera engine and V4.2.14 policy and returns 2,214 floats | Prepares inputs, checks freshness and publishes the action and scene |
| Signed JetLink V2 with Springbok NOO v8 | Also runs the signed turn and curb engines | Supplies navigation inputs and computes the steering corrections |

## Model selection

While parked, choose Springbok on Jetson and select `SsikssikCruiseMode` 1, 2 or 3. The effective name is **Springbok + Parallax V4.4.6** on V3 and **Springbok + Parallax V4.2.14** on V2. Mode 0 stops policy requests. Restart both devices after changing the boot profile and wait for the selected model to become ready.

V3 reuses the pinned Parallax camera ONNX and its compatible engine. Updating the local head alone requires no Jetson server replacement or engine rebuild. Ordinary Springbok uses a different graph without the necessary intermediate features. The V2 NOO v8 entry requires its own signed release. The opt-in V3 path requires JetlinkOrinNooV8, Springbok and a host that echoes the exact camera SHA under ssikssik_noo_v8 after checking the helper. V3 carries 64 float controls and 65,536 map bytes. Its reply carries the unmodified 22,040 camera outputs followed by 166 corrected lateral channels. Only the local model parser and NOO readouts see the corrected channels. The Parallax head keeps the original row. A failed or late response invalidates the session.

V2 verifies the selected release at boot. The pins in [parallax.json](../model_catalog/parallax.json) describe the camera graph. A matching camera hash alone cannot identify the policy. Both peers must negotiate the appropriate capability.

- Standard Parallax uses `carrot_parallax_v4214_bsd`.
- Springbok NOO v8 uses `carrot_springbock_noo_v8_px4214_bsd` and requires the matching signed server bundle.

## Inputs and outputs

The head reads the previous real camera frame, blinker and blind spot history, side strips and optional audio. The head masks normalized motion inputs, while speed and curvature still participate in input checks. It ignores Big's plan and lane columns. Sixteen historical grids are sampled every eight frames relative to the source frame. A missing grid is masked. The PCA projection in `heads/parallax_v4.npz` is column-major. Shared occupancy statistics come from `heads/parallax_v2.npz`.

The comma extracts two calibrated 80×80 wide-camera luma strips and up to 1.6 seconds of masked log-mel features. V3 processes them locally. V2 sends the features and side strips with the motion sample over USB. This path sends no raw audio or driver-camera frames. Missing or fully masked audio contributes zero. Set `CARROT_PARALLAX_AUDIO=0` before modeld starts to disable the microphone input.

The standard V2 request adds 8,475 motion and sensor floats to the 12 controls. NOO v8 extends that request with speed, route, commands and optional packed map pixels. The compact reply contains 2,066 stock floats, four action fields (mode, acceleration, curvature and stop) and 144 display values for lane lines, road edges and leads, with no horn probabilities. The display fields are published separately in `modelV2.parallaxScene`. Planners retain the stock geometry. The head's time and distance plans, blinker and reverse predictions stay local to the policy.

## Side net

V4.4.6 reads a calibrated 80×304 wide road picture at the source frame, 0.5 s earlier and 0.2 s earlier. Missing earlier pictures are black. Older slots still use the two strips. The local head uses the upstream missing-camera path for the optional cabin input. No cabin stream is opened for Parallax. Upstream runs it on the comma GPU. Here driver monitoring and the camera warp keep the GPU, so `vision/sidenet.py` runs NumPy in a separate process on cores 0–3 with ordinary priority. The Rust build runs it in a worker thread of `jetlinkd-rs` with the same placement. The answer for one frame is read in the next, which is the frame the head forecasts from. A late answer is reused for up to four frames. After that the head runs without a side view. A failed Python process is started again once.

The strips are resampled with the integer steps used in training. The answer time on a comma has not been measured.

## Reality View

On JetLink V3 the camera reply also feeds an optional driving screen. See [reality/README.md](reality/README.md).

## Eligibility and offline checks

A valid passive sample advances history without emitting a control candidate. Missing or stale input resets the stream. The first forecast needs 31 observations. A single skipped frame can be bridged without replaying its command. The existing JetLink deadlines still apply.

In mode 3, the selected section is echoed in the action. Controls reject stale or mismatched sections. Turns, signal stops and eligible crossings can request steering. Curves and stationary leads allow only a bounded reduction of the normal longitudinal controller output. They cannot request steering or a stop.

Use the [V3 integration tests](../../ssikssik/tests/test_ssikssik_jetlink_parallax.py), [head fixtures](../tests/test_parallax_v4.py) and [mode 3 tests](../../car/tests/test_parallax_auto.py). Offline checks do not establish device timing or road performance.

## Offline camera build

The exporter checks the Springbok source digest, checkpoint, projection and intermediate tensor shapes. It appends four padding values after the 18,452 public outputs, then 3,072 projected features and 512 summary values. The recurrent outputs stay unchanged.

From a clean checkout with ONNX 1.23.2, run the following on a development bench.

~~~sh
python -m openpilot.selfdrive.modeld.parallax.vision.export spring.onnx parallax.onnx
python tools/jetlink/build_host_bundle.py host.tar.gz --local-experiment --model-spec openpilot/selfdrive/modeld/model_catalog/parallax.json
python tools/jetlink/prepare_local_experiment.py --model parallax.onnx --bundle host.tar.gz --output package
~~~

The local experiment requires a matching root-registered test profile. Production V2 uses a verified signed release. The local experiment does not supply the signed NOO v8 engines.
