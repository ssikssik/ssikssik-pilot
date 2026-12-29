# Reality View

A small net draws the street around the car from behind and above, using what the driving model sees. It is only a picture: nothing here steers or brakes. The files come from the [upstream parallax branch](https://github.com/commaai/openpilot/tree/17644ab015/openpilot/selfdrive/modeld/parallax/reality).

The setting is `RealityView`, off by default, comma four only. It needs JetLink V3 with Parallax, whose reply carries the vision features. The signed V2 packages do not send them, so the usual driving screen stays.

- `modeld` copies the vision features of each frame to shared memory (`memory.py`) after the driving output is sent.
- `realityviewd.py` is a process of its own with ordinary scheduling, nice 15, cores 0–3 and the last place in the graphics chip's queue. It stays out of the first 4 ms of each of modeld's frames. It loads nothing until features arrive, and waits when they stop. When it fails, or less than 200 MB of memory is free, it ends until the next drive and the screen shows the usual layout.
- A picture shows the car where it was 1.6 s ago, and the screen shows it about 1.8 s behind, moving the street between pictures with `cameraOdometry` and finger swipes. By then the street there has been seen from closer by.
- The screen (`selfdrive/ui/mici/onroad/reality_view.py`) draws the planned path of the same moment over the picture, fading by distance along the path so turns stay visible beside and behind the car. While engaged it is green, and yellow, orange and red where the plan slows down.

## Programs

`programs_KEY.pkl.zst` holds the net compiled for the Adreno 630. `KEY` (`programs.py`) covers `net.py`, `lens.py`, `pose.py`, `view.npz`, the settings and the bundled tinygrad 9ae5c0bd. Keep those files byte for byte as upstream has them. After a change they no longer fit and there is no view. Nothing is compiled on the device: that takes about 7 minutes and much memory. `tests/test_reality.py` checks that they fit.

To update, copy these files and the programs from one upstream commit. Upstream keeps `view.npz` and the programs in Git LFS. Here they are ordinary Git blobs. `*.zst` is ignored by default, so add the new programs with `git add -f`.

## The Rust runtime

`openpilot-realityviewd` (`rust/crates/reality-view`) runs the same net without Python, from `view.bin`. That file holds the finished command streams of the official programs. After new programs run `python3 tools/reality_view/export_commands.py` to write it again, and `--check` to see that it still fits. `jetlinkd` writes the vision features, `openpilot-ui` draws the screen (`rust/crates/ui-application/src/mici/onroad/reality_view.rs`).

## Not checked here

Upstream measured about 4 pictures per second on a comma four. The load beside JetLink, driver monitoring and the other ssikssik processes has not been measured.

## Credit

The gray car in the picture was learned from "2021 Tesla Model Y" by tonielpro520,
https://sketchfab.com/3d-models/2021-tesla-model-y-59e2ead369984b1a85c800ff6cf6789d, licensed under
Creative Commons Attribution 4.0 (CC BY 4.0, https://creativecommons.org/licenses/by/4.0/).
Changes: painted gray, lamps that light up, drawn to pictures with our own light and shadow, learned by a net.
