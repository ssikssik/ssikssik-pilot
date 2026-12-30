# ssikssik Web User Guide

For Android device discovery and the ChatGPT voice setting assistant, see the [ssikssik Assist guide](ssikssik-assist.md). Live setting reads and changes require both local device permission and ChatGPT connection authorization.

[한국어](../ko/ssikssik-web.md)

ssikssik Web is a local web interface for viewing and managing ssikssik pilot from a phone, tablet, or PC connected to the same network as the device. It provides driving status, settings, logs, updates, and diagnostic tools.

> [!WARNING]
> Do not operate ssikssik Web while driving. Change settings, select logs, enter terminal commands, and run tools only after parking safely.

## Connecting

1. Connect the ssikssik pilot device and your browser device to the same Wi-Fi network or hotspot.
2. Find the ssikssik pilot device IP address.
3. Open `http://device-IP:7000` in the browser.

Example: `http://192.168.0.25:7000`

Select the white carrot icon on the device to show a large QR code for its current address. On C3, use the bottom-left button; on C4, use the bottom status-icon row. Scan it with a phone on the same network to connect. If the device IP changes while the QR screen is open, both the QR code and displayed address update automatically. Long addresses scale to fit instead of being shortened. The last QR refresh time appears below the address as numeric `HH:MM:SS`, with the 30-second auto-close countdown on the right. Tap the QR screen to close it, or leave it open and it closes when the countdown reaches zero.

ssikssik Web is a local device-management interface. Do not expose it directly to the internet or give its address, a remote-support link, or terminal access to an untrusted person.

## Pages at a glance

Navigation may appear as a left rail on a wide display or a bottom bar on a portrait phone.

| Page | Main purpose |
|---|---|
| Drive | Live road video, HUD and driving data, screen-recording control, and recorded-log replay |
| Settings | ssikssik pilot and device settings, search, favorites, profiles, and change history |
| Tools | Vehicle and language selection, web layout, Git management, backup/restore, and system actions |
| Logs | Dashcam routes, playback, analysis and upload, plus screen-recording playback and download |
| Terminal | Device terminal and time-limited remote-support sessions |

Some controls or content may be absent depending on device type, driving state, branch, and browser capabilities.

## Drive page

The Drive page displays live video and driving state. Its usual layout contains road video and an auxiliary information area. Use `Tools > Web Settings` to adjust split direction, visible areas, and content.

### Live video and HUD

With `SsikssikVisionEnabled` on, you can start the web camera view while the external HUD is enabled. Simultaneous video use may increase device load; if video stutters, stop the web camera view and compare.

- Select `Start Drive Vision` to begin connecting to the camera stream.
- The HUD may show vehicle speed, set speed, speed limit, following gap, lead vehicle, and driving alerts.
- Enable or disable AR in `Tools > Web Settings`.
- If another browser owns the video stream, the page may say that it is in use elsewhere. Select `Use here` only when you intend to move the stream to the current browser.
- A parked device or unavailable camera/driving data produces a waiting state instead of live video.

The web video and HUD are reference displays. Always prioritize the vehicle's actual warnings and the road ahead.

The following-distance bar and its 25 m label show the current dynamically adjusted following target. This differs from measured lead distance and is hidden without a valid lead. See [following-gap settings](cruise-gap.md#following-gap).

### AR display and diagnostics

- Enabling **Show AR** in `Tools > Web Settings` overlays ssikssik Navi driving guidance on the ssikssik Vision video and requests additional real-time pose and position data only while it is enabled.
- **AR debug** shows sign, anchor, and draw counts plus the current blocking reason, and can copy or save its diagnostic history.
- The replay event timeline distinguishes recorded ssikssik Navi connection changes, current and next maneuvers, lane guidance, road-safety alerts, average-speed zones, traffic signals, and intersection guidance.

### Layout

`Tools > Web Settings > Layout` controls:

- horizontal or vertical split;
- split view, Area 1 full screen, or Area 2 full screen;
- road video or another supported content type in each area; and
- swapping the two areas.

A fresh install starts with **Area 1 full screen** in both orientations: Area 1 is **ssikssik Vision** and Area 2 is **ssikssik Navi**, so the Drive page shows ssikssik Vision full screen. Switching to Split divides landscape 70% / 30% and portrait 50% / 50%.

**Default** restores both orientations to **Area 1 full screen** with Area 1 ssikssik Vision and Area 2 ssikssik Navi.

Unavailable content reports waiting, recovering, unavailable, or unsupported. Changing the web layout does not change vehicle-control behavior.

### Starting and stopping a screen recording

The `Record` button on the Drive page toggles the device `ScreenRecord` state.

1. Select `Record` to start.
2. Confirm that a `REC` badge appears on the Drive navigation button.
3. Select `Record` again after capturing the required behavior.
4. Open `Logs > Screen Record` to play or download the saved file.

A screen recording helps explain what was visible, but it does not replace the raw driving log required for vehicle-control analysis. Use [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for abnormal driving behavior.

### Replaying a recorded drive

From `Logs > Dashcam`, open a segment menu and select `Replay` to display the saved road video with recorded driving data on the Drive page. Previous/next segment navigation, playback speed, HUD, events, graphs, sensor views, and raw-log analysis depend on the data stored in that segment and browser support.

Recorded replay may stop automatically when real driving begins.

## Settings page

The Settings page is divided into `Device` and `ssikssik pilot` tabs.

- Select a group, then an item, to change its value.
- Search by setting name or description.
- Long-press a setting to add or remove it from Favorites.
- Profiles save a group of values and allow selected values to be applied later.
- A setting detail page can show popular values, recent change history, and a verified Wiki guide.
- Risky settings display a warning, and some settings take effect only after reboot.
- Resetting defaults changes many values; make a backup first.

### Network settings

Open **Settings → Device → Network** to change the following.

- **Enable Tethering**: turns the comma hotspot on or off. Turning it on disconnects the current Wi-Fi. Connect your phone to the hotspot shown on the page, then open `http://192.168.43.1:7000`.
- **Tethering Password**: saves a new password. The current password is not shown on the web. The edit box on the device screen may show the old password until a reboot.
- **Enable Cellular**: turning it off disconnects SIM data. It stays off after a reboot, although a brief connection right after startup is possible. Without Wi-Fi, the comma loses internet and remote access; turn it back on from the comma screen or over the same Wi-Fi. It is on by default and is not available on C3.
- **Monthly Cellular Limit**: disconnects SIM data when this month's LTE usage reaches the set number of GB.
  - Blank or 0 means no limit. This is the default. Decimals such as `1.5` are allowed.
  - Counting restarts on the 1st of each month (Korean time) and data reconnects automatically. Raising or removing the limit also reconnects it.
  - Once the limit is reached, the comma has no internet or remote access without Wi-Fi. Change the limit from the comma screen or over the same Wi-Fi.
  - Usage is checked about every 5 seconds, so it can go slightly over. Your carrier may count differently, so leave some margin below your plan. Counting works as described in [LTE usage in the inbox](#sms-messages).
  - Not available on C3.
- **Enable Roaming**, **APN Setting**, **Cellular Metered**: apply to the SIM installed in the comma. Leave the APN blank for automatic. The device screen shows them unless a prime SIM plan is active, including on devices not paired with a comma account.
- **Hidden Network**: enter a name and password to connect. If it fails, the previous Wi-Fi is restored.

Changing tethering or a hidden network can briefly disconnect this page. Reconnect your phone to the same network as the comma.

See [Understanding Settings](settings.md) for ranges, units, and a safe tuning order.

## Tools page

Tools contains management actions that can immediately change device or repository state.
Manage `ONNX Lane and BSD Detection` in **Settings → Driving → Steering → ONNX Lane & BSD**, not through a Tools shortcut.

### Jetson Wi-Fi sharing

1. With the ignition off or the car stationary in Park, connect the Jetson via USB. Connect comma to the WPA2/WPA3 Personal network you want to share.
2. Enable **Jetlink USB** in **Settings → Device → Device Info**. Open **Device → Network** and choose **Find Jetson** under **Jetson Wi-Fi sharing**.
3. Check the connected Jetson's fingerprint before choosing **Trust and share**. While parked, comma shares its current network with the trusted Jetson over USB. You do not need to enter a password in the browser.

**Sync now** sends the current network again. **Wi-Fi details sent** confirms that the Jetson accepted the request. Check the Jetson for actual network connectivity.
**Stop sharing** revokes trust and leaves saved networks on the Jetson. To switch devices, stop sharing and find the new Jetson.

### Jetson connection, IP and temperature

After Jetson integration, the **Tools → eGPU status card** in `carrot-wip` also
shows a connected Jetson's IP, temperature and current connection/error state,
even without a previous eGPU connection. Open ssikssik Web using the comma IP;
the Jetson IP displayed inside the card is its management address. Expired
temperature/address readings are not presented as current values.

A healthy idle installation using the internal model without Jetson is distinct
from active inference losing its connection, a real error or excessive heat.
Do not suppress real faults to clear a warning. The eGPU model compilation button
is unavailable for a Jetson-only installation.

Jetson runtimes with automatic power setup select the board's installed NVIDIA
`MAXN_SUPER` profile at startup and configure its clocks. Power-mode selection
is automatic. A missing-profile or firmware-clock-limit message on the status
card calls for checking image and board boot-firmware compatibility. If the
message requests a reboot, fully reboot Jetson while parked. Setup results and
available profiles are also recorded in the route log.
`Non-Super boot firmware` indicates that the board is running a regular-mode
boot configuration. Check the Super boot configuration. GitPull on existing
images updates power-mode selection. Initial model preparation also takes time
to build the recipient's TensorRT engine.

The `v0.6.0-super-auto-preview` checks the Orin Nano 8GB developer kit
on SD startup. When needed, it stages the included NVIDIA 36.4.7 Super capsule
and automatically reboots. The next boot verifies firmware status, Super identity
and GPU clocks before model preparation. Keep power connected throughout the
firmware update. The USB boot screen reports failures, and DATA retains installation progress.
Boards unable to boot a JetPack 6.x SD require NVIDIA's prerequisite firmware
upgrade. Physical firmware installation and boot remain unverified for this preview.
See the [automatic firmware SD download and validation scope](https://github.com/ajouatom/openpilot/releases/tag/jetson-super-auto-sd-20261112).

Download the installer ZIP from the release above, extract it fully, and run 01,
then 02. Image preparation and the USB-C fix are automatic. Wi-Fi settings come from the connected
comma, so changing its SSID/password does not require removing the SD card.
The existing P-gear summary display remains intentional. See the guide's preview
notice for physical validation limits of each installation path.

### Quick actions

- `Car Select`: choose the vehicle maker and model.
- For the 2026 electric Staria, select `Hyundai Staria EV 2026`. Its accelerator and gear decoding differs from `Hyundai Staria 2023`; an existing selection is not migrated automatically. Reboot after selecting it, then check gear/pedal indications and CAN errors while parked.
- `Language`: change the ssikssik Web language.
- `Web Settings`: configure the Drive layout, video, HUD, AR, and other web-only display options.
- `Info`: view and copy the device type, branch, commit, identifiers, and network information.

### SMS messages

Open **Tools → Device → SMS messages** to view messages stored on the modem and SIM, newest first. The inbox is available with the ignition on, including while the vehicle is moving. Choose **Refresh** to check for new messages. Viewing the inbox may mark messages as read. Drivers should park safely before reading messages.

**LTE usage this month** adds bytes received and sent through the device modem. Counting continues with the web page closed and excludes Wi-Fi and USB traffic. The display updates about every five seconds. The total resets at midnight Korea Standard Time on the first day of each month. One GB equals one billion bytes.

Usage before the displayed start date is excluded. Abrupt power loss or a modem reconnect can leave some traffic uncounted. The total can differ from carrier billing and stays with the device if you change SIMs.

With the ignition on, the inbox is read-only. Turn the ignition off to compose or reply, check the SIM phone number or edit forwarding settings. Turning the ignition on while editing clears unsaved input and returns you to the inbox.

Choose **New message** or **Reply** and confirm the number and text. Each send is one SMS of up to 70 UTF-16 code units. Carrier charges may apply. Network acceptance does not confirm delivery. The app does not retry an uncertain send automatically.

Anyone with web access can read SMS including verification codes and send messages without a separate sign-in. Restrict access to trusted devices. Closing the dialog or hiding the page clears its contents.

Select **Show SIM phone number** to display your line number for 15 seconds. Tap again to hide it immediately. If the SIM has no number or the modem does not support the query, the screen shows that the number is unavailable. The lookup does not save the number in settings.

#### Forward data alerts

Open **SMS messages → Forward data alerts**. Check the sender number shown in the carrier message (initial value 114), enter a Korean mobile number starting with 010 and choose **Save and enable**. Forwarding starts disabled. Saving or changing a rule excludes existing messages. **Turn off forwarding** clears the numbers and processing history.

- While the device is powered, automatic forwarding continues on the road and with the web page closed. It checks storage counts about once a second, processing changes immediately and rescanning about every 15 seconds even if counts stay constant. A busy modem or poor service can delay forwarding. Polling may mark other messages as read.
- Matching uses the specified sender and Korean keywords for usage, remaining data or depletion, excluding verification and payment terms. Keyword matching can miss or misclassify notices. MMS, incomplete messages and concatenations over ten parts are excluded.
- Original text is forwarded unchanged. Long alerts can incur multiple SMS charges. Settings show the last four digits and the latest submission status. Uncertain submissions are never automatically retried. Anyone with web access can change the destination.

### Bluetooth connections and the OBD2 dongle

In **Tools → Bluetooth** (Bluetooth connections) choose a use for each device: a Bluetooth remote or the OBD2 dongle.

- Plug a Bluetooth ELM327 dongle into the OBD port and close the phone app. The dongle accepts one device at a time.
- Stationary with cruise off, scan and press `Use as OBD2 dongle`. A BLE dongle needs no pairing.
  A dongle that asked your phone for a PIN uses `Use as OBD2 dongle (PIN pairing)`.
- On C4, select the dongle and enable OBD logging (`ObdBleDongle`) in Device Hardware. Turn off this setting to stop logging.
- It connects only while driving. With the ignition off it releases the dongle so the phone app can connect again.
- Values are logged as `obdData` and only displayed. They are never used for vehicle control.
- C4 side column: on EVs pack voltage, power, BMS limit, battery temperature and the tires; on other cars the tires only.
  While connected, the first tap names each value for 5 seconds.
- The ssikssik Web drive view tire badge prefers the dongle's values and falls back to the car's TPMS after 5 seconds without data.
- **Tools → OBD diagnostics (beta)** shows live readings, cell voltages, ECU data, trouble codes and module identification. Clearing codes on supported modules requires a standstill in Park and a backup of the existing codes.

### Driver camera video

When driver camera recording has produced a file, select `dcamera` in the segment menu to download it individually. Range archives exclude this video.

### Git Commands

With the ignition off, tap **New commits** to see each title, date, short commit ID and message before selecting **Get**. Expand long descriptions with **View message**.
When the device lacks the new commits, the browser checks the public GitHub history for `main` or `ssikssik-rust`. It reuses the result for the same revisions while the page stays open. Previewing changes does not download Git files to the device.
On Rust, commits newer than the latest available build may show **Build pending**. You can get them only after the GitHub build finishes. If GitHub is unavailable or the browser cannot verify the range, the screen shows **New update available**.

With ignition on, **Get** saves Git files separately and shows the number of new commits. Only a passenger should use this while driving.
After confirming the warning dialog, **Apply and reboot** can apply the update and reboot even while driving. Rebooting immediately disengages steering and longitudinal assistance. The device will not reboot if verification or merging fails.
The Rust runtime package is downloaded and verified during application. If the selected build is unavailable, the device will not reboot.
**Later** leaves the download unapplied. Select **Get** again to reuse Git files for the same version.
With ignition off, **Get** applies the update and offers a separate reboot choice.
Previous automatic download and reboot preferences are inactive, and background automatic updates run only with ignition off. Repeated failures increase the wait between background checks. Tap **Retry** in **What's in this update** to check again immediately. The download starts when you tap **Get**.

- `git pull`: fetch and integrate new commits for the current branch.
- `git sync`: synchronize with the remote branch; local work may be cleaned up.
- `git reset`: move or reset code changes to a selected reference.
- `git log`: inspect commits and choose a commit or branch.
- `change branch`: choose a local or remote branch.
- `reset repo`: forcibly reset repository remotes and branch state.

> [!CAUTION]
> `git sync`, `git reset`, and `reset repo` can discard local code changes. If you do not understand the action, do not run it. For a support request, read the current branch and commit from `Info` instead.

### User / System

- `Reset Calib`: clear camera calibration and start calibration again.
- `capture tmux`: capture the current tmux log and download it through the browser.
- `send tmux`: request a server-log upload.

CAN diagnostics are uploaded automatically only when a currently received `carState` or `radarState` from the present onroad session reports a real CAN error. A timeout left over from the previous drive is not used, and capture is delayed for five seconds after detection so the log includes the immediate aftermath. In an automatic diagnostic log, `SsikssikException can_error queued` means the upload was queued; the preceding `current onroad CAN error detected from ...` line identifies the source used for the decision.
- `install required`: check and install packages used by optional ssikssik Web features.
- `delete all videos`: delete screen recordings.
- `delete all logs`: delete stored driving logs.
- `Rebuild All`: rebuild and restart the software.
- `reboot`: reboot the device.

After deleting logs or videos, ssikssik Web cannot replay or upload them for analysis. Complete any support upload first.

### Settings backup and restore

The page provides file backup/restore, QR backup/restore, setting-value copy, and a full value view. Compare current and backup values before restoring. A backup from another vehicle or an older branch can have different meaning or recommended ranges even when parameter names match.

### System command field

The command field at the bottom of Tools accepts only server-allowlisted Git management or inspection commands and diagnostics such as `df`, `free`, and `uptime`. Output appears in the panel below it. Prefer the prepared buttons for routine device operations.

## Logs page

Logs has `Dashcam` and `Screen Record` tabs.

### Dashcam

One drive is one card. You watch the whole drive in one go instead of one-minute segments.

- **The line on a card** runs from the start of the drive to its end: green where cruise was on, blue where only steering was assisted, grey where you drove yourself. The marks above it are what came up then: red `Critical`, yellow `Warning`, purple `Hard brake`, grey for notices, with their counts below. Tap a mark or the line to play from that moment.
- The comma makes the marks by reading the drive's log (`qlog`), once, and keeps the result. It does not read logs while the car is on, not even in P; the card then says `The rest shows up once the car is off`.
- **The player** plays the whole drive in a row. Drag along the line, jump to the previous or next mark, or go 10 s back or forward. While an alert was up, its text is shown on the video. Tap an entry in the list below (on the right on a wide screen) to go there, and use the buttons above it to see one kind only.
- **`Send this scene`** uploads the complete logs of the segments that hold the 30 s before and the 30 s after the scene you are looking at, usually two.
- **`Share`** shares the same 30 s on both sides (60 s) with its driving data as a link. It works only while the car is off.
- **The drive menu (`⋮`):** `Drive summary` summarizes assisted/manual driving time, distance, speed, hard acceleration/deceleration, interventions, and warnings. `Send this whole drive` uploads all of its logs. `Download dashcam range` downloads the original files of a time range. `Show minute by minute` lists the segments with checkboxes, Select all, range selection, and `Upload selected`. In the player the menu also has the minute on screen (recorded-drive replay, log upload, and file downloads).
- The top-right Logs menu provides sorting and quick upload of the newest 2, 5, or 10 completed logs.

See [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md) for the complete problem-selection and upload procedure.

### Screen Record

The newest files appear first with name, saved time, and size. Select a row to play it or use the download button on the right to save the original. This tab displays existing recordings; start and stop recording with `Record` on the Drive page.

## Terminal page

Terminal connects to the device's `carrot-terminal` tmux session. It provides reconnect, clear display, `Ctrl+C`, arrows, Tab, and other mobile-friendly helper keys.

Terminal commands run immediately on the device and can have a much wider impact than prepared Tools actions. Do not enter a command you do not understand. If disconnected, try `Reconnect` first. `Clear` only clears the visible terminal display; it does not delete device files.

### Remote support

`Support` creates a time-limited terminal session for an external helper.

1. Enter a short symptom note.
2. Choose only the required duration—normally 15 minutes, 30 minutes, or one hour.
3. Prefer `Approve each` for command permission.
4. Send the support link and PIN only to the designated helper.
5. Read every command shown on the device and approve only what is required.
6. Select `Stop` as soon as support is complete.

Use `Allow all` or an unlimited session only if you understand the risk and will monitor the entire session. Never post the link or PIN in a public channel.

## Connection and display troubleshooting

1. Confirm that the browser and device are on the same network.
2. Check whether the device IP address changed.
3. Confirm the `http://device-IP:7000` address format.
4. Check whether a public Wi-Fi network blocks traffic between clients.
5. Refresh the page. If needed, reboot the device and wait for its services to start.
6. Include device type, vehicle, branch, commit, occurrence time, and exact error text in a support request.

If only video is missing, check whether another browser owns the stream, whether the device is ready to provide camera/driving data, and whether the browser supports the required video codec and WebRTC.

## Related guides

- [Sending Dashcam Logs for Analysis](dashcam-log-sharing.md)
- [Understanding Settings](settings.md)
- [Button settings](buttons-presets.md)
- [Speed and Deceleration](speed-deceleration.md)
- [Cruise and Following Gap](cruise-gap.md)
- [Radar Tracks and Corner Radar](radar.md)

### Driving model selection

In **Tools → Change model**, choose Scarab (1.0), CD210, Cheddar, DTR6 or K-model Nav under **Internal model**. Scarab is the default. A model marked "not in this version" is not included in the installed package and cannot be selected. The change needs no reboot.

- Prepared model: it changes shortly while stopped in Park with driving assistance off. Otherwise it applies at the next ignition-on.
- Newly chosen model: the Rust package already contains prepared models. When running on Python, comma may first compile it while the ignition is off, which can take a while. Turning the ignition on stops the compilation, keeps the current model for that drive and starts it again at the next ignition-off.
- Driving on Jetson or eGPU: it applies at the next ignition-on.
- If the screen asks for a reboot, turn the ignition off and reboot comma. A model that could not be prepared or loaded is tried again after a reboot.

After a change in Park, always-on steering stays off until the new model has run normally for five seconds.

K-model Nav uses route maps on comma and accepts turn instructions when `NavModelCommand` is enabled. The external JetLink choice stays unchanged. If the selected internal model is missing or fails to load, comma uses CD210 for that boot. Your choice is kept and tried again on the next boot.

When either Springbok option is selected or in use, the model dialog displays [Parallax](cruise-gap.md) cautions. Expand the version line to review V4.4.6 camera processing and training changes. The model can drift on highways and may fail to stop for pedestrians. The version shown comes from the software installed on comma.

DTR6 is bundled and needs no separate download. The CD210 traffic light comparison stays off with DTR6. The internal driving model runs when no external model is active and serves as a fallback after an external model failure.

Jetson and eGPU choices are independent of the internal selection. A Jetson choice queued during a drive applies on the next drive. A new Jetson model may need time to download and prepare its engine. Meanwhile the model window shows the current step (**model download → model transfer → engine build**) with a percentage and a progress bar. Models the Jetson downloads itself skip the transfer, and models already prepared load straight away. The Rust runtime offers N16 Nav (default), Flip Flop, Light speed, Light speed 2, Springbok, Cinque Terre V3, Mountain Dew (retrained) and Mountain Dew V3 (eGPU). The last three choices apply only to Chestnut and leave the JetLink selection unchanged. The next boot checks the selected precompiled PKL and downloads it if missing.

The 33 additional entries marked (SPT) are experimental sunnypilot builds for Chestnut. They are stored separately from similarly named models and leave JetLink unchanged. The selected download takes about 0.8–1.8 GB. The Rust worker checks the file and compares GPU results against the embedded test vectors before use. Failed checks block the model. Device speed and driving performance remain unverified.

**Springbok NOO v8 over JetLink V3 (experimental)**

USB parking sleep requires separate setup on a paired EV4 and a host-only Jetson. After five minutes parked in P with ignition off and all doors closed, the comma requests sleep over USB. A powered comma can wake the Jetson when a door opens. Neither operation requires Wi-Fi.

Starting with 0.9.2a, the Jetson can report its Wi-Fi or Ethernet IPv4 addresses over USB when the comma requests them while parked. “Last confirmed IP” shows the last parked reading. “Waiting for IP address” means the address report has not arrived yet. Servers on 0.9 and 0.9.1 update through 0.9.4 first.

Servers from 0.9.2a run Springbok NOO v8 r2. They use the system TensorRT on Orin NX (10.16.2.10 on JetPack 7.2.1, 11.4.1.31 on JetPack 7.2.2) to run camera, turn and curb inference in a single model. No separate service is required. Parallax runs on the comma.

1. Park, switch off the ignition and keep both devices powered. Apply the latest comma software and enable JetLink USB. The comma downloads the server 0.9.8a file that matches the JetPack version and transfers it over USB. A server update alone does not need the ignition off. It also runs while the car is fully stopped in Park with driving assistance disengaged. The Jetson model disconnects briefly and reconnects. Leaving Park during the transfer stops it until a later attempt. The **Jetson server** row in the model window shows **Downloading** and then **Sending to Jetson**, each with a percentage and a progress bar. After a failure, the comma waits at least 10 minutes before checking again. Servers running 0.5–0.8 or n16.5 first update to 0.9. Version n16.4 goes through n16.5 first. They then continue through 0.9.4 to 0.9.8a.
2. Choose **Springbok** in Jetson models. Enable **JetLink V3 · Springbok NOO v8 (experimental)** under Cruise & Gap → ssikssik Cruise. Select navigation command mode 1 for ordinary turns.
3. Connect the Jetson to the internet and restart the comma. Keep power and USB connected. The Jetson downloads about 802 MiB on first use of r2 and needs at least 12 GiB free on its data partition to build the engine. Engine compilation can take several minutes. A 120-second inference test with synthetic inputs follows installation or upgrade.
   While preparing, the jetSON card in the model window shows **Preparing NOO v8**. From server 0.9.4b it also shows the current step (**model download → engine build → inference check**) and its percentage. The percentage restarts for each step. The inference check is based on elapsed time. From 0.9.4c the engine build also counts its smaller steps, so it moves more often, but it is not proportional to the time left. The overall limit is 40 minutes. If the option turned off before the download finished, check the Jetson internet connection and enable it again. Server 0.9.4b continues from the part already received.
4. Check that the Jetson card shows **NOO v8 running**. The request and server version alone cannot confirm a connection. A reported installation or test failure while parked turns the option off and restores ordinary V3. Check connectivity and storage using the [Jetson instructions](https://github.com/ssikssik/ssikssik-jetson/tree/main/noo-v8) before enabling it again. Installation is disabled while driving.

The option defaults to off and can request navigation corrections even with cruise mode 0. Steering may change. Road behavior is unverified. The separate **Springbok NOO v8** model entry is for signed JetLink V2. eGPU runs standard Springbok.

The **Jetson models** list shows **NOO supported** or **NOO not supported** for each model. When you queue a model for the next drive, the badge follows the queued choice.
The built-in Jetson catalog includes six models that accept route maps. These are the four N16 models, **LS2 Nav v2 A0** and **LS2 Nav L10B**. LS2 Nav requires a JetLink V3 server with N16 support. The comma downloads the model and transfers it to the Jetson over USB. On eGPU, only N16 Nav accepts route maps. The label does not establish current route validity or driving performance.

The old Jetson MD v3 remains retired. Flip Flop uses the official ONNX replaced on 2026-10-24; its hash differs from the historical MD v3 ONNX.

The list is maintained by
the developers; user hide, delete and restore controls are not available. Catalog updates
arrive through Git Pull. Retired choices disappear from the list and their unused files
are cleaned up automatically while offroad. A running retired model remains protected
until the next boot selects the default and delivery switches the installed active model.
Jetson cleanup waits for an offroad connection and preserves an ONNX used by any available
model. Only the selected model is loaded into GPU memory.

A USB-connected Jetson Orin has its own **Jetson Orin USB · reconnect after parking** choice in the same
window: Existing connection, N16 Nav, or N16 KR v8 (trial). Choose while parked and plug the USB cable in
again to apply it. While driving, if the Jetson holds a different model, the comma does not connect and drives
on the internal model. N16 KR v8 needs its engine already prepared in the Jetson cache and the v8 host runtime;
the comma does not download or send it. "Sent to Jetlink host" shows the choice; the connection card below
shows the model the Jetson actually loaded (checked by hash). Before the reconnect the choice reads
"waiting for reconnect".

#### Jetson JetPack update (experimental)

The **JetPack** row in the model window updates the Jetson from JetPack 7.2.1 to 7.2.2 without SSH or a PC. The button appears when the Jetson runs server 0.9.4e or later.

1. Stop in Park and disengage driving assistance. Free at least 10 GB of Jetson storage. Either the Jetson or the comma must be online.
2. Press **Update to 7.2.2** and read the notice.
3. The Jetson downloads the packages, installs them and restarts. It then installs the server for JetPack 7.2.2. The same row shows the current step and percentage.
4. Keep the Jetson powered until **Up to date** appears. Model engines are built again afterwards.

With server 0.9.8, a Jetson on JetPack 7.2.2 removes the unused TensorRT 10 by itself. This happens when its server next starts after a TensorRT 11 model engine was loaded. TensorRT 10 stays if another program needs it.

From server 0.9.6, a Jetson that cannot reach the update servers **downloads through the comma's internet over USB**.

- On Wi-Fi, the comma starts automatically.
- On LTE, the size is shown and the update waits. Press **Download over LTE** to continue. Press **Don't download** to stop without using LTE. You can press the update button again later. It is also cancelled after 10 minutes without a press. Package lists of a few tens of MB are downloaded first to calculate the size.
- Stay in Park while the comma's internet is used. Driving off pauses the download until the next stop. After more than 10 minutes away it is cancelled. Pressing the button again continues with the files already received.
- Only the GitHub, NVIDIA and Ubuntu update servers can be reached. Other Jetson traffic never uses this connection.

Installation and restart begin only in Park. If you drive off during a download over the Jetson's own connection, the files are kept and the update continues at the next stop. The comma uses its internal model during installation and restart.

> **Caution:** The comma cannot go back to the previous version. If the Jetson does not boot after the update, it must be reinstalled from a PC. The NVIDIA package upgrade was checked only in a virtual machine. Firmware update and boot on a real Jetson are untested. For boards other than the NVIDIA developer kit, first check that the manufacturer supports JetPack 7.2.2.
