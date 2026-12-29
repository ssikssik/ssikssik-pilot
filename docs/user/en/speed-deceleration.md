# Speed and Deceleration Settings

[한국어](../ko/speed-deceleration.md)

> [!NOTE]
> This is the canonical English user guide maintained with the `carrot-wip` code. When user-visible behavior changes, update this document together with the related code and tests.

This page explains all **speed and deceleration settings** in the current code: event targets, deceleration distance, stock-navigation CAN, road-limit adjustment, speed bumps, curve/route/model speed, and traffic-light stop adjustment.

Open **Settings → Driving → Speed & Decel** for cameras, section limits and speed bumps. **Settings → Driving → ATC · vNAVI** contains ATC settings shared by ssikssik and stock navigation, plus stock navigation options for curves, ramps and junctions.

### Speed and distance units

Turn off **Use Metric System (IsMetric)** in Device settings to show speed settings, defaults, popular values and change history in mph. Distance settings use ft, or mi for settings with a longer distance range. Numeric entry and +/− adjustments use the displayed unit. Examples explicitly labeled km/h, cm or m in descriptions retain those reference units.

Existing saved values and profiles are not migrated. Settings already interpreted in the selected speed unit, including cruise button increments, keep their numeric values with the correct label. Settings stored in fixed km/h, cm or m are converted in the editor; entries are rounded to the existing integer storage precision and the resulting value is shown. Confirming an unchanged entry does not rewrite it.

Holding cruise +/− moves to the next/previous 10 km/h boundary in metric mode or 10 mph boundary in imperial mode. Existing acceleration, minimum/maximum speed and section-control relock conditions still apply.

> [!CAUTION]
> These settings can affect desired speed and the deceleration plan. Route, speed-limit, distance, and model inputs can be missing, late, or incorrect. The driver must always monitor the road and intervene immediately.

## Five sections

1. [Speed cameras](#speed-camera)
2. [Road speed limit](#road-speed-limit)
3. [Speed bumps](#speed-bump)
4. [Curves and turns](#curve-turn)
5. [Traffic-light detection](#traffic-light)

## The lowest candidate becomes the final desired speed

The code collects several candidates and selects their minimum as `desired_speed`:

| Candidate | Representative setting/input |
|---|---|
| Camera, average-speed zone, speed bump | Safety-event input, `AutoNaviSpeed*` |
| Road limit plus offset | `AutoRoadSpeedLimitOffset` |
| Vision curve | `AutoCurveSpeedFactor`, `TurnSpeedControlMode` |
| Route turn | `MapTurnSpeedFactor`, `TurnSpeedControlMode` |
| Separate automatic turn control | `AutoTurnControl*` |

If raising one value produces no change, another source may already be lower. Check the displayed source, event type, target limit, and remaining distance together.

> [!NOTE]
> SsikssikMan and CarrotLink are not currently supported. Features requiring external route, turn-by-turn, or road input may be unavailable in a given setup; describing their internal calculations does not imply support for those former connection methods.

### Catalog defaults and initial Params can differ

| Parameter | Catalog default | Initial Params value |
|---|---:|---:|
| `AutoCurveSpeedFactor` | 100 | 120 |
| `AutoNaviSpeedCtrlEnd` | 6 | 7 |
| `MapTurnSpeedFactor` | 100 | 90 |
| `AutoRoadSpeedAdjust` | 0 | 50 |

Record the value currently shown on the device before changing anything.

<a id="speed-camera"></a>
## 1. Speed cameras

The related settings are `AutoNaviSpeedCtrlMode`, `AutoNaviSpeedCtrlEnd`, `AutoNaviRearCameraHoldDistance`, `AutoNaviSpeedDecelRate`, `AutoNaviSpeedSafetyFactor`, `AutoNaviCountDownMode`, `VehicleNaviCanControl`, `VehicleNaviSchoolZoneControl`, `VehicleNaviDecelCancel`(`VehicleNaviDecelCancelBox`, `VehicleNaviDecelCancelMobileZone`, `VehicleNaviDecelCancelBump`, `VehicleNaviDecelCancelUnknown`, `VehicleNaviDecelCancelEarlyWarning`), `VehicleNaviSectionAvgControl`, `VehicleSpeedCameraControlMode`, and `VehicleSpeedCameraDistanceTime`.

### `AutoNaviSpeedCtrlMode`

| Value | Events used for deceleration |
|---:|---|
| `0` | Disabled |
| `1` | Fixed cameras and average-speed zones |
| `2` | Mode 1 plus speed bumps |
| `3` | Mode 2 plus mobile-camera events |

The event type, limit, and distance must all be valid. An average-speed zone retains its target until the end distance; mobile-camera events are used only in mode `3`.

### Stock-navigation CAN control

When external navigation is connected, deceleration and countdowns use external navigation only. Stock cameras, bumps, sections, 30 km/h zone caps, and stock-navigation speed displays are excluded even if external navigation has no current guidance or enforcement item. After disconnection or receive timeout is detected, stock navigation becomes available again according to its settings.

**Stock navigation CAN slowdown mode** (`VehicleNaviCanControl`) chooses which upcoming speed cameras and bumps can trigger a slowdown based on distance reports from the car. This applies only when external navigation is disconnected. For example, if the car reports a bump on a side road outside your route, modes 2 and 3 ignore it.

| Value | Speed cameras | Speed bumps |
|---:|---|---|
| `0` | Off | Off |
| `1` | Any route | Any route |
| `2` | Any route | On the guided route only |
| `3` | On the guided route only | On the guided route only |

**What if the route is unknown?** With no destination, during rerouting or more than two seconds after the last route update, mode 2 excludes bumps and mode 3 excludes both cameras and bumps. This clears queued alerts that need a route match, too. A current camera warning confirmed directly by the car is handled separately by `VehicleSpeedCameraControlMode`.

**What if an empty message follows an alert?** If valid route data and an empty message arrive together, the system uses the valid data. The empty message neither cancels guidance nor restarts the two-second timer. An explicit cancellation or route change still counts.

**Vehicle support** depends on the message format in Hyundai, Kia and Genesis CAN-FD vehicles. Check that your vehicle is supported. EV4 uses these route checks for cameras and bumps. Its section average-speed support is still being verified. The PV5 still requires confirmation for current section alerts.

**Signal reference** · A route matches when guidance is active (`calculated_route=1`) and the upcoming event has the same route index as the current segment. Eight `FF` bytes in `0x4B9` indicate an empty message. The 8-byte `0x4B8` distance format confirmed on GV80 follows the same table. A current camera alert uses only a nearby camera with the same limit. If only a distant camera matches, the alert uses its own estimated distance and keeps the distant camera for later.

The Kia PV5 also holds a section speed cap after a section alert. A currently active section confirmed directly by the PV5 remains effective in `VehicleNaviCanControl` modes `1`–`3`. It retains the cap after the brief alert ends and releases it when navigation enforcement ends, on early exit, on conflicting limits, or after more than one second of signal loss.

PV5 section control does not calculate average speed or remaining distance. Restarting, losing signals, or re-enabling the setting requires a new section alert, so the cap may not resume immediately within a zone. Recorded driving validates entry, retention within the zone, and early exit; passage through the actual enforcement endpoint remains to be validated. `VehicleNaviSchoolZoneControl` remains unsupported on the PV5.

This experimental control is off by default. First verify that the displayed event type, limit, and remaining distance match the road, and disable it immediately if they do not.

### Stock-navigation camera kinds

The current stock warning (0x4A3) carries no camera kind. The kind of the preview received about 2 km ahead (0x4BE) is attached to the warning with the same limit at the same position. A warning starts about 6.1 m per km/h of the limit before its camera (about 366 m at 60 km/h), so only previews at that position match. A warning of unknown kind still decelerates as before.

| Preview kind | Navigation icon | Handling |
|---|---|---|
| Fixed speed camera | Red square | Always decelerates; no skip |
| Signal-and-speed | Traffic-light icon | Always decelerates; no skip |
| Rear speed, rear signal-and-speed | — | Always decelerates; no skip (identified by the preview's rear flag) |
| Mobile enforcement zone | Blue circle | Decelerates when `AutoNaviSpeedCtrlMode` is `3`; ignored at `2` or lower |
| Mobile-camera box | — | Decelerates; can be cancelled with the deceleration cancel request |

A warning that also carries a fixed, signal, or rear camera always decelerates, even inside a mobile zone.

### `VehicleNaviDecelCancel` (deceleration cancel request)

When enabled, while engaged and one of the kinds enabled in its details is decelerating, one press of cruise `+` or a gas tap (accelerator pressed for under 0.4 s) cancels that deceleration. The input does not raise the set speed (neither `+1` nor the gas-tap `+10`), and the cancel applies to that one camera or bump; the next one decelerates again. While disengaged, below about 18 km/h, or when that kind is not actually decelerating, `+` and the gas tap keep their normal resume/engage/set-speed roles. Fixed, signal and rear cameras, warnings without a preview and section enforcement cannot be cancelled. Off by default.

Per-kind toggles (in the setting's detail screen, on by default so turning on the master enables all):

| Key | Applies to |
|---|---|
| `VehicleNaviDecelCancelBox` | Mobile-camera box |
| `VehicleNaviDecelCancelMobileZone` | Mobile enforcement zone; matters only when `AutoNaviSpeedCtrlMode` is `3`, so zones decelerate |
| `VehicleNaviDecelCancelUnknown` | **[Experimental]** Warnings whose camera kind preview was not received or not understood. It can include signal or speed cameras that send no preview, so **off by default** and must be turned on separately from the master. Not applied at 30 km/h or below (school and senior zones) or inside a section; if a signal, rear or fixed preview is matched after the cancel, that rule applies |
| `VehicleNaviDecelCancelEarlyWarning` | **[Experimental]** For roads/cars where the warning starts earlier than 6.1 m x the limit. Grows the far end of the matching window up to 1.35x so box, fixed and mobile-zone previews are found. **Risk**: a mobile-zone preview attached to the wrong warning can, with low probability, skip a real enforcement camera when the mobile-zone cancel is on or `AutoNaviSpeedCtrlMode` is 2 or lower; always verify. Off by default |
| `VehicleNaviDecelCancelBump` | Stock-navigation speed bump. The input is used only while the bump target (from the speed-bump settings) is below the set speed, i.e. actually decelerating, and cancels the nearest bump only |

### `VehicleNaviSectionAvgControl`

When enabled, a stock-navigation section (vehicle average-speed signal present) still stays capped at the section limit × `AutoNaviSpeedSafetyFactor` (for example 117 in a 110 section at 107%). While engaged and with the cruise set speed above that cap, one press of cruise `+` or a gas tap unlocks the section. Up to the set speed is then allowed only while the average since entering the section stays at or below the section limit. Only time banked by driving slower (for example in congestion) can be spent; without it, or once it is spent, the cap applies. The bank uses the vehicle-speed (vEgo) odometer scaled to true distance (×1.015; vEgo reads about 0.6 % below GPS), and the allowance is passed back through the safety factor and the cluster/actual speed ratio so the car actually drives at it. Without banked time the cap is the same section limit × `AutoNaviSpeedSafetyFactor` as when locked, so if that is above the limit in true speed (for example 107 %), the average can exceed the limit by that much. The unlocking input does not raise the set speed (neither `+1` nor the gas-tap `+10`). A long press of cruise `-` locks the section again without changing the set speed (while unlocked, a long `-` does not do its −10 step; a short press still lowers the set speed as usual). Leaving the section resets it.

Once unlocked, no virtual camera distance is used inside the section, and the end camera decelerates to the spot limit after its preview about 2 km ahead. The average uses the vehicle odometer (`vEgo`) with no margin. In a recorded drive the navigation-displayed average was 2–3 km/h higher than this calculation, so adjust the cruise set speed yourself if needed. The section start is taken when the average-speed signal appears; experimental.

### `VehicleSpeedCameraControlMode`

This setting applies only to camera, average-speed-zone, and 30 km/h zone deceleration received over vehicle CAN. It does not affect camera information from ssikssik Navi.

| Value | Accelerator behavior |
|---:|---|
| `0` | Disable vehicle-received camera deceleration |
| `1` | Always apply deceleration regardless of accelerator input |
| `2` | Once the camera target is below vehicle speed and actual deceleration has begun, a new accelerator press overrides the current event and keeps the highest speed reached during the override as its lower bound |
| `3` | Suspend vehicle-received camera deceleration while the accelerator is pressed and resume it after release |

In mode `2`, an accelerator held from before actual deceleration begins does not pre-arm a floor. A new press during actual deceleration is treated as a request to ignore the current event, and the floor rises to the highest speed reached while accelerating. Releasing the pedal does not permit further slowing below that floor during the same event. Braking, stopping, a speed-limit or deceleration-source change, or the end of the event clears it.

On the Kia PV5, a matched camera distance remains active through brief notification pulses only while fresh stock-navigation messages continue to report the same enforcement limit. When enforcement ends, the limit changes, or either message is lost for more than one second, the current and queued camera distances are cleared.

A queued distance alone cannot trigger deceleration, including after the current camera's distance is exhausted. A new valid warning without a newly received matching distance uses the virtual distance below; an unchanged warning for a completed camera cannot restart it. PV5 route departure is not detected independently: cancellation relies on stock navigation ending or changing its enforcement state.

### `VehicleSpeedCameraDistanceTime`

When the vehicle supplies only an enforcement speed without an exact camera distance, this setting creates a virtual deceleration distance. At a 50 km/h camera, `6.0 s` produces about 300 m and `6.2 s` about 310 m. A live change is applied within about one second.

The EV4 uses the saved setting across the full range of 1.0 to 20.0 seconds. The default is 6.0 seconds. For a 90 km/h camera, 5.0 seconds gives 450 m and 6.0 seconds gives 540 m. A verified distance for the current camera takes priority.

On supported CAN-FD vehicles, this also applies when no nearby camera distance matches the current warning. A new warning or a limit change starts a fresh virtual distance, which decreases with travel. Once the distance is exhausted, the cap remains while the warning is active; the virtual distance does not repeatedly restart at its full length.

### `AutoNaviRearCameraHoldDistance`

When external navigation reports a rear speed or rear signal-and-speed camera (TMAP types `75/76`), keep the target-speed cap beyond the camera position. The default is **100 m**, the range is **0–300 m**, and the step is **10 m**. `0` disables the extra hold. Increasing the value holds farther beyond the camera; decreasing it releases sooner.

The camera position is captured within the final 50 m and then tracked by traveled distance. The hold survives guidance removal or a switch to the next camera or bump. A lower speed required by another control still takes precedence. Stopping does not consume the hold distance. The display shows the rear-camera hold and remaining distance; the countdown ends at the original camera position.

External disconnection, off-route status, a new navigation session, a traveled-distance reset, or disabling camera deceleration clears the hold. Stock CAN does not identify rear-camera types, so it uses its active warning to retain the cap without this extra distance. The configured distance does not guarantee that measurement by the actual camera has ended.

### `AutoNaviSpeedSafetyFactor`

    camera target = received limit × safety factor / 100

| Limit | Factor | Target |
|---:|---:|---:|
| 60 km/h | 100% | 60 km/h |
| 60 km/h | 105% | 63 km/h |
| 100 km/h | 95% | 95 km/h |

This does not guarantee speedometer error or any legal tolerance. A wrong input limit produces a wrong target.

### `AutoNaviSpeedCtrlEnd`

This is not time spent decelerating after an event. It creates a distance margin at the target speed:

    completion margin = target speed (m/s) × completion time (s)

At a 60 km/h target (about 16.7 m/s), 6 seconds is about 100 m and 10 seconds is about 167 m before the camera. Raising the value aims to finish slowing earlier but can hold the lower speed longer.

### `AutoNaviSpeedDecelRate`

Stock and external navigation cameras and bumps use the configured rate and completion margin directly. No fixed two-second lead or 80% rate scaling is added.

The catalog default and initial Params value are both `120`, corresponding to `1.20 m/s²`. Updating the software does not change an existing saved setting.

The stored value is multiplied by `0.01 m/s²` to calculate the approach curve for cameras and speed bumps:

| Stored value | Rate used | Perceived direction |
|---:|---:|---|
| 80 | 0.80 m/s² | Start earlier and more gently |
| 120 | 1.20 m/s² | Default |
| 200 | 2.00 m/s² | Can start closer and slow more strongly |

The important direction is: **a lower value starts deceleration earlier**. The speed ceiling follows:

    allowed_speed² = target_speed² + 2 × rate × (remaining_distance - completion_margin)

If slowing begins too late, lower this value one step. If it begins too early, raise it. Do not change `CtrlEnd` at the same time.

### `AutoNaviCountDownMode`

| Value | Countdown display |
|---:|---|
| `0` | Off |
| `1` | Turn points and speed events, excluding bumps |
| `2` | Turn points, speed events, and bumps |

The countdown uses only external-navigation distances while connected, and stock-navigation distances otherwise. Changing the connection state resets the previous countdown. It estimates seconds from distance and current speed and does not alter the deceleration calculation.

Recommended tuning order: validate event data, set the target with `SafetyFactor`, set the completion position with `CtrlEnd`, and finally tune the approach curve with `DecelRate`.

<a id="road-speed-limit"></a>
## 2. Road speed limit

### `AutoRoadSpeedLimitOffset`

With an active, valid road limit of at least 30 km/h:

    road target = road limit + offset

| Value | Meaning as a final-speed candidate |
|---:|---|
| `-1` | Do not use the limit-plus-offset candidate |
| `0` | Use the limit as received |
| `5` | Use 5 km/h above the limit |

`-1` is not a global off switch. `AutoRoadSpeedAdjust=-1` uses a negative offset as the condition for a separate safety-factor calculation.

### `AutoSpeedUptoRoadSpeedLimit`

While following a lead, cruise set speed can rise in 5 km/h steps up to:

    automatic ceiling = road limit × setting / 100

All of these must be true: automatic increase is not paused; a lead is within about 60 m; lead speed plus 5 km/h exceeds set speed; and set speed is below the ceiling. `0` disables this feature. SET/- or braking can pause it; RES/+, accelerator input, or a stopped state can release the pause.

### `AutoRoadSpeedAdjust`

> [!IMPORTANT]
> `AutoSpeedUptoRoadSpeedLimit=0` disables `-1`. Values `1–100`, which act only when the limit falls, still apply.

| Value | Behavior when the road limit changes |
|---:|---|
| `-1` | Raise to the new road target at once; lower gradually from the current speed |
| `0` | Keep the existing set speed |
| `1–99` | On a decrease only, move to a weighted value between current set speed and new limit |
| `100` | On a decrease, move directly to the new limit |

At 50%, a current set speed of 100 and new limit of 60 produces 80 km/h. This 1–100 branch uses the raw road limit, not the offset or safety factor.

For `-1`, a non-negative offset selects limit + offset; a negative offset selects limit × camera safety factor. It also follows incorrect road-limit input.

When the limit falls at `-1`, the set speed first drops to the current speed, then by 1 km/h every 0.4 seconds (about 0.7 m/s²) until it reaches the new target. If the car is already slower than the target, the target applies at once. If you raise the set speed during this time, your value stays; if you lower it, the lower of your value and the target applies. Confirming the current value with a speed button such as SET, or turning the setting off, stops it there. It pauses while the accelerator is pressed. Disengaging cruise stores the target at once, and resuming does not return to a halfway speed above it. Lead, camera and curve slowing work separately.

Where the stock navigation reports an IC or JC ramp, a lower limit does not reduce the set speed; curve control slows the car instead. For example, a set speed of 110 stays when the limit changes from 100 to 60 on a junction ramp. One second after the ramp, the current limit applies as usual. On a ramp without curves the car may accelerate up to the set speed. This requires `VehicleNaviCurveControl`, `VehicleNaviRampCurveControl` and `VehicleNaviCurveMppControl` all on, and no external navigation app providing the limit; otherwise the ramp's limit applies as well.

<a id="speed-bump"></a>
## 3. Speed bumps

Speed-bump control uses `AutoNaviSpeedBumpTime`, `AutoNaviSpeedBumpSpeed`, and `AutoNaviSpeedBumpEndDistance`. It requires `AutoNaviSpeedCtrlMode >= 2`, a bump event and distance, and a road category that the code does not treat as highway. A stock-navigation CAN bump must also satisfy the route condition selected by `VehicleNaviCanControl`. With the deceleration cancel request on (`VehicleNaviDecelCancel` + `VehicleNaviDecelCancelBump`), `+` or a gas tap during a bump deceleration cancels the nearest bump.

### `AutoNaviSpeedBumpSpeed`

This is the crossing target in km/h. Raise it to cross faster and lower it to cross more slowly. Vehicle height, suspension, and bump shape matter; an unrecognized bump is unaffected.

### `AutoNaviSpeedBumpTime`

    bump completion margin = bump target (m/s) × setting time (s)

At 36 km/h (10 m/s), 1 second aims to reach target about 10 m before the bump; 3 seconds aims for about 30 m. A larger value finishes earlier. The approach curve still uses `AutoNaviSpeedDecelRate`.

### `AutoNaviSpeedBumpEndDistance`

The speed-bump limit is released when remaining distance is at or below this setting. The stored and displayed unit is cm, so the default `200` releases the limit 2 m before the received bump position. `0` preserves the former behavior through the received point.

This does not move the bump or change its approach curve. The countdown may continue to the received position after the speed limit is removed.

**On the EV4, check the next slowdown first.** If factory navigation calls for slowing down again for another nearby bump or a left or right turn just after the bump limit ends, the system may accelerate less between the two. Increasing the release distance may have little effect in this case.

When the acceleration request falls on approach to that next slowdown, the controller can hold the existing speed adjustment for up to 0.2 seconds before easing it out. This helps prevent a brief surge. The adjustment ends when a lead vehicle or a traffic signal takes priority. The saved bump speed and release distance stay the same.

Raise the value in 10–50 cm steps only if there is no next limit and the mapped bump lies beyond the physical bump. Lower it if the vehicle begins accelerating before the actual bump.

As with a camera event, a new accelerator press after a bump signal has begun actual deceleration is treated as a request to ignore that bump. The highest speed reached while accelerating becomes the floor for the rest of the event, and the floor is cleared when the bump event ends. An accelerator held from before deceleration began does not start the override.

If there is no slowing, check mode 2+, event type 22, remaining distance, road category, and the stock-navigation route mode. For late slowing, lower `DecelRate` or raise `BumpTime`. For an incorrect crossing speed, adjust only `BumpSpeed`. If recovery starts late, check for a second bump or turn and verify the mapped position before changing `BumpEndDistance`.

<a id="curve-turn"></a>
## 4. Curves and turns

There are three distinct sources:

- **Vision curve speed** from predicted yaw rate and speed
- **Route-turn speed** from route/turn input
- **Applied model driving speed** from the model's overall desired velocity

### Stock-navigation curve, ramp and junction assistance

Shared by vehicles receiving the supported Hyundai/Kia/Genesis CAN-FD stock-navigation formats. External navigation takes priority. Curve control releases on route recalculation, expiry or loss of road information, and operates only on highways and ramps. A model name alone does not establish support.

| Setting | Behavior |
|---|---|
| `VehicleNaviCurveControl` | Main-road curve deceleration; off by default. Ramp curves have their own switch below |
| `VehicleNaviCurveMppControl` | Also permits a predicted path without a destination; default on, applies while main-road or ramp curve deceleration is on |
| `VehicleNaviRampCurveControl` | Permits ramp curves when guidance matches a confirmed nearby exit, or when one turn signal matches it once the car is on the ramp. A turn signal alone on the main road may be a lane change and does not slow the car; default on, works even when main-road curve deceleration is off |
| `VehicleNaviCurveSpeedFactor` | Target-speed scale 50–200%, default 100%; lower values lower the target |
| `VehicleNaviCurveCtrlEnd` | Completion lead time 0–10 seconds before the curve point, default 3; higher finishes earlier |
| `VehicleNaviJunctionAssist` | Separate switch, default off. Within 300 m of a junction and above 36 km/h, caps acceleration at 0.8 m/s²; the accelerator releases it |

Unknown exit direction and hazard lights exclude ramp curves. The curve minimum speed and navigation deceleration rate also apply. Other lower speed candidates remain effective even when the curve factor is increased. Junction assistance does not add lane changing or automatic overtaking.

A valid stock-navigation curve calculation may still be displayed with control off. The displayed value is not a guaranteed safe road speed.

### `AutoCurveSpeedFactor`

The code divides predicted yaw rate by velocity at the same point to obtain curvature. It divides the 1.9 m/s² reference lateral-acceleration budget by the setting ratio, so a higher factor produces a lower curve target. Predicted future velocity is not used directly as a driving-speed target.

The curve target and remaining path distance determine the speed ceiling at the current position. A distant curve permits a higher approach speed; the ceiling decreases toward the curve target as the vehicle approaches. The calculation reserves time for control response and gradual braking buildup. When consecutive fresh model paths confirm that the turn is easing, vTurn recovers promptly to the lowest ceiling from roughly the last 0.25 seconds. A tighter curve limit applies immediately; repeated frames or missing model input do not justify fast release. Actual acceleration still follows the existing acceleration and jerk limits.

The model tends to draw distant tight curves too gently, so tight curves (radius under about 77 m) more than 12 m ahead are treated as up to 25% sharper. Only the part tighter than the curve being driven now is corrected, and gentler curves keep their target. When the vision curve target is 80 km/h or less and the car is more than 3 km/h above it, slowing uses the same quicker response as speed-camera slowing. This has been checked with recorded and simulated data only, not on the road.

Slow or invalid model predictions and isolated yaw-rate spikes are excluded. Late or inaccurate curve predictions can still lead to late deceleration.

The relationship is approximately inverse-square-root: changing 100% to 120% produces about `1 / √1.2`, or 91% of the previous calculated speed. Raise it one step if curves are too fast; lower it if they are too slow.

### `AutoCurveSpeedResponse`

Response time reserved before the remaining distance to a curve. Units of 0.1 s, default 10 (1.0 s), range 5–30. Higher values lower the approach ceiling earlier for the same curve, so slowing starts sooner; the curve target itself is unchanged. The planner follows a lowered ceiling over 2–3 s, so if slowing starts only just before ramps (EV4, 2026-11-17), start testing at 20. In log replay, 20 moved the start of slowing about 0.7–0.9 s earlier on fast ramp entries, with at most 0.06% unnecessary ceiling drops on highway straights and gentle curves. Not yet road-validated.

### `AutoCurveSpeedLowerLimit`

This floor applies to vision-curve and route-turn candidates. For vision curves, it applies to the curve target before remaining distance determines the current approach ceiling. Raising it prevents those sources from selecting a lower speed, which can leave insufficient slowing for a sharp curve. It is not an automatically safe minimum.

### `TurnSpeedControlMode`

| Value | Vision curve | Route turn |
|---:|---:|---:|
| `0` | Off | Off |
| `1` | On | Off |
| `2` | On | Near the turn point |
| `3` | Off | Always included as a candidate |

In mode 2, route-turn speed enters only when turn distance is roughly between -500 m and +500 m. Mode 3 can cause unexpected slowing when route data is inaccurate.

> [!IMPORTANT]
> Mode `0` does not disable every model-derived speed function. `ApplyModelSpeed` changes cruise set speed separately.

### `MapTurnSpeedFactor`

Route-turn braking uses the remaining distance and the difference between current and target speed. Sustained bends and sharp turns with a large speed reduction allow up to two extra seconds beyond the original two seconds. This extra lead tapers near the bend to keep the low-speed hold from extending upstream. The allowance drops to zero at the target speed. It no longer copies a low speed from a fixed five-second lookahead, and there is no separate time setting. This calculation applies only to route-turn candidates, not camera, bump or stock CAN curve calculations.

Compact sharp turns also use a shorter geometry window to avoid flattening them into broad curves. For route turns, holding the accelerator overrides the limit; releasing it resumes the current route ceiling. Road-limit, camera and bump pedal-override policies remain unchanged.

Small isolated kinks are checked against heading changes over a wider section to reduce excessive slowing. Sustained curves, S-bends and U-turns are distinguished separately; this cannot identify every map error. Braking uses the remaining distance to the curve and `AutoNaviSpeedDecelRate`, with a speed-dependent forward horizon bounded to 300–800 m.

Once the curve is behind the vehicle on a straight, its old limit is not retained. With no further curve or other slowing constraint, the vehicle can accelerate toward the set speed through the existing longitudinal controller.

    route-turn candidate = route speed × factor / 100

80% lowers the received value; 100% keeps it; 120% raises it. `AutoCurveSpeedLowerLimit` is then applied as the floor. Valid supported route-speed input is required.

Route speed resamples the navigation route at 10 m and measures curvature over a 40 m chord. A 40 m chord flattens tight ramps of about 50 m radius (an EV4 45 m ramp read as 48 km/h on 2026-11-17), so the median of three 20 m readings at the same point is used when it is tighter in the same direction. The median rejects a single kinked route point; gentle curves and straights are unchanged. In log replay that ramp's route speed fell to 35–39 km/h (with `AutoNaviSpeedDecelRate` 80 and factor 100), with no unnecessary slowing at 397 route-active points above 40 km/h. Not yet checked with highway route data.

### `ApplyModelSpeed`

This is not curve-only. It applies the driving model's `desiredVelocity` to cruise set speed:

    applied model speed = desiredVelocity × abs(setting) / 100
    effective ceiling = min(applied model speed, road limit × 110%)

| Value | Current behavior |
|---:|---|
| `0` | Disabled |
| Positive | Raise set speed to the ceiling only when currently below it |
| Negative | Directly overwrite set speed with the calculated ceiling |

> [!WARNING]
> A negative value is a strong continuous overwrite, not a “deceleration only” switch. Without a valid road limit, the ceiling can become zero. Leave it at `0` unless you fully understand the input path and behavior.

For isolated tuning, start with mode 1 and `ApplyModelSpeed=0`; adjust the curve factor, then the floor, and then check route-turn control. Test `ApplyModelSpeed` separately because it changes cruise set speed.

<a id="traffic-light"></a>
## 5. Traffic-light detection

This uses the model's predicted path end and future speed changes, together with incoming signal events. It is not a simple direct camera color reader.

### `TrafficLightDetectMode`

| Value | Intended behavior | Current-code note |
|---:|---|---|
| `0` | Disabled | Detection state forced off |
| `1` | Detect stops only | Blocks automatic departure from a complete stop |
| `2` | Detect stop and go | May transition to departure on a green decision |

> [!IMPORTANT]
> While decelerating, mode `1` still has a branch that can cancel the stop plan after a green decision. It cannot be interpreted as “never use any departure judgment.”

Detection is disabled or limited in high-speed driving mode (`MyDrivingMode=4`), above roughly 20 degrees of steering angle, when the model lacks stop-path confidence, during selected strong-deceleration conditions, or when a lead is ahead of the stop target.

**Signal assistance and camera support** — On comma 3 and 3X devices with a 1928×1208 road camera, Signal Assistance modes 1 and 2 display signal colors only. This video analysis cannot request a red-light hold or deceleration. The existing traffic light detection setting remains separate.

<a id="signal-paint-stop"></a>

### Red light stop line assist (trial) `SignalPaintStop`

**Use only on a closed course.** Select it under Driving → Speed & Decel → Traffic Light. It defaults to off and persists across restarts. Backups and profiles exclude it. Switch it off before entering public roads.

- Requires openpilot longitudinal control, a calibrated 1344×760 road camera, Signal Assist 2 and traffic light detection 1 or 2. It can start while driving straight at 3.6–25 km/h with enough braking distance, no lead and no existing stop target.
- The same two red lights, a white stop line and a crosswalk beyond it must appear in at least six observations spanning 0.35 seconds. The measured range must agree with at least 1.5 m of travel. The planner targets a stop 5.5 m before the line, measured from the camera. Actual bumper clearance depends on the vehicle, calibration and braking delay.
- As the line leaves view, the planner can briefly use continued red observations and measured travel. Losing the lights, turning or pressing a pedal can end the extra constraint while moving. Once this feature holds a stop, green alone cannot start the car. Check the road and initiate departure yourself.
- Rain, glare, slopes, worn paint or lights for adjacent lanes can cause false braking or missed stops. Stay ready to brake.

<a id="model-v-signal-decel"></a>

### Model Speed Deceleration Assist (Trial) `ModelVSignalDecel`

**For closed-course trials on any vehicle with openpilot longitudinal control.** Stock cruise alone and passive mode do not support this feature. Valid forward signal tracking and camera calibration are required. Existing Tesla traffic stop control and its warnings take priority. Under Driving → Speed & Decel → Traffic Light, select Signal Assistance Mode 2 and traffic light detection 1 or 2, then enable the separate switch. It defaults to off and remembers your choice across drives and restarts. It cannot detect the boundary of a closed course, so switch it off before entering public roads. Backups and profiles exclude this switch.

- In D with normal ACC at 25 to under 82 km/h, a forward red light, a bend and predicted slowing must coincide for at least 0.5 seconds. Relative to its current speed estimate, the model must predict a drop of at least 4 km/h at three seconds and 8 km/h at five seconds.
- A bend requires a predicted path endpoint at least 5 m off center or an absolute yaw rate above 1.5 degrees per second. The trial cannot start on a straight approach. A steering angle of 50 degrees or more in either direction or a lead within 50 m prevents assistance.
- The acceleration cap moves toward −0.5 m/s² at 0.25 m/s² per second. The extra reduction is limited to 0.5 m/s² below the original target. Stronger braking, the cruise setting and stop or departure decisions are preserved.
- Assistance ends after at most three seconds, or earlier on pedal input, turn indication, lost red evidence, conflicting green or normal red-light preparation. A green observation at least ten seconds after release is required before a new red approach can qualify.

A red light for another lane can trigger unwanted slowing, or the system may miss a light. Normal control may accelerate again after release. Brake whenever needed without waiting for assistance.

### `TrafficStopDistanceAdjust`

The stored value is divided by 100 and added to the stop-obstacle position in meters:

| Stored value | Adjustment | Direction |
|---:|---:|---|
| `-200` | -2.0 m | Stop earlier/farther from the line |
| `-150` | -1.5 m | Initial Params value |
| `0` | 0 m | Model position |
| `100` | +1.0 m | Stop later/closer to the line |

Near a complete stop, the current code uses a fixed -2.0 m instead of the user value, so the final position may not exactly match the setting.

There is one vehicle-relative exception. During an E2E stop with no active `leadOne`, a high-probability, low-speed camera-model vehicle must remain 0–3 m ahead of the planned stop endpoint for five frames (about 0.25 s). For that stop only, the planner uses a +2.0 m virtual-obstacle offset instead of the signal adjustment, allowing the MPC to preserve `StopDistanceSsikssik` from the inferred vehicle position. It does not create an SCC/radar object or promote `leadOne`; if confirmation fails, the existing signal-stop and fixed -2.0 m behavior remain unchanged.

Adjust by 100 (1 m) at a time under comparable no-lead signal stops, because the automatic vehicle-relative correction can take priority when a stopped vehicle is present. If false signal detection is the problem, diagnose the mode/model decision instead of the distance offset.

## Quick troubleshooting

| Symptom | Check first |
|---|---|
| Slowing starts too late for a camera | Event distance → lower `DecelRate` → raise `CtrlEnd` |
| Camera target is unexpected | Received limit, `SafetyFactor`, other lower candidates |
| No response to a changed road limit | Valid limit, auto-increase setting, adjust dependency |
| No speed-bump slowing | Mode 2+, event type, road category |
| Curve slowing on a straight road | Which of vision, route, or model selected the minimum |
| Slowing with turn mode 0 | Future-model speed, applied-model speed, separate ATC |
| Unwanted traffic-light stop/go | Detection mode, driving mode, model decision |

Automatic CAN diagnostic logs are generated only when currently received vehicle or radar state from the present onroad session reports an actual error. CAN timeouts from the previous drive's shutdown are not used, and capture occurs five seconds after detection to include the immediate aftermath. When investigating a speed or deceleration issue, upload the affected drive from ssikssik Web even if no automatic diagnostic log was generated.

## Code references

- Event/limit/bump/turn candidate selection: `openpilot/selfdrive/ssikssik/ssikssik_serv.py`
- Vision-curve speed: `openpilot/selfdrive/ssikssik/ssikssik_man.py`
- Future-model speed: `openpilot/selfdrive/controls/lib/desire_helper.py`
- Automatic road/model set speed: `openpilot/selfdrive/car/cruise.py`
- Traffic-stop state and adjustment: `openpilot/selfdrive/ssikssik/ssikssik_functions.py`
- Traffic-stop MPC: `openpilot/selfdrive/controls/lib/longitudinal_mpc_lib/long_mpc.py`
- Setting ranges/defaults: `openpilot/selfdrive/ssikssik_settings.json`, `openpilot/common/params_keys.h`

[Back to Understanding Settings](settings.md)


## November 27 synchronization

Shared CAN-FD handling checks message length and freshness for brake lamps, yaw rate, signed steering rate and front BSD. Stale BSD data cannot authorize right-turn lane-change assistance. Repeated build interruptions preserve the first cutoff; failed recovery or clock rollback uses the full recovery path.

This carrot-ssikssik branch follows the new upstream navigation admission rules, including valid and fresh POSITION. Previous EV4 0x094/0x380 fallback and A-CAN-only section/school-zone confirmation are replaced. Stored parameter values and unrelated user features are retained.
