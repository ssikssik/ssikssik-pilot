# Cruise button settings

[한국어](../ko/buttons-presets.md)

**Settings → Driving → Button settings** contains nine settings. Button signals and stock SCC support vary by vehicle.

<a id="button-modes"></a>
## 1. Button behavior

The + and − buttons use standard operation. Earlier custom modes and speed presets no longer apply. With cruise active and a 1 km/h step, a short press at 83 km/h changes the set speed to 84 or 82 km/h. Resume and ssikssik cruise exit behavior take priority when applicable.

Volkswagen’s separate SET captures current speed and RES restores the saved speed. Each acts once on release regardless of press duration. Stock SCC configurations using the vehicle set speed retain that behavior.

### `CancelButtonMode`

| Value | Short cancel press |
|---:|---|
| `0` | Cancel cruise while retaining lateral control |
| `1` | Cancel cruise and disengage lateral control |

A **long cancel press always disengages lateral control**, regardless of this mode.

### Cruise MAIN button

This applies to Hyundai, Kia and Genesis cars when openpilot controls acceleration and braking. The EV4 works the same way.

- Turning MAIN off ends acceleration and braking control only. Steering continues while `AlwaysLateral` is on.
- Turning MAIN on again enables steering and leaves cruise on standby. Press + or − to start acceleration and braking control.
- To turn steering off as well, hold CANCEL, or short-press LFA with LFA button mode 0.

The EV4 requires confirmed Drive for acceleration, braking and steering assistance, even with `AlwaysLateral` on. On EV4s with ALT2 buttons, pressing CANCEL or MAIN together with LFA gives CANCEL or MAIN priority. Releasing the buttons one at a time does not count as another LFA press. To use LFA, release both buttons and press LFA separately.

### Engaging cruise with the pedals

This applies to Hyundai, Kia and Genesis cars when openpilot controls acceleration and braking. The EV4 works the same way. Cruise main must be on and `AutoCruiseControl` must be 1 or higher.

- A short accelerator tap (under about 0.4 seconds) engages cruise. **This also works while stopped, so the car may start moving right away.**
- A longer press engages on release at or above `AutoGasCancelSpeed` (30 km/h by default) and turns cruise off below it. It does not engage with a turn signal on.
- Releasing the brake while moving engages at the current speed. While stopped, it engages with the wheel nearly straight and either a lead car within 20 m or a traffic-signal stop. It does not engage with a turn signal on.
- After CANCEL, the pedals do not engage cruise. Press + or −.
- With `DisengageOnAccelerator` on, the accelerator does not engage cruise.

### `LfaButtonMode`

| Value | Short LFA press |
|---:|---|
| `0` normal | Toggle lateral control |
| `1` decelerate-to-stop and ready | Enable the automatic-deceleration/ready flow |
| `2` Carrot cruise | Enable ssikssik Cruise in mode 0. Toggle it in Parallax modes 1 and 2. Pause or resume automatic selection in mode 3. |

Regular cruise can remain engaged when you turn off ssikssik Cruise. In mode 0, the up and down buttons follow the existing cruise button settings.

Mode `1` does not immediately command a fixed deceleration. It enables an internal paddle-deceleration waiting state; subsequent stop, lead, and cruise states determine Ready and reactivation behavior. Treat it as experimental because the current code still marks this flow for further work.


### `PaddleMode`

- 0 leaves paddle inputs unassigned.
- 1 switches cruise off and enters Ready.
- 2 requests a stop with the minus paddle and cancels that request with the plus paddle. These requests are ignored on motorways.
- 3 activates ssikssik cruise.

This requires vehicle paddle events. The default is 1.

Holding the gap button cycles driving modes. Holding Cancel also disengages steering.

<a id="speed-units"></a>
## 2. Speed steps

| Setting | Behavior |
|---|---|
| Cruise button step (`CruiseSpeedUnitBasic`) | A short + or − press moves to the next or previous multiple. The default is 10. Updates preserve the saved step. |
| Accelerator tap step (`CruiseSpeedUnit`) | Set this under Start & Auto → Auto Cruise. With cruise active, a tap raises speeds below 30 km/h to 30. Above that it selects the next step starting at 40 km/h. |
| Long-press delay (`CruiseButtonLongDelay`) | The initial 40 frames take about 0.4 seconds. Gap, LFA and Cancel take about 0.3 seconds longer. |

Holding + or − steps to a 10 km/h or 10 mph boundary in the selected unit. Existing step settings are preserved.

<a id="button-spam"></a>
## 3. Button tests and message bursts

`CruiseButtonTest1` through `3` do not adjust physical button sensitivity. They control virtual RES/SET messages used to synchronize the set speed of **Hyundai/Kia stock SCC** with the desired speed.

| Setting | Initial Params value | Role |
|---|---:|---|
| `CruiseButtonTest1` | 8 | Consecutive transmissions allowed in one burst |
| `CruiseButtonTest2` | 30 | Rest frames after a burst or driver button input |
| `CruiseButtonTest3` | 1 | Number of message copies for one allowed CAN FD transmission |

At roughly 0.01 seconds per control frame, `Test2=30` is about 0.30 seconds. The code may instead use a separate seven-frame wait after detecting that the stock set speed changed.

Scope and exclusions:

- Used for stock-SCC speed synchronization on Hyundai/Kia configurations without openpilot longitudinal control.
- `Test1` and `Test2` can affect both classic CAN and CAN FD button paths.
- `Test3` duplication currently applies to the CAN FD path.
- With `SpeedFromPCM=1`, the RES/SET branch that corrects the difference between desired and stock set speeds does not run.
- `SpeedFromPCM` defaults to `2` (curve/camera deceleration). Restoring its default also uses `2`; updating alone does not change an existing saved value.
- These values do nothing on vehicles that do not use this transmission path.

> [!WARNING]
> Values that are too large can flood button messages or make stock SCC miss inputs. Values that are too small can slow or prevent synchronization. Keep the initial Params values `8 / 30 / 1` if there is no problem.

### Toyota/Lexus stock set speed

With `SpeedFromPCM=3`, stock SET/RES speed becomes Carrot's base target. Mode `1` also uses stock set speed; `0` and `2` retain the existing ssikssik speed selection. This setting does not switch between stock ACC and openpilot longitudinal control or enable/disable radar. With openpilot longitudinal control, lead, curve, and camera deceleration can lower the target further.

Mode `0` has one exception: with PCM and openpilot direct longitudinal control on `TOYOTA_RAV4_TSS2_2022`, observed stock set-speed changes and disabled-to-enabled cruise transitions update the base target when CAN is valid. An initially enabled sample only establishes a reference; local button or Bluetooth speed changes take priority in the same cycle. Lower lead, curve, and map targets still apply, and no RES/SET CAN transmission is added.

[Back to settings](settings.md)
