# Steam Deck built-in gyro and accelerometer

With **Settings → Controllers → "Steam Deck: send the built-in gyro and accelerometer"** on
(`steamdeckmotion`, `--[no-]steam-deck-motion`; off by default), Moonlight adds the Deck's own
IMU to the controller Steam Input gives it in Gaming Mode. The host sees one controller:
buttons, sticks and triggers from Steam's virtual pad, exactly as the Steam Input layout maps
them, plus the Deck's gyro and accelerometer.

Code: `app/streaming/input/steamdeck/` (SDL-free core, SDL hidapi device and reader thread).
Tests: `tests/steamdeckmotion/`.

## Why it is needed

Steam gives apps it launches a virtual gamepad for the Deck's controls (SDL hides the real
controller behind `SDL_GAMECONTROLLER_IGNORE_DEVICES`). The virtual pad has no motion sensors,
so Moonlight had nothing to forward. Reading the real controller instead would take its
buttons away from Steam Input: the overlay would no longer block game input, layout remaps
would stop applying, and the Steam and Quick Access buttons would reach the host.

So this reads **only the IMU** from the real controller (28de:1205, HID interface 2, the same
hidraw node Steam reads; both readers get every report) and attaches it to Steam's pad.

Steam switches the IMU off whenever the active layout does not use the gyro, and when its menu
or overlay opens or closes. The Steam Input layout can keep it on (below). As a fallback, with
**"Steam Deck: switch the gyro back on when Steam turns it off"** (`steamdeckkeepimuon`,
`--[no-]steam-deck-keep-imu-on`; off by default) on and while the host wants motion, Moonlight
re-sends the firmware's IMU setting once a second, at once when the reports show it switched
off, and every quarter second while it stays off:
`00 87 03 30 18 00` (report ID 0, `ID_SET_SETTINGS_VALUES`, one triple:
`SETTING_IMU_MODE` = `SEND_RAW_ACCEL | SEND_RAW_GYRO`). Dolphin's Steam Deck backend and
SteamDeckGyroDSU send the same thing. When the host stops asking for motion, Moonlight stops
sending it and leaves the IMU to Steam.

## Which pad gets the motion

SDL reads Steam's virtual gamepad info (`SteamVirtualGamepadInfo`, which the Flatpak mounts)
and reports the real controller's VID/PID for each virtual pad. Steam's pad for the Deck
therefore shows as `28de:1205` with no sensors, and that pad gets the motion. If SDL has no
virtual pad info, a plain Steam virtual pad (`28de:11ff`) is used only when it is the only one.

The pad is announced with gyro and accelerometer capabilities and as `LI_CTYPE_STEAM` (a Valve
controller with an Xbox layout). Steam presents its virtual pads as Xbox controllers, and
Sunshine-family hosts turn an Xbox-type pad into an Xbox 360 controller before they look at
motion, which would drop it. With the Steam type, `gamepad = auto` picks a DualShock 4
(ViGEmBus) or a DualSense (Vibepollo's driver) because the pad has motion. Games then show
PlayStation prompts, which is why the option is off by default. An explicit host choice
(`ds4`, `vhf_ds5`, `vhf_switch`) is honoured as usual. `x360` drops motion.

The motion goes out under the pad's controller number at the rate the host asks for
(`ConnListenerSetMotionEventState`, decimated from the Deck's 250 Hz), in SDL's gamepad axes
and units: the same values a raw Deck pad through SDL's own Steam Deck driver would produce.

In single-controller mode every pad is player 1. If a pad with a gyro of its own (a DualSense,
say) is also player 1, that pad keeps the motion and the Deck's is not sent, so two motion
sources never mix.

## Behaviour

- With background gamepad input off, the gyro stops while the window is unfocused, like the
  pad's buttons. A gyro that was moving gets one zero sample.
- The Deck's motion keeps flowing while Steam's own overlay or Quick Access menu is open; only
  the buttons are blocked by Steam there.
- The real controller is only read. The one write is the IMU setting, and only with the
  keep-alive option on: no lizard mode, trackpad or watchdog settings, no rumble. Rumble still
  goes to Steam's pad through SDL.
- Without a Deck (no 28de:1205 interface 2), the option does nothing.
- Give Moonlight's Steam Input layout an always-on gyro binding that does nothing visible: Gyro
  to Mouse with sensitivity 0.01 and dots per 360 at 1 px. Steam then keeps the IMU on during
  play (in testing, sensitivity 0 behaved like no binding). Its menu still switches the IMU off
  briefly. If the gyro stops, for example after the menu, or the layout has no gyro binding,
  turn on the keep-alive option: it switches the IMU back on within a few reports.
- Leave out launch options that make SDL read the Deck directly
  (`SDL_GAMECONTROLLER_IGNORE_DEVICES`, `SDL_GAMECONTROLLER_ALLOW_STEAM_VIRTUAL_GAMEPAD`). SDL's
  own Deck driver then opens a pad with sensors, this option stands aside, and SDL does not
  keep the IMU on.

## Log lines

```
Steam Deck motion: opened /dev/hidraw2 (interface 2)
Gamepad 0 (player 0) is: Steam Deck (VID/PID: 0x28de/0x1205) ...
Steam Deck motion: player 0 gets the Deck's gyro and accelerometer (Steam's pad for the Deck's controls)
Sending controller arrival: player 0 type 4 caps 0x... buttons 0x...
Steam Deck motion: 2500 reports (0 with the IMU off), sent 1000 gyro / 1000 accel, IMU on sent 10 times (0 failed), player 0
```

`type 4` is `LI_CTYPE_STEAM`; the caps include `0x30` (accelerometer and gyro). The counters
line repeats every 10 s while anything is sent. Others: `no Steam Deck controls found ... off
for this session`, `cannot open ... check the hidraw permissions`, `several Steam virtual pads
and no virtual gamepad info to tell which is the Deck`, `player N already has a pad with its
own gyro`, and `... stopped answering; looking for the controls again`.

## Tests

`tests/steamdeckmotion/tst_steamdeckmotion` runs the decoder (SDL's axis order and scaling),
the IMU feature report (byte-identical to Dolphin's), pad matching, and the link's keep-alive,
IMU-off recovery, rate decimation, focus, detach and per-player rate rules with a virtual
clock. No SDL or device is needed:

```sh
mkdir -p build/tests-steamdeckmotion && cd build/tests-steamdeckmotion
qmake6 ../../tests/steamdeckmotion/steamdeckmotion.pro CONFIG+=release && make && ./tst_steamdeckmotion
```
