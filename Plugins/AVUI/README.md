# AVUI (WS8): glass cockpit, 432 Hz radio controls, HUD and menus

Everything the player reads and touches that is not the world itself. Built entirely in C++ with
Slate (no UMG assets, no textures), reading AVCore contracts only.

## Architecture

```
AVCore contracts ──► UAVUISubsystem (world subsystem, ticks when paused)
  IAVCockpitBus            │  builds FAVUIModel once per frame (one snapshot, every widget reads it)
  IAVOrbitalNavigation     │
  IAVSuitTelemetry         ├─► Glass cockpit: for every IAVCockpitDisplayHost (registered vehicle)
  IAVRadioControl          │     PFD + MFD + radio head in UWidgetComponents on the host's mounts,
  IAVPlanetSurface         │     bezels, MFD page keys, radio knobs/keys (IAVInteractable, handed
  IAVCockpitDisplayHost    │     back to the host so the pilot clicks them like any lever)
  FAVInteractionPromptEvent├─► HUD on the game viewport: helmet readouts, flight strip, alerts,
                           │     prompt, radio toast, radio wheel, menu slot
                           └─► Slate input pre-processor: Esc / Tab / gamepad, before any pawn
```

* **One model, many views.** `FAVUIModel` (Private/AVUIModel.h) is the only thing widgets read, so
  the PFD, MFD and HUD can never disagree, and widgets never touch a contract.
* **Pure core.** Every number that can be wrong lives in engine-free headers under
  `Public/Pure/` and is tested without Unreal (107 checks): tape and attitude geometry
  (`AVUIMath.h`), units and string formats (`AVUIFormat.h`), crew alerting
  (`AVUIAlerts.h`), settings validation and persistence (`AVUISettingsModel.h`).
* **Glass, not stickers.** Instruments are vector-drawn each frame at 1024 px across, into opaque
  unlit widget planes (real displays emit light). Avionics palette and layout follow real glass
  cockpits: blue/brown attitude sphere, white symbology, cyan selections, magenta navigation,
  amber cautions, red warnings, a self-test on power-up. Brightness is a setting.
* **Vehicles stay in charge of their airframe.** AVFlight implements `IAVCockpitDisplayHost`
  (mounts, occupied flag, fallback gauges on/off, extra interactables). If AVUI is not loaded the
  aircraft keeps its own text gauges.

## Instruments

| Display | Content |
| --- | --- |
| PFD | attitude sphere (pitch ladder 2.5/5/10 deg, roll scale, sky pointer), speed tape with stall band (red < Vs, amber < 1.2 Vs), GS and Mach, altitude tape scaling to orbit with terrain band and radio altitude < 750 m, log VSI, heading tape, mode row (FBW, throttle, gear, flaps, drive, warp, cruise), master WARNING/CAUTION, crew alerts, AoA and G |
| MFD ORBIT | to-scale orbit around the body (atmosphere ring, Ap/Pe, vehicle marker on the ellipse), AP/PE/period/times/ecc/inc, next event, heat flux |
| MFD NAV | nav target and distance, autopilot, cruise, surface speed, atmosphere, time-warp ladder, warp limit |
| MFD SYS | engine N1, vacuum drive, hull temperature dials; fuel, throttle, RCS bars; density, Mach; status lights |
| Radio head | channel number and name, tagline, signal bars, A4 = 432 Hz, volume; PWR knob, TUNE knob, keys CH-, CH+, VOL-, VOL+ |

Crew alerts (`AVUIAlerts.h`): warnings AIRFRAME DAMAGED, STALL, PULL UP (time to impact < 8 s),
OVERSPEED, HULL TEMP, FUEL, O2 < 1 min; cautions GEAR (gear up, descending, < 150 m), FUEL LOW,
ENGINE OFF, ENTRY HEAT, CANOPY OPEN (thin air), PARK BRAKE airborne, O2 LOW, SUIT HOT/COLD;
advisories DRIVE ARMED, RCS, COMM BLACKOUT, WARP, CRUISE, AP.

## Controls

| Input | Action |
| --- | --- |
| Esc / gamepad View | pause menu; Esc again (or B) goes back |
| Tab tap / D-pad down tap | next radio channel |
| Tab hold / D-pad down hold | radio wheel: mouse or right stick picks a channel or power, release tunes, mouse wheel = volume, click = tune now, right click = cancel |
| LMB on a cockpit key/knob | MFD pages, radio power, tune, channel, volume |

## Settings

Saved in `GameUserSettings.ini`, section `[/Script/AVUI.AVUISettings]`: units (metric, aviation,
imperial), HUD on/off and scale, compass, radio notifications, flight HUD in cockpit view, cockpit
display brightness, field of view, master and radio volume, radio wheel hold time. Window mode,
quality, resolution scale, v-sync and frame limit go through `UGameUserSettings` (window mode only
applies outside the editor).

## Console

`AV.UI.Hud 0|1`, `AV.UI.Menu`, `AV.UI.Settings`, `AV.UI.Page 0|1|2`, `AV.UI.Units 0|1|2`,
`AV.UI.Brightness <x>`, `AV.UI.Wheel 1 [sector]` / `AV.UI.Wheel 0`. The debug overlay
(`AV.Debug.Overlay 1`) gets a `UI:` line.

## Tests

```bash
cmake -S Plugins/AVUI/Tests -B Build/UIMathTests && cmake --build Build/UIMathTests
ctest --test-dir Build/UIMathTests --output-on-failure
UnrealEditor-Cmd AetherVoxel.uproject -ExecCmds="Automation RunTests AetherVoxel.UI;Quit" -unattended -nullrhi
```

In-game test plan: walk (compass, suit block, prompt on the aircraft), board (displays boot, old
text gauges gone), fly a circuit (tapes, VSI, stall band, GEAR caution on approach), click every
key and knob, chase camera (V: flight strip), climb out of the atmosphere (ORBIT page, warp
ladder), Tab wheel, Esc menu and every setting.
