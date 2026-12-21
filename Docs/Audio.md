# WS7 Audio and the 432 Hz radio (`AVAudio`)

Everything you hear is synthesised in C++ from simulation values. There are no sample assets and
no MetaSound graphs to author, so the plugin works on a fresh checkout. Every sound goes through one
acoustic model, so a storm on a thin-air desert world sounds different from one on the home world
for physical reasons.

## Architecture

```
            AVCore contracts                         AVAudio
 IAVListenerContextProvider ─┐
 IAVEnvironmentQuery ────────┤      UAVAudioSubsystem (per world, ticks on the game thread)
 IAVPlanetDescription ───────┤        1. listener: camera, acoustic space, outside air
 IAVWeatherQuery ────────────┼──────► 2. AcousticMix = ComputeAcousticMix(...)   (Pure/AVAcoustics.h)
 FAVLightningEvent ──────────┤        3. drives each source from that one mix
 IAVCockpitBus ──────────────┤              │  SynthCommand (copies of params)
 IAVSuitTelemetry ───────────┤              ▼
 Universal clock ────────────┘      UAVProceduralSoundComponent (USynthComponent)
                                      audio render thread: IGenerator::Render
                                      ├─ UAVRadioComponent      RadioReceiver   (Pure/AVRadioSynth.h)
 IAVRadioControl ◄──────────────────  ├─ UAVWeatherBedComponent WeatherBed      (Pure/AVAmbience.h)
 FAVRadioStateEvent ◄───────────────  ├─ UAVThunderComponent    ThunderVoice
                                      ├─ UAVEngineSoundComponent EngineVoice
                                      └─ UAVChimeComponent      ChimeVoice
```

* **Pure layer** (`Public/Pure`, no Unreal types): tuning, DSP primitives, acoustics, generative
  music and ambience. The CI job `audio` builds and tests it with g++, clang and MSVC. The editor
  runs the same cases as `AetherVoxel.Audio.Pure`.
* **Unreal layer.** Synth components host the generators. Unreal only places mono sources in 3D,
  with its own distance attenuation off. Gain, filtering and Doppler come from the pure model, so
  they follow each planet's real air.
* **Threading.** Parameters cross to the audio render thread through `SynthCommand`, as copies.
  Generators are shared-owned, so a command queued while a component dies is harmless.

## 432 Hz

* Every pitch comes from `TuningTable` (A4 = 432 Hz, MIDI 69):
  * Equal temperament gives f = 432 · 2^((n−69)/12).
  * The just-intonation channels take the key's tonic from that table and build pure 5-limit
    ratios on it. For example, A2 = 108 Hz, E = 3:2, C# = 5:4.
* Tests check this in three ways:
  * The table values themselves.
  * Every composed note comes from the table.
  * In rendered audio, energy on the A432 grid is far higher than on the A440 grid, 4x at the very
    least (measured with Goertzel).
* Recordings tuned to 440 Hz can join the radio through `Tools/Audio/retune_432.py`:
  * It resamples by 432/440 (−31.77 cents) with windowed sinc. `--check` estimates a file's
    reference pitch.
  * `AV::Audio::PlaylistAt` puts a playlist on universal time.
  * Use only music you own or that is royalty-free.

## The radio

| # | Channel | Tempo, key | Character |
|---|---|---|---|
| 1 | Aether Drift | 56 BPM, A lydian, just | long pads, A1 drone, sparse glass bells |
| 2 | Tidal Glass | 72 BPM, D major / pentatonic | kalimba arpeggios, soft bass and pad |
| 3 | Lo-Fi Orbit | 80 BPM, F major | FM electric piano 7ths/9ths, mellow swung drums, vinyl |
| 4 | Solar Choir | 48 BPM, A major, just | formant choir (oo→ah), root+fifth drone, overtone bells 216–540 Hz |

* **Broadcast model.** `ComposeStep(step)` is a pure function of (seed, step). Each 8-bar section
  picks a progression by hash, so the music evolves for hours without looping. A note's sample at
  index N is a pure function of the note and N. A receiver that tunes in late converges on the same
  signal within seconds (tested). The radio follows universal time. During time warp it keeps
  playing at normal speed, then resyncs through static.
* **Receiver.**
  * Tuning crossfades the channels at equal power over 0.9 s, under a static burst and a falling
    heterodyne whistle.
  * The planet's `FAVRadioConditions` adds static and dropouts.
  * Re-entry heating (Heating01 > 0.6) builds into a full blackout.
  * The radio plays through the speaker of the current space: suit speaker in the open (90 Hz–12 kHz),
    cabin speaker in the cockpit (110 Hz–9 kHz), comms headset in a sealed helmet (300 Hz–4.8 kHz).
* **World radios.** Add a `UAVRadioComponent` to any actor and tick `bWorldRadio`. It becomes a
  boxy 3D speaker heard through the air: silent in vacuum, muffled from a sealed cockpit.
* **Controls.**
  * Keys: R power, `]` / `[` next and previous channel (`,` `.` are time warp), `=` / `-` volume. Gamepad: D-pad up for
    power, D-pad left and right for channels.
  * Console: `AV.Radio.Power`, `AV.Radio.Channel N`, `AV.Radio.Next`, `AV.Radio.Prev`, `AV.Radio.Volume`.
  * Channel, volume and power are saved in GameUserSettings.
  * AVUI and cockpit knobs use `IAVRadioControl` and subscribe to `FAVRadioStateEvent`.

## Acoustics (Pure/AVAcoustics.h)

| Effect | Model |
|---|---|
| Speed of sound | c = √(γP/ρ), with γ from `IAVPlanetDescription`; 0 in vacuum |
| Doppler | f'/f = (c − v_l)/(c − v_s) along source→listener, in the air mass's frame, clamped near Mach 1 |
| Spreading | inverse distance beyond a reference distance |
| Air absorption | low-pass cutoff 20 kHz·e^(−d/L), with L = 950 m · P/P₀ (thin air absorbs faster) |
| Thin air | loudness (ρc/ρ₀c₀)^0.5. This gives about −20 dB on Mars-like air, as Perseverance measured. Pure theory gives −39 dB |
| Cockpit | a sealed canopy costs ~15 dB on outside sound and low-passes it to 650 Hz; open, you hear everything. The cabin bed (engine through the airframe, airflow) stays audible in vacuum |
| Helmet | outside sound at −9 dB and 1.4 kHz; silent in vacuum, leaving the radio |
| Thunder | delayed by d/c, so it arrives later on worlds with slower sound; rumble lasts 1.6 + 1.1 s/km; only close cloud-to-ground strikes crack; never in vacuum |

## Weather, engine, suit

* **Weather bed** (IAVWeatherQuery at the camera, 4 Hz):
  * Rain is hiss plus Poisson drops. Under a sealed canopy it turns into denser, lower patter.
  * Snow is a soft hush.
  * Wind is a band-pass that rises with speed, with gusts, plus a howl band above ~15 m/s.
  * Dust storms add grit.
  * Airflow rush follows the dynamic pressure ½ρv².
  * Without the weather service, wind comes from `IAVEnvironmentQuery`.
* **Engine.** The possessed vehicle's `IAVCockpitBus` drives it:
  * Throttle feeds a first-order spool model: up in 2.2 s, down in 3.5 s, idle at 28 %.
  * The sound is a turboprop: blade-pass harmonics, turbine whine and combustion roar.
  * In the cabin it is darker, with a seat rumble.
  * Outside it gets Doppler, distance and air absorption.
* **Suit.** An O2 or temperature warning plays an A5→E5 chime (864 → 648 Hz).

## Wormhole jump (Pure/AVWormholeSound.h)

The saucer publishes the wormhole animation's channels on the cockpit bus
(`FAVCockpitState::WormholeGlow01 / WormholeSwirl / WormholeShake01 / WormholeTunnel01 /
WormholeFlash01`, from AVFlight `Pure/AVWormholeFx.h`). `UAVWormholeSoundComponent` turns them into
sound, so the sound always matches the picture:

* **Charge:** a hum on the 432 Hz grid (partials 1, 2, 3 and 5 of A1 = 54 Hz) that rises an octave
  as the field builds. It pulses at the ring's arm-passing rate, and a breathy noise riser sweeps
  from 200 Hz to 4 kHz. A sub rumble follows the camera shake.
* **Tunnel:** a pink/brown noise rush through a breathing band, with whooshes panned left and right.
* **Jump:** as the white-out rises, the whole bed is sucked away. On the flash's rising edge comes
  one boom: a sub drop from 90 Hz to 28 Hz, a noise burst, and a large reverb that rings on into the
  exit.

Inside the cabin it is low-passed. The component runs only around a jump and stops 10 s after
silence. Tests: `WormholeSound` in `AVAudioTestCases.h`. Previews:
`aethervoxel/wormhole-previews/` in the project files.

## Testing

* CI (`audio` job): 136 checks covering:
  * tuning, scales, grid and playlist
  * pure composition, notes on the A432 table, spectrum on the A432 grid
  * level and safety on every channel, broadcast sync, the receiver (tuning, power, blackout, speaker band)
  * Doppler, distance, absorption, thin air, acoustic spaces
  * thunder, engine spool and voice, the weather bed, the chime
  * a render benchmark: each channel takes 2–5 % of one core.
* Listen offline: `av_audio_tests --render <dir> 30` writes each channel and the ambience scenes
  as WAV files.
* Editor:
  * `Automation RunTests AetherVoxel.Audio`
  * In play: `AV.Audio.Debug 1`, `AV.Audio.ForceRain 1`, `AV.Audio.ForceWind 25`,
    `AV.Audio.TestThunder 800`, `AV.Audio.Chime`, then fly with the canopy sealed.

## Notes for other workstreams

* AVCore gains `Contracts/AVRadioControl.h` (new file).
* This branch carries `AVWeatherQuery.h` and the `FAVLightningEvent` hunk from PR #6, byte-identical,
  so whichever merges first, git merges the other cleanly.
* AVFlight (PR #8) already implements `IAVCockpitBus` and `IAVListenerContextProvider`, so engine
  audio needs no change there. Cockpit radio knobs can call `IAVRadioControl`.
* AVUI (WS8): replace the on-screen toast (`AV.Radio.Toast 0`) with a radio widget fed by
  `FAVRadioStateEvent`.
