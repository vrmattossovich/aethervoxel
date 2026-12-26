# Snow: build-up, trails and drifting

Snow falls, builds up on the ground and the plants, takes a walker's trail, fills it in again and streams over the
ground in the wind. All of it works on a round planet: "up" is away from the planet's centre everywhere.

| Part | Where |
|---|---|
| Rates, drift, ring fit (pure, CI-tested) | `AVRender/Public/Pure/AVSnow.h` |
| Falling snow, snow cover | `UAVWeatherSubsystem`, `M_AVPrecipitation` |
| Footprints, leg furrows, refill | `UAVSurfaceTrailSubsystem`, Docs/Trails.md |
| Drifting snow | `UAVBlowingSnowSubsystem`, `M_AVBlowingSnow` |
| Shaders | `Tools/Editor/av_snow_hlsl.py` (plain Python, compiled by `Tools/check_snow_hlsl.py`) |

## Build-up

The weather's snow cover S (0..1) is a depth: S × 25 cm. The heaviest snowfall fills it in 15 minutes of game time, and
prints fill at the same metres per second, so a print closes as the ground around it rises. It melts above 0 °C.

* **Ground** (`TERRAIN_WEATHER_HLSL`): every spot has a depth at which it turns white, from noise at 4 m, 1 m and 25 cm
  and lower in crevices, so the first snow lies in patches and hollows, then closes. Slopes shed it. Under more snow the
  ground's own normal gives way to the smooth shape of the land with soft waves, and stones of the near ground sink in.
* **Drawn depth.** The terrain surface stands for the top of the snow; it is never raised, so nothing steps at the edge
  of the near ground and collision stays right. What stands on it sinks instead: low plants (`MF_AVGrassInteraction`,
  under 2.2 m) go down by the snow's depth and lean under their load.
* **Plants and rocks** (`av_plant_hlsl.WEATHER`): clumps on the upper sides first; they whiten sooner than the ground. Scans
  given a "look" in `av_bind_vegetation.py` get the same node. Packs with a snow parameter follow through `PackParameters`.
* **Glitter:** about one grain in 128 leans some other way and is smoother. The grain grid doubles with distance, so a
  grain is never smaller than a pixel. The lights do the rest: no glow is added.

## Drifting

Amount = ((u/u_t)³ − 1)/18, times the supply (5 cm of snow is plenty) and the looseness (0 from +0.5 °C, 1 below −3 °C).
Threshold u_t = 5 m/s / √(relative air density): thin air needs a gale, no air never drifts. The layer thins to 37 % at
10 cm in a light drift, 85 cm in a storm. On a snowfield no snowfall is needed.

* **On the ground** the terrain shader draws pale streaks that run with the wind, out to 140 m.
* **In the air** four bands (3.5, 8, 18, 40 m) stand on the terrain. Four ground heights a frame are measured, all 32
  within eight frames; each ring follows a constant and two harmonics through its eight. Off above 9 m over the ground.
* Both use one pattern fixed to the world: `SnowStream` adds the camera's movement and takes away the wind's, wrapped at
  512 m, where every noise repeats. So walking does not drag the streaks along.

## Cost

Terrain: one branch without snow and wind; ripples and glitter only near the camera. Bands: four thin translucent
strips, hidden without drift. Numbers from Kanpeki belong here once measured.

## Setup and debugging

After a pull: `av_setup_trails.py`, `av_setup_sky.py`, `av_setup_environment.py`, `av_setup_plants.py --materials`.

| Console | |
|---|---|
| `AV.Weather.SnowCover <0..1>` | put snow on the ground now |
| `AV.Weather.ForceTemperature <C>` | 1000 = off; below 0 snow stays |
| `AV.Weather.ForceRain <0..1>`, `AV.Weather.ForceWind <m/s>` | snowfall when cold, wind; −1 = off |
| `AV.Snow.Blowing 0/1`, `AV.Snow.ForceBlowing <0..1>` | drifting snow |
| `AV.Snow.SelfTest [Material=Grass] [Body=-] [Shots=1]` | the whole sequence with screenshots and PASS/FAIL, no input needed |

## Checking materials

`AV.Materials.Check [part of a name]` compiles every material with that name in the running game and logs the
failures with the compiler's messages. The setup scripts cannot say this themselves when they run without a renderer.
