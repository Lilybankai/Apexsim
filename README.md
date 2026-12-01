# APEXSIM: GT3 cockpit tech demo

The car is the 2026 BMW M4 GT3 EVO (public specs plus GT3 class estimates). The physics runs at 1 kHz internally, with tyres and drivetrain at 4 kHz. Force feedback comes straight from the tyre and rack physics in the same loop. The view is locked to the cockpit, and the three screens use correct off-axis projection.

The plan and milestones are in [PLAN.md](PLAN.md). **Current milestone: M4 (stunning pass). Physically based sky and sun with time-of-day presets, cascaded sun shadows plus a dedicated cockpit shadow map, scanned CC0 PBR materials, eucalyptus trees and trackside scenery, a detailed GT3 cockpit with live screens and working mirrors, bloom and AgX tonemapping, quality presets, dynamic resolution, GPU timing and a benchmark mode. Mount Panorama (Bathurst) is the default track; the flat M1 test circuit is still available with `-track test`.**

## Graphics

**F1 > Display > Graphics** has the quality preset, dynamic resolution, render scale, time of day (morning, midday, golden hour), cloud cover and haze. The F1 panel header shows the GPU time per pass (sky, shadows, mirrors, main, post), draw calls and render scale.

| Preset | MSAA | Sun shadows | Mirrors | Vegetation | Grass |
|---|---|---|---|---|---|
| Low (GTX 1660 class) | 2x | 1024, 2 cascades, 110 m | 320x112, every 2nd frame | 45%, 900 m | off |
| Medium | 4x | 2048, 3 cascades, 160 m | 400x140 | 70%, 1200 m | 30 m |
| High | 4x | 2048, 4 cascades, 220 m, soft contact-hardening | 512x176 | 100%, 1600 m | 55 m |
| Ultra | 4x | 3072, 4 cascades, 260 m, 16 taps | 576x200 | 100%, 1800 m | 60 m |

How it stays fast on triple screens: all views (three screens, three mirrors, four shadow cascades) are drawn in one pass each, with the GPU routing each instanced copy to its viewport (`SV_ViewportArrayIndex`), and the static world is split into chunks that are culled per view. Shadows and culling are shared across the screens. GPUs without that feature fall back to one pass per view automatically (`-multipass` forces it for testing).

Assets: the ground, asphalt, concrete, bark and leaf textures are CC0 scans (Poly Haven, ambientCG), BC7/BC5 compressed. Sources and licences are in `data/CREDITS.txt`; `node tools\textures\build_textures.mjs` rebuilds them.

## Run

```
build.bat                 (only if you changed code)
build\APEXSIM.exe
```

It opens fullscreen on the primary display, which is your 7680×1440 Surround setup. A display 4:1 or wider automatically uses the triple-screen layout.

| Key | Action |
|---|---|
| F1 / Esc | Menu: Controls, Force feedback, Display, Car, Telemetry |
| F5 | Reset the car to the start line |
| P | Pause |
| F11 | Fullscreen / windowed |
| Q / E (or bound paddles) | Shift down / up |
| Arrows / WASD, or an Xbox pad | Driving with no wheel |

## First-time setup (about 2 minutes)

1. **Wheel:** steering is bound to your MOZA base's X axis automatically. Leave Pit House on its usual preset with **720°** rotation. APEXSIM sets the car's 400° lock with a software bump stop.
2. **F1 → Controls:** click **Detect** next to Throttle, Brake, Clutch, Shift up and Shift down, and press each control when prompted.
3. **F1 → Force feedback:** click **Test pulse**. The wheel should turn **right**. If it turns left, click **Calibrate direction** with your hands off the wheel. It starts at your MyFFB baseline: gain 0.42, direction -1.
4. **F1 → Display:** enter your real **screen width and height (cm, visible image area)**, **eye-to-screen distance** and **bezel**. The defaults assume 27" 16:9 screens at 65 cm. The side angle is calculated automatically, or you can type your real angle.
5. Click **Save settings**. Everything is also saved automatically on exit to `build\apexsim.ini`.

## Sound

All car audio is synthesised while you drive (no recordings needed): the twin-turbo inline-6 with turbo, blow-off, pops, shift and limiter effects; the tyres, which go hiss, scrub, squeal as the slip approaches and passes peak grip (front and rear sound different and are panned); and road, kerb, wind, straight-cut gearbox whine, ABS, impacts and gear clunks. Volumes are in **F1 > Audio**. With no audio device the sim runs silently.

### Optional engine/tyre/road recordings
APEXSIM synthesises all car audio procedurally. You can replace parts with your own recordings
(none are bundled). Anything missing falls back to the synth silently.

**Granular engine (recommended).** `node tools\audioextract\grains.mjs --in <onboard.wav> --range 35-875`
(Node.js only) turns an onboard race recording of the car into `data\sounds\engine\grains.bin`: a few thousand
short grains (3 engine cycles each), each tagged with its exact rpm and load (on throttle / overrun). It tracks
rpm from the 1.5 engine order (`--k 40` = rpm per Hz for an inline-6), cuts grains on engine-cycle boundaries,
rejects gear shifts, kerb thumps, pops, odd spectra (radio, gusts) and `--exclude a-b,...` time ranges (pit lane,
slow zones), gates steady hiss above 2 kHz (the low end is untouched), and writes the overrun bangs to
`pops\pop_NN.wav`. Diagnostics: `grains_report.txt` (including a gear/speed cross-check against the dash, `--dash
t:gear:kmh,...`), `grains_track.csv`, `grains_frames.csv`. In the sim the grains are overlap-added
pitch-synchronously at the current rpm (load and overrun crossfaded by throttle/torque); the turbo, blow-off,
shift and limiter effects stay procedural on top, and below the recording's lowest rpm the synth takes over.
`build\audio_test.exe -granular` checks it (level wander/"whoop", pitch vs rpm, clicks, CPU) and writes
`data\sounds\engine\preview_granular.wav` (a lap-like drive). Recordings you do not own the rights to must stay local:
`data/sounds/` is not committed.

```
data/sounds/engine/  grains.bin     granular engine (above); replaces the on_/off_ loops when present
                     engine.ini     [grains] gain=1.0 (level), lowpass=0 (Hz, 0 = no extra filtering)
```

Older loop format (still supported, used when there is no grains.bin):

```
data/sounds/engine/  on_<rpm>.wav   loops recorded under load at a steady <rpm> (e.g. on_3000.wav)
                     off_<rpm>.wav  loops recorded on overrun/closed throttle at <rpm>
                     idle.wav       optional, used at the bottom of both sets (default base 1500 rpm)
                     limiter.wav    optional, played while on the rev limiter (default base 7400 rpm)
                     engine.ini     optional:
                       [engine]  gain=1.0   overall level
                                 cabin=0    1 = apply the in-car muffling filter to the recordings
                       [on_3000] rpm=3050   true base rpm of that file (section = lower-case file name
                                 gain=0.9   without .wav), per-file level trim
data/sounds/tyres/   squeal.wav (recorded around 950 Hz), scrub.wav; optional tyres.ini [squeal] gain=, [scrub] gain=
data/sounds/road/    road.wav (rolling roar at ~100 km/h), kerb.wav (ridge rumble at ~90 km/h, 50 Hz rhythm),
                     wind.wav (at ~180 km/h); optional road.ini [road]/[kerb]/[wind] gain=
```

Loops: seamless (start/end join without a click), steady rpm/speed, a few seconds long, mono or stereo,
PCM 16/24/32-bit or float, any sample rate (resampled at load). Any rpm set works; more loops (every
500-1000 rpm) = less pitch-shifting. Engine loops are pitched by rpm/base and equal-power crossfaded
between the two nearest rpm loops and between on/off by load. The whole engine set is scaled together
so the loudest loop matches the synth's level; level differences between your files are kept.
Turbo, blow-off, pops, shift and limiter effects stay procedural on top.

```
engine.ini [engine] lowpass=2500 ; Hz, low-pass on the recordings (on-board audio carries wind/road hiss); 0 = off
                    cabin=0      ; 1 = use the in-car muffling filter instead
Per-file sections may be [on_3500] or [on_3500.wav]; base rpm key rpm= or baseRpm=.
data/sounds/engine/pops/*.wav  one-shot overrun pops/cracks (any number, up to 16), played instead of the
                               procedural pops, random pick, at least 120 ms apart; engine.ini [pops] gain=
```
Sparse sets are fine: outside a set's rpm range (+-30 %) the other set stands in for it. Loops of 1 s or
more work best: any noise in a short loop becomes a repeating texture.

## Testing tools

- `build\physics_test.exe` runs headless manoeuvres (skidpad, braking, acceleration, step steer, lift-off, walls) against GT3 targets, then the M3 feel tests: power oversteer with TC off/on (open loop and with a reacting driver), trail braking, a 260 km/h crest with a kink, flat and sausage kerbs, FFB torque vs front slip, counter-steer pull, tyre warm-up, and three headless autopilot laps of Bathurst. `physics_test.exe -lap bathurst [-laps N]` runs only the laps (about 1 s per lap); `-trace brake|accel|po|lap` prints time series.
- `build\audio_test.exe` renders the audio synth offline over a scripted drive with the real car physics, writes `build\audio_test.wav` and prints level, clipping, engine-order, tyre-slip and crossfade checks (plus the granular-engine checks when `data\sounds\engine\grains.bin` exists). `-granular` runs only those and writes the preview WAVs. `-device` only checks that the audio device opens and closes, silently.
- `build\APEXSIM.exe -test -autodrive -shots [-triple] [-track test]` runs windowed with force feedback off. The autopilot laps the track and writes screenshots and a log to `build\shots\`. On Bathurst it shoots named corners on lap 1 and stops after the second (flying) lap; `log.txt` ends with a `final:` line (lap times, wall hits, resets).
- `build\APEXSIM.exe -bench 7680x1440` (or any WxH) renders the autopilot lap offscreen at that resolution, so you can measure triple-screen performance on any monitor. It cycles Low/Medium/High/Ultra in 2-second slices over one lap and writes `build\shots\bench_WxH.txt` (average fps, 1% low, GPU ms average and 99th percentile, draw calls, CPU submit time) plus one screenshot per preset. Other test flags: `-quick` (four shots in 15 s), `-preset 0..3`, `-tod 0..2`, `-fovscale X` and `-seat x,y,z` (inspection only), `-debugview 2..6` (shadow, cascades, cockpit shadow, albedo, normals).
- `tools\trackgen\` (Node.js, no other dependencies) rebuilds `data\tracks\bathurst\` from OpenStreetMap and OpenTopoData: `node tools\trackgen\fetch_osm.mjs` once, then `node tools\trackgen\trackgen.mjs`. Downloads are cached in `tools\trackgen\cache\`. Sources and licences: `data\tracks\bathurst\CREDITS.txt`.
