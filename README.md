# APEXSIM: GT3 cockpit tech demo

The car is the 2026 BMW M4 GT3 EVO (public specs plus GT3 class estimates). The physics runs at 1 kHz internally, with tyres and drivetrain at 4 kHz. Force feedback comes straight from the tyre and rack physics in the same loop. The view is locked to the cockpit, and the three screens use correct off-axis projection.

The plan and milestones are in [PLAN.md](PLAN.md). **Current milestone: M5 (ship the demo).** A first-run setup wizard, an Esc main/pause menu with Settings and Controls screens, a drivable keyboard/gamepad fallback, lap validity (track limits) with a live delta to a saved personal best, an optional minimal HUD and virtual dash offset, the M4 visual fixes, a performance pass, crash-safe force feedback and device-loss recovery, `apexsim.log`, and `package.bat` for the player zip (see the sections below). **M4 (stunning pass): Physically based sky and sun with time-of-day presets, cascaded sun shadows plus a dedicated cockpit shadow map, scanned CC0 PBR materials, eucalyptus trees and trackside scenery, a detailed GT3 cockpit with live screens and working mirrors, bloom and AgX tonemapping, quality presets, dynamic resolution, GPU timing and a benchmark mode. Mount Panorama (Bathurst) is the default track; the flat M1 test circuit is still available with `-track test`.**

## Graphics

**F1 > Display > Graphics** has the quality preset, dynamic resolution, render scale, time of day (morning, midday, golden hour), cloud cover and haze. The F1 panel header shows the GPU time per pass (sky, shadows, mirrors, main, post), draw calls and render scale.

| Preset | MSAA | Sun shadows | Mirrors | Vegetation | Tree LODs (full / reduced / 3D billboard) | Grass |
|---|---|---|---|---|---|---|
| Low (GTX 1660 class) | 2x | 1024, 2 cascades, 110 m | 320x112, every 2nd frame | 45%, 900 m | 18 / 60 / 120 m | off |
| Medium | 4x | 2048, 3 cascades, 160 m | 400x140 | 70%, 1200 m | 24 / 80 / 160 m | 30 m |
| High | 4x | 2048, 4 cascades, 220 m, soft contact-hardening | 512x176 | 100%, 1600 m | 30 / 100 / 200 m | 55 m |
| Ultra | 4x | 3072, 4 cascades, 260 m, 16 taps | 576x200 | 100%, 1800 m | 36 / 120 / 240 m | 60 m |

Benchmark (`-bench WxH`, one autopilot lap of Bathurst, RTX 5070, M5):

| Preset | 7680×1440 avg / 1% low fps | GPU ms avg / p99 | 1920×1080 avg / 1% low fps | GPU ms avg |
|---|---|---|---|---|
| Low | 223.5 / 160.3 | 3.98 / 5.50 | 781 / 479 | 1.06 |
| Medium | 147.0 / 105.9 | 6.23 / 8.77 | 487 / 307 | 1.77 |
| High | 134.9 / 95.4 | 6.85 / 9.95 | 433 / 272 | 2.01 |
| Ultra | 123.9 / 91.8 | 7.50 / 10.51 | 379 / 238 | 2.31 |

(M4 at 7680×1440 High: 129.3 / 89.3 fps, 7.15 ms.) Profiling at High showed the vegetation impostor LODs (1.7 ms), the near-track trees (1.25 ms) and tree shadows (0.4 ms) as the big costs. M5 shades distant foliage and impostors with a light model (no specular terms), skips shading leaf pixels that the sharpened alpha-to-coverage would drop, evaluates cloud shadows and aerial perspective per vertex for regular meshes (not for the dense vegetation, where per-vertex work cost more than it saved), and updates the car screens every second frame above 90 fps. `-benchpreset N` runs the whole lap at one preset; `APEXSIM_VEGDBG` (bits: 1 far, 2 mid, 4 near band off, 8 no grass, 16 no tree shadows, 64 no impostors, 256 no LOD crossfade) and `APEXSIM_VEGIMP=<m>` are profiling switches. Dynamic resolution (on by default after the setup's GPU test) holds the frame-rate goal in the heaviest sections.

M5: tree LODs are chosen per tree (not per chunk) and cross-faded with a complementary screen-space dither over a band of ~15 % of the switch distance, so trees no longer pop at 30 m / 100 m or at the draw distance. Sign boards hash a rounded per-board seed (the old interpolated seed produced per-pixel speckle) and fade their design to its average coverage when it gets small; the chain-link fences use an exact box-filtered wire coverage (no moiré). Cloud shadows are evaluated per vertex. The car's live screens render into a 2048×1024 atlas with mips and large display fonts, sampled anisotropically.

How it stays fast on triple screens: all views (three screens, three mirrors, four shadow cascades) are drawn in one pass each, with the GPU routing each instanced copy to its viewport (`SV_ViewportArrayIndex`), and the static world is split into chunks that are culled per view. Shadows and culling are shared across the screens. GPUs without that feature fall back to one pass per view automatically (`-multipass` forces it for testing).

Assets: the ground, asphalt, concrete, bark and leaf textures are CC0 scans (Poly Haven, ambientCG), BC7/BC5 compressed. Sources and licences are in `data/CREDITS.txt`; `node tools\textures\build_textures.mjs` rebuilds them.

## Run

```
build.bat                 (only if you changed code)
build\APEXSIM.exe
```

It opens fullscreen on the primary display (your 7680×1440 Surround setup); a display 4:1 or wider uses the triple-screen layout automatically. The first start (no `setupDone` in `apexsim.ini`) shows the setup wizard, later starts the main menu. The car waits on the grid while a menu is open.

| Key | Action |
|---|---|
| Esc | Main / pause menu: Drive, Back to the grid, Restart session, Settings, Controls, Setup wizard, Quit |
| F1 | Developer panels (telemetry, live physics tuning, every FFB slider, GPU pass timings) |
| F5 | Back to the grid |
| P | Pause |
| F11 | Fullscreen / windowed |
| Q / E (or bound paddles) | Shift down / up |
| W/A/S/D or arrows, or an Xbox pad | Driving with no wheel |

## Setup wizard (about 2 minutes)

1. **Welcome:** the detected display (single, or one Surround/Eyefinity surface = triples), wheel and GPU.
2. **Screen and FOV:** screen size as diagonal + aspect preset, or width × height in cm; eye distance; bezel (triples). The resulting true FOV is shown and the cockpit view behind the panel updates live. Virtual dash offset and minimal HUD (both automatic: on for one screen, off for triples).
3. **Wheel and pedals:** the force-feedback wheel is found and bound (X axis); **Detect** binds throttle, brake, clutch and the paddles.
4. **FFB and rotation:** rotation check (turn the wheel a quarter turn, it must read 90°; **Measure** suggests the right wheelbase rotation if not), **Test pulse** (must turn right), **Calibrate direction**.
5. **Graphics:** choose a frame-rate goal (60/90/120/144) and run the 3-second GPU test. It measures every preset and picks the highest one that should hold the goal in the busiest bush (1.5× headroom over the grid view), with dynamic resolution on as a safety net.

Everything is reachable later in **Esc > Settings** (Display & FOV, Graphics, Controls, Force feedback, Car, Audio) and **Esc > Controls**. Settings are saved to `apexsim.ini` next to the exe whenever a menu closes and on exit.

## Keyboard and gamepad

Without a wheel the car is meant to be genuinely drivable. `src/sim/assist.*` turns the stick or keys into steering through a *virtual wheel*: the lock is limited to what the front tyres can use at the current speed (kinematic angle for the available grip plus the peak slip angle), it turns in more slowly at speed and returns quickly, optional counter-steer help points the front wheels along the velocity in a slide, and an automatic gearbox (default: on whenever no wheel is bound; paddles/keys still work) upshifts at the shift light and blips down early under braking. Keyboard throttle and brake are ramped. All of it is adjustable in Esc > Settings > Controls, which also lists the default bindings.

`physics_test.exe -pad` drives Bathurst headlessly through the same code: the autopilot plays a human on a gamepad (120 ms reaction delay, 1/64 stick resolution; the second run uses digital keyboard pedals).

## Laps

A lap is invalid when all four wheels are beyond the white line and the kerb (the GT3 track-limits rule, 50 ms grace). Invalid laps never count as bests. The personal best per track (time plus a 10 m delta trace) is saved to `personal_best_<track>.txt` next to the exe; the HUD shows the live delta to it. A notice flashes on a cut and on a new personal best.

## Robustness and logs

- `apexsim.log` next to the exe: version, Windows build, command line, GPU and VRAM, display, settings, input devices, audio state, benchmark result, warnings and errors.
- Force feedback is zeroed on every exit path: normal exit, unhandled exceptions (`SetUnhandledExceptionFilter`), `std::terminate`, abort, pure virtual calls and Windows session end all stop the effects and send `DISFFC_STOPALL`.
- GPU device removed or reset: the renderer, the GPU side of the scene and ImGui's DX11 backend are rebuilt in place. Window resizes, monitor changes (borderless fullscreen refits) and minimising (pauses the car) are handled.
- Device hot-plug: `WM_DEVICECHANGE` triggers an input rescan, and FFB fades in again on the re-found wheel. The audio device is checked every 5 s and reopened if it went away.
- Missing data files: a clear message listing them instead of a crash.
- Compiled shaders are cached in `shadercache\` next to the exe: the first start compiles for several seconds, later starts load in milliseconds.

## Packaging

`package.bat` builds Release and assembles `dist\APEXSIM\`: APEXSIM.exe, `data\` **without** `data\sounds\`, README_PLAYER.txt (setup, controls, credits and licences), `licenses\` and a warm shader cache. It zips that to `dist\APEXSIM-demo.zip`. The shipped sound is the procedural synth; local recordings in `data\sounds\` are never packaged.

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
- `build\APEXSIM.exe -test -uishots` screenshots every menu screen, settings tab and wizard step (including the GPU test) to `build\shots\ui_*.png`. `-test -autodrive -robust` injects faults while driving (GPU device lost, input rescan, audio device closed, resizes, minimise) and logs the recovery to `apexsim.log`. More M5 flags: `-at <metres>` (start further along the track), `-hud -1|0|1`, `-vdash -1|0|1`, `-wizard`, `-dynres`.
- `build\APEXSIM.exe -test -autodrive -shots [-triple] [-track test]` runs windowed with force feedback off. The autopilot laps the track and writes screenshots and a log to `build\shots\`. On Bathurst it shoots named corners on lap 1 and stops after the second (flying) lap; `log.txt` ends with a `final:` line (lap times, wall hits, resets).
- `build\APEXSIM.exe -bench 7680x1440` (or any WxH) renders the autopilot lap offscreen at that resolution, so you can measure triple-screen performance on any monitor. It cycles Low/Medium/High/Ultra in 2-second slices over one lap and writes `build\shots\bench_WxH.txt` (average fps, 1% low, GPU ms average and 99th percentile, draw calls, CPU submit time) plus one screenshot per preset. Other test flags: `-quick` (four shots in 15 s), `-preset 0..3`, `-tod 0..2`, `-fovscale X` and `-seat x,y,z` (inspection only), `-debugview 2..6` (shadow, cascades, cockpit shadow, albedo, normals).
- `tools\trackgen\` (Node.js, no other dependencies) rebuilds `data\tracks\bathurst\` from OpenStreetMap and OpenTopoData: `node tools\trackgen\fetch_osm.mjs` once, then `node tools\trackgen\trackgen.mjs`. Downloads are cached in `tools\trackgen\cache\`. Sources and licences: `data\tracks\bathurst\CREDITS.txt`.
