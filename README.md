# APEXSIM: GT3 cockpit tech demo

> **Personal test project, no commercial intent.** This repository includes third-party material used only for personal, non-commercial testing: the car model "BMW M4 GT3 EVO" by VTX (Sketchfab, CC BY-NC-SA 4.0; see `data/cars/bmw_m4_gt3/model/LICENSE.txt`) and placeholder engine audio extracted from a public onboard video by Fabio Rauer (see `data/sounds/NOTICE.txt`). BMW and related marks belong to their owner; this project is not affiliated with or endorsed by BMW or the original authors. Rights holders can open an issue to have material removed. Any future release will use commercially licensed or original assets.

The car is the 2026 BMW M4 GT3 EVO (public specs plus GT3 class estimates). The physics runs at 1 kHz internally, with tyres and drivetrain at 4 kHz. Force feedback comes straight from the tyre and rack physics in the same loop. The view is locked to the cockpit, and the three screens use correct off-axis projection.

The plan and milestones are in [PLAN.md](PLAN.md). **Milestones M0-M7 are done; the final polish pass is done too** (quieter, non-hollow wind; readable golden-hour cabin with eye adaptation; a cheaper Low road; a live interior mirror; see "Polish" below). **Polish 2** fixes the interior mirror and adds speed and atmosphere: translational motion blur on the side screens, wheel dust, tyre smoke, edge dust and sunlit particulates, sun shafts, film grain, catch-fence posts and precast wall joints (see "Polish 2" below). M7 (track surface): NSW 5 m DEM elevation and cambers, a shared road surface map (grip, micro-bumps, audio, shader) and an optimised racing line; see "Track surface" below.** M6: real car model (private), see "Real car model" below. M5 (ship the demo): A first-run setup wizard, an Esc main/pause menu with Settings and Controls screens, a drivable keyboard/gamepad fallback, lap validity (track limits) with a live delta to a saved personal best, an optional minimal HUD and virtual dash offset, the M4 visual fixes, a performance pass, crash-safe force feedback and device-loss recovery, `apexsim.log`, and `package.bat` for the player zip (see the sections below). **M4 (stunning pass): Physically based sky and sun with time-of-day presets, cascaded sun shadows plus a dedicated cockpit shadow map, scanned CC0 PBR materials, eucalyptus trees and trackside scenery, a detailed GT3 cockpit with live screens and working mirrors, bloom and AgX tonemapping, quality presets, dynamic resolution, GPU timing and a benchmark mode. Mount Panorama (Bathurst) is the default track; the flat M1 test circuit is still available with `-track test`.**

## What to try first

1. Run `build\APEXSIM.exe`. The setup wizard runs on the first start. Pick your 120 fps goal in its last step and let the 3-second GPU test choose the preset (High on the RTX 5070 at 7680x1440).
2. **Esc > Drive**, then do two or three laps of Bathurst at your own pace. The tyres warm up over the first lap.
3. Listen at the top of Conrod Straight (about 280 km/h). The engine stays in front, and the wind is a soft, low roar under it, with no whistle and no level wander. **F1 > Audio** has the levels.
4. **Esc > Settings > Graphics > Time of day > Golden hour**, then drive into the low sun up the Mountain. The cabin, the cage and the dash stay readable, and the exposure lifts a little in the shade of the trees.
5. Glance up and to the right at the interior mirror (Medium and above): it is live now, alongside the door mirrors and the rear camera screen on the dash.
6. Rough old surface on the Mountain, smooth Conrod: feel it in the rim. Ride the kerbs at the Cutting and Forrest's Elbow.
7. If the frame rate dips, turn on dynamic resolution or go one preset down. Low now has a cheaper road material for GTX 1660 class cards.

## Graphics

**F1 > Display > Graphics** has the quality preset, dynamic resolution, render scale, time of day (morning, midday, golden hour), cloud cover and haze. The F1 panel header shows the GPU time per pass (sky, shadows, mirrors, main, post), draw calls and render scale.

| Preset | MSAA | Sun shadows | Mirrors | Vegetation | Tree LODs (full / reduced / 3D billboard) | Grass |
|---|---|---|---|---|---|---|
| Low (GTX 1660 class) | 2x | 1024, 2 cascades, 110 m | 320x112, every 2nd frame, interior mirror dark glass | 45%, 900 m | 18 / 60 / 120 m | off |
| Medium | 4x | 2048, 3 cascades, 160 m | 400x140, interior mirror every 2nd frame | 70%, 1200 m | 24 / 80 / 160 m | 30 m |
| High | 4x | 2048, 4 cascades, 220 m, soft contact-hardening | 512x176, interior mirror every 2nd frame | 100%, 1600 m | 30 / 100 / 200 m | 55 m |
| Ultra | 4x | 3072, 4 cascades, 260 m, 16 taps | 576x200, interior mirror every 2nd frame | 100%, 1800 m | 36 / 120 / 240 m | 60 m |

Benchmark (`-bench WxH`, one autopilot lap of Bathurst, RTX 5070, after the polish pass, with the real car model and M7's Bathurst):

| Preset | 7680×1440 avg / 1% low fps | GPU ms avg / p99 | 1920×1080 avg / 1% low fps | GPU ms avg |
|---|---|---|---|---|
| Low | 192.6 / 148.4 | 4.67 / 5.96 | 639 / 412 | 1.33 |
| Medium | 136.9 / 105.6 | 6.75 / 8.76 | 424 / 296 | 2.05 |
| High | 127.0 / 100.1 | 7.32 / 9.54 | 387 / 268 | 2.26 |
| Ultra | 120.0 / 93.2 | 7.83 / 10.20 | 351 / 247 | 2.50 |

History at 7680×1440 (avg / 1% low fps):

| Version | Low | High |
|---|---|---|
| M5, procedural cockpit | 223.5 / 160.3 | 134.9 / 95.4 |
| M7, real car model (measured during polish, before the Low road change) | 182.8 / 141.1 | 126.3 / 99.2 |
| Polish | 192.6 / 148.4 | 127.0 / 100.1 |
| Polish 2 (motion blur, particles, sun shafts, grain; same-session baseline 191.7 / 149.3 and 126.1 / 99.8) | 193.5 / 148.6 | 124.0 / 98.5 |

Polish 2 at 7680×1440 (avg / 1% low fps, GPU ms avg): Low 193.5 / 148.6 (4.67), Medium 133.9 / 103.7 (6.92), High 124.0 / 98.5 (7.52), Ultra 116.2 / 90.6 (8.12). The same-session baseline was Medium 135.7 / 107.3, High 126.1 / 99.8 and Ultra 119.3 / 93.4. A whole lap at High (`-benchpreset 2`) measured 128.4 / 100.1 with everything on and 128.1 / 101.0 with `APEXSIM_FXDBG=7`. Particles cost about 0.01 ms because they are lit per vertex. The post pass costs +0.2 ms on High: about 0.1 ms is the motion blur on the side screens, and the sun shafts cost nothing while no screen sees the sun. 1920×1080: High 313-318 fps, 2.39 ms GPU (2.31 ms with the effects off). The 1% lows at 1080p sat at about 100 fps in this session with or without the new effects (CPU / background load at 300+ fps), so they are not comparable with the table above.

The polish pass made Low's road material cheaper: Low GPU time fell from 4.84 to 4.65 ms. It also added the interior mirror on Medium and above: +0.04 ms on High (High without it, `APEXSIM_INTMIRROR=0`, ran 128.0 / 100.2). Run-to-run noise is about ±1 fps. (M4 at 7680×1440 High: 129.3 / 89.3 fps, 7.15 ms.) M6 with the real car model (457k triangles, 41 draw groups), same run: 7680×1440 Low 190.3 / 148.2, Medium 139.8 / 108.7, High 129.6 / 101.6, Ultra 121.3 / 93.8 fps (High GPU 7.16 ms); 1920×1080 High 397 / 278 fps. The procedural cockpit measured 131.7 / 93.4 fps at 7680×1440 High in the same session. Profiling at High showed the vegetation impostor LODs (1.7 ms), the near-track trees (1.25 ms) and tree shadows (0.4 ms) as the big costs. M5 shades distant foliage and impostors with a light model (no specular terms), skips shading leaf pixels that the sharpened alpha-to-coverage would drop, evaluates cloud shadows and aerial perspective per vertex for regular meshes (not for the dense vegetation, where per-vertex work cost more than it saved), and updates the car screens every second frame above 90 fps. `-benchpreset N` runs the whole lap at one preset; `APEXSIM_VEGDBG` (bits: 1 far, 2 mid, 4 near band off, 8 no grass, 16 no tree shadows, 64 no impostors, 256 no LOD crossfade) and `APEXSIM_VEGIMP=<m>` are profiling switches. Dynamic resolution (on by default after the setup's GPU test) holds the frame-rate goal in the heaviest sections.

M5: tree LODs are chosen per tree (not per chunk) and cross-faded with a complementary screen-space dither over a band of ~15 % of the switch distance, so trees no longer pop at 30 m / 100 m or at the draw distance. Sign boards hash a rounded per-board seed (the old interpolated seed produced per-pixel speckle) and fade their design to its average coverage when it gets small; the chain-link fences use an exact box-filtered wire coverage (no moiré). Cloud shadows are evaluated per vertex. The car's live screens render into a 2048×1024 atlas with mips and large display fonts, sampled anisotropically.

How it stays fast on triple screens: all views (three screens, three mirrors, four shadow cascades) are drawn in one pass each, with the GPU routing each instanced copy to its viewport (`SV_ViewportArrayIndex`), and the static world is split into chunks that are culled per view. Shadows and culling are shared across the screens. GPUs without that feature fall back to one pass per view automatically (`-multipass` forces it for testing).

Assets: the ground, asphalt, concrete, bark and leaf textures are CC0 scans (Poly Haven, ambientCG), BC7/BC5 compressed. Sources and licences are in `data/CREDITS.txt`; `node tools\textures\build_textures.mjs` rebuilds them.

## Real car model (M6, private)

When the user's local BMW M4 GT3 EVO glTF is present, it replaces the procedural cockpit; without it everything is exactly as before (the public demo never contains it). It is a third-party model (CC BY-NC-SA, trademarks): it is never committed (`.gitignore`: `data/cars/*/model/`) and only `package.bat private` bundles it.

- **Where it is found:** `data\cars\bmw_m4_gt3\model\` (`source\bmw_m4_gt3_evo.glb`, as `package.bat private` lays it out), then `%APEXSIM_ASSETS%` (`bmw_m4_gt3_evo\source\`, `source\` or the folder itself), then `%USERPROFILE%\Documents\apexsim_assets\bmw_m4_gt3_evo\source\`. `-nomodel` (or `APEXSIM_NOMODEL=1`) forces the procedural cockpit, e.g. for A/B benchmarks.
- **Cache:** the first start parses the .glb with cgltf (`third_party/cgltf`, v1.14, MIT), flattens the node hierarchy into car space, merges the meshes per part and material, bakes per-vertex AO and sky visibility through the glass, masks brand marks out of the texture atlases and compresses them with texconv (BC7 / BC5; RGBA8 + mips when texconv is not there). The result goes to `data\cars\bmw_m4_gt3\model\cache\` (about 7 s once, about 0.05 s to load afterwards; rebuilt when the .glb, the axle/CoG inputs in `car.ini` or the bake version change). `package.bat private` ships the cache with the model.
- **Alignment:** found from the four tyres: their centres put the axles on the physics wheelbase (the model measures 2.917 m, scale 1.000), the tyre bottoms on the ground at the CoG height; the model is Y-up and right-handed, so X is mirrored into our left-handed car space. Model tracks 1.684 / 1.680 m and tyre radius 0.349 m against the physics 1.70 / 1.66 m and 0.34 / 0.355 m (wheels are only drawn into the mirrors).
- **Eye point:** taken from the model: on the steering wheel's centre line (x = -0.308 m, 6 cm inboard of the procedural eye), 0.17 m above and 0.54 m behind the wheel centre at the default seat (head against the headrest, about 0.19 m under its top). The seat offsets in the settings stay relative to it, so the default seat (-13.6 cm, -1 cm) gives that eye. The real car's cabin is tighter than the procedural one: the padded cage bar at the top of the windscreen sits about 2 degrees above the eye line and the dash top about 7 degrees below, which matches the proportions of the onboard reference frames.
- **Livery and logos:** the body uses the generic steel-blue paint; decals, banners, number plates, the data-logger plate, sponsor panels, the steering-wheel hub decals and the baked digit fields are not drawn, the harness straps are plain, and the button/decal atlases that kept parts use have their brand lettering and roundels painted out at bake time.
- **Live parts:** the steering wheel group turns about the wheel's own face normal through its centre; the Bosch-style display and the rear-view camera screen (right of the display, as in the real car) show the live dash and the rear camera; the 10 shift LEDs above the display and the two LED rings on the wheel run the shift-light pattern (blue flashing on the limiter); the three knob rings on the wheel show TC, ABS and MAP positions; the pit/fuel/light LEDs are off; the door mirror glass uses the mirror views with the M5 auto-aim (the housings are kept out of the mirror views). The interior mirror is live on Medium and above (see "Polish").

## Track surface (M7)

- **Elevation:** NSW Spatial Services' state-wide 5 m DEM (`NSW_5M_Elevation` ImageServer, CC BY 4.0, © Spatial Services, NSW Department of Customer Service). `tools\trackgen\nsw5m.mjs` downloads it as float32 GeoTIFF tiles at the service's native pixel and caches them in `tools\trackgen\cache\`. The road profile is a robust line fit across the middle half of the road every 2 m, then a ±14 m running median and a 12 m Gaussian. Heights are the DEM's own AHD values, with no rescaling. The result is 699.9–874.0 m, a 174.1 m change (published: 174 m). The steepest 20 m grade is 16.2 % at the Dipper (published: 1 in 6.13). The lap is 6210 m along the road (published: 6.213 km). Conrod Straight falls 81 m from Forrest's Elbow to the Chase, with its hump at ~4.7 km. The start/finish is at 703 m and Murray's is the lowest point. Cambers are the DEM cross-slope, filtered. The 5 m DEM also sees cutting and fill slopes on hillsides, so the cambers are scaled and soft-limited to about ±1.7°. `node tools\trackgen\trackgen.mjs` prints all of these checks, plus elevation, grade and camber at every named corner.
- **1 m LiDAR drop-in:** put ELVIS (elevation.fsdf.org.au) NSW 1 m DEM tiles in `Documents\apexsim_assets\nsw_lidar\` (or `%APEXSIM_ASSETS%\nsw_lidar\`) and re-run trackgen; they are used wherever they cover the road.
  - **Formats:** float32 GeoTIFF (uncompressed, deflate or LZW, with predictor 2 or 3; strips or tiles) or ESRI ASCII grid (`.asc`, with an optional `.prj`).
  - **Coordinates:** MGA zone 55, GDA94 or GDA2020. The reader (`tools\trackgen\dem_local.mjs`) applies the ICSM GDA94↔GDA2020 shift (1.5 m here).
  - **Fallbacks:** a tile that can't be read is skipped with a message, and the 5 m DEM covers everything else.
  - **Cambers:** with LiDAR, the fitted cross-slope is used directly (up to ±4°).
  - **Self-test:** `node tools\trackgen\dem_selftest.mjs`.
- **Surface map** (`src\track\surface_map.*`): one deterministic map of the road, built at load from the geometry, the racing line and `track.ini [surface]`. Its rows are every 0.5 m along the track and its columns every 0.3 m across it. It holds:
  - the rubbered racing line (two tyre tracks)
  - dust and marbles off the line (marbles on the outside in corners)
  - repair patches (more on older surfaces)
  - paving joints (staggered per 3.6 m lane, plus lane joints)
  - braking zones (found from the line's speed profile)
  - surface age per section: the Mountain is old and bumpy, Conrod and Pit Straight are smoother

  The same bytes are used by four systems:
  - **Tyres:** grip multiplier (rubber ×1.025, dust/marbles ×0.935, painted lines ×0.88, fresh patch ×0.99; kerbs unchanged at 0.95).
  - **Wheel contact:** micro-bump height. This is fine texture, 2-10 m waviness that grows with surface age, rounded 1–2.6 mm joint dips, patch edges and quasi-periodic braking ripples. It contains nothing shorter than ~0.3 m, so the 4 kHz contact can't alias, and the steering torque is box-averaged over the substeps before the 1 kHz FFB loop.
  - **Audio:** road roar follows the roughness (about +2.5 dB on the old surface), and each joint crossing gives one soft low thump per wheel. There is no periodic modulation and no extra hiss.
  - **Shader:** the map is uploaded as textures t38/t39. They drive the darker rubbered line, lighter dusty edges, patches with sealed edges, joints, braking-zone tyre marks and an older, bleached look on the Mountain.
- **Racing line:** `physics_test -bakeline bathurst` optimises the line for minimum lap time and writes `data\tracks\bathurst\line.csv`. It runs coordinate descent on smooth ±40 m lateral bumps over a quasi-steady-state speed model, starting from the minimum-curvature line, and takes about 7 s. Bumps that would leave the road are rejected rather than clamped, so the line has no kinks. The file is keyed by a geometry hash; if the track is regenerated, the loader falls back to minimum curvature until the line is re-baked. The autopilot, the rubbered line and the renderer all use it.
  - **Controller:** the autopilot now measures its error against the line's own nearest point and arc length. Lateral error dropped from ~2 m to under 0.7 m in corners. Its speed profile accounts for camber and scales with tyre temperature grip, and its driver margin went from 0.69 to 0.75 µ.
  - **Result:** headless laps went from 2:14.54 to 2:08.5 (0 wall hits, 0 resets).

## Polish (final pass)

- **Wind noise:** the old wind voice was white noise through a 3-pole low-pass that opened up to 1.3 kHz. That made a flat band with a cliff edge, which sounded hollow and whistly at speed. The new voice is pink-ish noise through first-order filters only: a high-pass at 80 Hz, a low-pass that opens slightly with speed (470 Hz at 150 km/h, 610 Hz at 280 km/h), a fixed pole at 1.7 kHz and a high shelf above 800 Hz that deepens with speed (-2.5 to -6 dB). It has no gust modulation at all, and at 280 km/h it is about 7 dB(A) quieter than before. `audio_test -wind` checks it at 150, 220 and 280 km/h:
  - no spectral peak more than 4 dB above the 1/3-octave envelope (measured +0.9 dB)
  - 0.5-1.5 kHz at least 6 dB below 0.1-0.4 kHz (measured -6.9 to -7.4 dB; the old voice measured -3.6 to +0.1 dB)
  - no hiss above 3 kHz (-32 dB)
  - envelope modulation within 1.2x of a phase-randomised stationary copy of itself, with no concentrated rate
- **Golden-hour cabin:**
  - The cabin's indirect light gets 1.2x at every time of day and up to 1.6x more for a low sun, about 2.6x in all at golden hour.
  - A lift-only eye adaptation adds the rest. The renderer meters the view out of the car: the 60th-95th percentile band of the smallest bloom level, read back without stalling. When that view is dim, the exposure rises by up to +0.7 EV, adapting over about 1 s. It never drops below the time-of-day exposure, so midday renders as before (measured: identical outside brightness).
  - In the golden-hour shade the cabin went from about 6/255 to 15-20/255 and the outside from 30 to 35-40. The dash is readable at all three times of day.
- **Low preset road:** on Low (`Quality::cheapRoad`), the asphalt takes one scan sample (no anti-tiling, no close-range detail) plus the surface map, and the procedural noise terms use their means. That is about 10 fewer texture fetches. The other presets are unchanged.
- **Interior mirror:** this is a 4th slot in the mirror atlas. The glass is fitted from the model and aimed through the middle of the rear window. Its view also draws the cabin (cage, seat) behind the driver, at 0.6x the mirror draw distance and without trees. It renders every second frame, and the mirror projections are now recomputed every frame, so a slot that is not redrawn stays registered to the glass. That also fixes Low's every-second-frame door mirrors. It costs about 0.04 ms on High (0.1 ms at the full rate). `APEXSIM_INTMIRROR=0` turns it off for A/B profiling.

## Polish 2: speed, atmosphere, interior mirror

- **Interior mirror fix:** the glass is re-aimed by about 19 deg (straight back through the rear window), but its housing stays where the model has it. Turning the glass buried one end in the housing, and the housing crossed the re-aimed mirror plane, so a black slab covered part of the view. Now the glass stays in place in its housing. The shader intersects the eye ray with the re-aimed mirror plane (`mirrorPlane3`), so the image is still the re-aimed mirror's, and the slot renders with a 30 % margin. The interior mirror's near plane also sits 15 cm into the cabin, so the housing and the headliner just behind the glass are clipped. Now it shows the rear window, the road behind and the cage bars, with the driver's seat at one edge.
- **Motion blur (speed):** translational only. Each world pixel is blurred along its screen motion while the eye travels for a 1/100 s shutter. Rotation is excluded (the eyes stabilise it), so corners and head motion do not smear. It is folded into the tonemap pass and reads the MSAA depth (sample 0). The car (a box in car space), anything nearer than 2.2 m and the sky stay sharp, and taps that land on the cockpit are skipped, so the cabin never bleeds into the view. Blur is capped at 3 % of the screen height. The side screens get the full weight; the centre screen gets half on Ultra and none on High / Medium (gaze stays sharp ahead, and this saves a third of the cost). Taps: Medium 6, High 8, Ultra 12, Low off.
- **Particles** (`src/render/particles.cpp`, `data/shaders/particles.hlsl`): CPU-simulated and drawn as one instanced draw per pass (main views and mirrors), premultiplied, depth-tested, no sorting. They are lit per vertex (shadowed sun with a forward-scattering phase, sky ambient, aerial perspective) and faded against the ground and near the eye (soft).
  - Wheel dust on grass / gravel / dirt (per-wheel surface from the sim snapshot, read-only), thrown up, outward and back.
  - Tyre smoke on lock-ups, wheelspin and big slides (slip ratio > 0.16 or slip angle > 9 deg on asphalt / kerb).
  - Faint dust drifting in the wind along the track edges ahead.
  - Floating particulates / pollen in a box around the eye. They are nearly invisible in the shade, glint toward the sun and are streaked by the motion relative to the eye (a speed cue).
  - Budget: Low 600 particles and no motes; Medium 1500 / 350 motes; High 3000 / 500; Ultra 4000 / 1000.
- **Sun shafts:** a quarter-resolution mask of the sky near the sun (depth = far, capped so the sun disk does not dominate), radially blurred toward the sun in each screen (16 jittered taps). Light streams between the cage bars, pillars and the trees at golden hour. It is skipped entirely while no screen sees the sun (most of a midday lap). Medium and above.
- **Film grain:** fine, per frame, mid-tones only (Medium and above). Low keeps the original tonemap shader (a separate variant without the effects).
- **Trackside speed cues:** the catch fences have intermediate posts every 3.2 m, and the concrete walls are precast 3 m units with a dark sealed joint and a slight tone change per unit. Regular, close verticals stream past on Conrod and the Mountain.
- **Inspection / profiling:** `APEXSIM_FXDBG` (bits: 1 no motion blur, 2 no sun shafts, 4 no particles); `APEXSIM_PARTTEST=1` (the left wheels kick up dirt) or `=2` (the rear wheels smoke) for screenshots.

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

Everything is reachable later in **Esc > Settings** (Display & FOV, Graphics, Controls, Force feedback, Car, Audio with the equaliser, Motion) and **Esc > Controls**. Settings are saved to `apexsim.ini` next to the exe whenever a menu closes and on exit.

## Profiles & sharing with a friend

**Esc > Profiles** (also **Settings > Profiles...**) saves your settings as named profiles so you can test set-ups side by side and send one to a friend. A profile is one readable `.ini` file in the `profiles` folder next to `APEXSIM.exe`. It has the same keys as `apexsim.ini`, plus a header with the name, notes, dates, the APEXSIM build and the rig it was saved on.

- **Save current as new** (name + notes), **Overwrite with current**, **Load...**, **Rename**, **Duplicate**, **Delete** (confirmed in the menu), **Open profiles folder**. The active profile shows in the menu, with "modified since load" once you change something.
- **Loading** applies immediately, with no restart. You tick what to apply: Force feedback, Audio & EQ, Motion & camera, Car & assists, Graphics & HUD, Display & seat, and Controls & wheel hardware (bindings, wheelbase rotation, FFB direction). A profile from your own PC applies everything by default. A profile from another PC leaves Display and Controls unticked, because those belong to the rig. If the wheel is different too, "Keep my own FFB strength" is ticked, so your gain, torque reference and output limit stay yours. Fullscreen/windowed never comes from a profile.
- **Safe to share:** every value is range-checked on load. Unreadable or non-finite values keep your current setting, and numbers are clamped to the menu ranges (for example, FFB gain at most 1.5 and output limit at most 1). The load panel says how many values were fixed. Unknown keys from older or newer builds are ignored, and they are kept when you overwrite the profile.

**Sending your settings to Carl:**
1. Esc > Profiles, select your profile (or **Save current as new** first), then click **Export for sharing**. This writes `APEXSIM_<name>.ini` to your Desktop and shows the path (**Show in Explorer**). **Export to...** lets you pick another folder.
2. Send that one file to Carl by e-mail or chat.
3. Carl either clicks **Import...** in Esc > Profiles and picks the file, or drops it into his `profiles` folder next to `APEXSIM.exe` (**Open profiles folder** opens it). Then he selects it and clicks **Load...**. By default his screen geometry, seat, bindings and wheel direction stay his; your FFB effects, EQ, motion, assists and graphics are applied. If his wheel is a different model, his own FFB strength stays too.

`build\profile_test.exe` checks it all headless: a save, load and compare round trip of every key, folder operations, a hostile file plus a 3000-input fuzz run, cross-PC defaults and the "modified" marker. Test runs (`-test`) use `shots\profiles` instead of the real folder.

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

`package.bat` builds Release and assembles `dist\APEXSIM\`: APEXSIM.exe, `data\` **without** `data\sounds\`, README_PLAYER.txt (setup, controls, credits and licences), `licenses\` and a warm shader cache. It zips that to `dist\APEXSIM-demo.zip`. The shipped sound is the procedural synth; local recordings in `data\sounds\` are never packaged, and neither is any `data\cars\*\model\` (the public package fails if one slips in).

`package.bat private` makes `dist\APEXSIM-PRIVATE\` and `dist\APEXSIM-demo-PRIVATE-do-not-distribute.zip` for personal use: the same plus `data\sounds\`, the car model from `%APEXSIM_ASSETS%\bmw_m4_gt3_evo` (default `%USERPROFILE%\Documents\apexsim_assets`) in `data\cars\bmw_m4_gt3\model\` and its preprocessed cache (so the first start does not rebake).

## Sound

All car audio is synthesised while you drive (no recordings needed): the twin-turbo inline-6 with turbo, blow-off, pops, shift and limiter effects; the tyres, which go hiss, scrub, squeal as the slip approaches and passes peak grip (front and rear sound different and are panned); and road, kerb, wind, straight-cut gearbox whine, ABS, impacts and gear clunks. Volumes are in **F1 > Audio**. With no audio device the sim runs silently.

**Levels and equaliser** (**Esc > Settings > Audio**, and the same panel in **F1 > Audio**, which does not pause the car):

- Levels: master, engine, tyres, effects, and road roar and wind inside the effects group.
- Equaliser: a 31-band graphic EQ on the final mix, after the mix and before the limiter (`src/audio/graphic_eq.h`). It has ISO 1/3-octave centres from 20 Hz to 20 kHz, ±12 dB per band, an output gain of ±12 dB, and presets: Flat (reset), Deep tones (more bass), Less wind / hiss, Headphones.
  - The live curve above the sliders is the exact response that will be applied. Right-click a slider to zero that band.
  - Each band is a constant-Q RBJ peaking biquad (1/2-octave bandwidth). Because neighbouring bands overlap, an interaction matrix plus two refinement passes turns the slider curve into filter gains, so the response passes through every slider value: within 0.002 dB at the centres for smooth curves, and within 0.3 dB of the neighbours between centres.
  - Filter gains glide over 25 ms, so dragging a slider never zippers. A band that is flat and settled is bypassed, so a flat EQ is bit-exact and costs nothing. A full 31-band curve adds about 0.6 % of one core.
  - The EQ is saved in `apexsim.ini` under `[audio.eq]` (`on`, `preamp`, and `band01`..`band31` for 20 Hz..20 kHz).
  - `audio_test -eq` runs the checks: centre accuracy at 48 and 44.1 kHz, sine measurements, bit-exact flat, slider-drag zipper energy, decay to zero with no denormals, NaN settings, and CPU.

## Head and body motion (static rig)

On a static rig the view is the only motion cue. **Esc > Settings > Motion** has the controls.

- **Head motion:** an overall strength plus lateral, longitudinal and vertical channels (1 = default, 0 = off). The head is a damped spring on the chassis (`src/sim/head_motion.h`). It is driven by the g at the eye point: the CoG acceleration plus the rotational terms, minus gravity. It runs at 1 kHz in the sim thread and is interpolated like the car pose, so it has no frame-rate jitter.
  - Each channel has a 15 Hz pre-filter and a high-pass. Sustained g gives a held offset that recentres over about 3.5 s (1.2 s vertical).
  - Default strengths:

    | Channel | Displacement | Spring | Rotation |
    |---|---|---|---|
    | Lateral | 2.5 cm at 2 g | 1.6 Hz | the head rolls toward the outside of the corner, 48°/m of sway |
    | Longitudinal | 3 cm at 2 g | 1.8 Hz | the head nods forward under braking, 60°/m: the visible dive and squat |
    | Vertical | 3.5 cm per g change | 2.5 Hz, slightly bouncy | a slight nod at compressions |

  - Soft limits: 7 cm of sway and surge, 5 cm of heave, 4° of roll, 5° of pitch.
- **Body roll / pitch visibility** (default 2.0): scales the car's suspension roll and pitch as drawn, with the cockpit and the view moving together so the horizon tilts. 1 = physical. A GT3 is stiff: on the autopilot lap it measures 0.7° of roll at 2.4 g and 0.23° of dive, which is invisible at the true FOV. 0 = the view stays level with the road. The attitude is low-passed at 2.5 Hz (the body's own roll / pitch modes), so wheel movement under a still body (texture, joints, kerb ridges, wheel hop) is not drawn as body rotation.
- **Camera vibration** (default 0.35): physically driven, no noise generator (`src/sim/head_motion.h` `ChassisVib`, 1 kHz in the sim thread): the chassis' own 4-25 Hz motion through seat and neck resonators, and the structure-borne 15-45 Hz buzz from the four suspension forces. The fast part is shown as eye heave only (soft-limited to 2.5 mm); the view's rotation gets only the nod / roll below 5 Hz (soft-limited to 0.15°). See "Feel pass 2".
- **Gaze stabilisation:** the view is counter-rotated by the part of the chassis' own pitch / roll above ~5 Hz (`GazeStab`), as a driver's eyes do (vestibulo-ocular reflex). The cockpit keeps its physical vibration in the view; the world outside stays steady.
- The composition is one function shared by the renderer and `physics_test` (`src/sim/camera_motion.h`), so what is measured is what is drawn.
- **View pitch** (Settings > Display, -15 to +10 degrees, default 0): turns the head about the eye, as if lowering or raising the chin. The screens turn with it, so the triple-screen projection stays correct. **Look to apex** (0-1, default off) turns the head toward where the front wheels point, smoothed over 0.25 s.

## Feel pass: tyres, force feedback, vibration, sound

- **Tyre model** (`src/physics/tyre.*`, `car.cpp`):
  - **Relaxation length** follows the tyre's local cornering stiffness and load. It is unchanged on centre and about 15 % shorter once the fronts slide (`physics_test` "tyre transient"), so a slide answers counter-steer sooner.
  - **Peak slip angle** grows gently with load (exponent 0.10).
  - **Camber thrust** is an equivalent slip angle, so it saturates with the rest of the lateral force.
  - **Pneumatic trail** scales with contact-patch length (about sqrt(Fz)). The rim still goes about 15 % light at the grip peak.
  - **Carcass stiffness** follows pressure and tread temperature (mild).
  - **Tyre envelope:** the patch rides the road averaged over 14 cm. A ridge, joint or kerb edge tilts the contact force, which pushes the hub back and, through the 6.5 cm kingpin offset at the hub, kicks the rack.
  - **ABS** now works down to 1.5 m/s. It used to cut out at 3 m/s, which locked the wheels for the last metres of every stop.
- **Track profile:** `track.csv` stores heights to 1 mm and bank to 0.001 rad. That rounding (±0.5 mm and up to 1.7 mm left-right steps every 2 m point) was most of the old "road texture" and camera shake. The loader now removes it with a 4 m Gaussian, and the centreline height is a Catmull-Rom curve (no slope kink at each 2 m point). Old surfaces get more 2-10 m waviness (age squared): on the racing line it measures 0.24 mm RMS on fresh Conrod and 0.81 mm on the Mountain.
- **Force feedback effect layers** (Settings > Force feedback, 0 = off, 1 = default). Every layer is added before the gain and goes through the same fade, soft-knee limiter and 20 ms slew limit as the steering torque, and the layers together are soft-capped at 0.6.
  - **Road texture:** the front tyres' deflection, box-averaged over the 4 kHz substeps, high-passed at 5 Hz, left-right difference. Measured at speed at the default gain on a 9 Nm base: 0.19 Nm RMS on Conrod, 0.37 Nm on the Mountain, about 0.9 Nm on kerbs.
  - **Event layers:** kerb rumble, tyre scrub near the limit, ABS pulse, wheel lock-up, wheelspin, gearshift kick, impacts (walls and front bump-stop strikes) and engine vibration (very subtle).
  - **Checks:** `physics_test` drives every layer at its maximum with gain 1.5 and checks the output never passes the limit or the slew rate, fades to zero when the sim stops, and is exactly zero when FFB is off.
- **Sound:**
  - **Tyre squeal** pitch is set by the tyre and the road, not by how fast it slides. Below about 4 m/s of sliding the pitch is held while the level fades with the sliding speed. The old voice rose 12 % with slip speed and 35 % on a lock-up, so a skid to a stop slid in pitch like a toy. `audio_test -skid` checks a real-physics stop with ABS on and off.
  - **Body rumble** is a low 30-110 Hz band driven by the structure-borne vibration from the suspension forces. It follows the real road: about 1 dB louder on the Mountain and well up on kerbs.

## Feel pass 2: a smooth view and a planted rear

**1. High-frequency view jitter in corners and on kerbs.** `physics_test -trace camera` measures the view as drawn (the camera's world orientation and eye position over an autopilot lap, 4th-order high-pass at 8 Hz), split by source. Before this pass, in corners above 1.2 g: **0.124° RMS of rotation above 8 Hz (peaks 0.58°)**, with a sharp line at 12 Hz; on kerbs 0.121° RMS (peaks 0.35°). On a 7680 px triple that is ~5.6 px RMS and 26 px peaks of whole-image shake. Four causes, in order of size:

- **Track surface (physics bug):** `Track::ProjectSeg` projected a point perpendicular to each straight 2 m chord. On the inside of a corner two neighbouring chords mapped the same point to stations about `t x heading change` apart (0.3 m at 5 m inside a 30 m radius), so the height, bank and kerb profile stepped at every station: a 2 m washboard on the inside of every tight corner. At Forrest's Elbow the inside front unloaded to 0 N 12 times a second. Now the projection is the exact inverse of `Track::At()`: the cross-section direction is interpolated between stations, exactly as the road mesh is built. The surface is continuous, and physics and the drawn road agree. The normal is interpolated too. The physical chassis' own HF rotation in corners fell from 0.019° to 0.0077° RMS, and the full view from 0.124° to 0.041°, before any camera change. Lap time unchanged.
- **Vibration in rotation:** the seat / neck resonators (9 Hz) and the 15-45 Hz structure-borne buzz were drawn as pitch / roll at 4x. That was most of the rest. A driver's eyes cancel head rotation well past 10 Hz (vestibulo-ocular reflex), so drawing it is retinal slip a real driver never gets. The buzz is now heave only, and the nod / roll is low-passed at 5 Hz.
- **Body roll / pitch visibility** was computed from raw suspension travel x2.5, which includes every wheel movement under a still body (kerb ridges, wheel hop). It is now the attitude low-passed at 2.5 Hz.
- **Gaze stabilisation** of the chassis' own pitch / roll above 5 Hz (see above).
- Also: the **render timestamps** are now the time each 1 ms tick is due, not the time it was computed. After a late wake-up the sim runs 2-3 ticks back to back, and stamping them "now" squeezed up to ~2 ms of motion into 50 µs, so the interpolated pose jumped by up to a millisecond of travel (6 cm at 220 km/h, 0.06° at 60°/s of yaw). The **autopilot's** steering feed-forward and line heading stepped at every 2 m station (a 12 Hz steering sawtooth of up to a quarter of the lock at Forrest's); both are interpolated now. That affects the `-autodrive` demo only.

After (defaults: body visibility 2.0, vibration 0.35):

| Above 8 Hz | Before rot. RMS / peak | After rot. RMS / peak | Before transl. RMS / peak | After transl. RMS / peak |
|---|---|---|---|---|
| Hell Corner | 0.079° / 0.25° | 0.0028° / 0.006° | 0.71 / 3.3 mm | 0.17 / 0.6 mm |
| Forrest's Elbow | 0.186° / 0.55° | 0.011° / 0.055° | 1.47 / 4.8 mm | 0.32 / 1.6 mm |
| the Chase | 0.060° / 0.35° | 0.0058° / 0.029° | 0.75 / 5.6 mm | 0.15 / 0.8 mm |
| all corners > 1.2 g | 0.125° / 0.58° | 0.0078° / 0.052° | 1.08 / 5.7 mm | 0.22 / 2.4 mm |
| kerbs | 0.166° / 0.35° | 0.017° / 0.029° | 2.43 / 5.6 mm | 0.30 / 0.8 mm |

The remaining rotation is the physical chassis' own yaw and pitch, about 0.3 px RMS on the triples. Check: `[camera HF]` requires < 0.02° RMS in corners (~1 px on a 7680 px triple at ~45 px/deg) and < 0.04° RMS / 0.10° peak on kerbs. A kerb is now a damped rock of the body (2.5 Hz) plus a short heave judder of at most 2.5 mm. Saved settings keep their old values: press **Settings > Motion > Defaults** to get the new ones.

**2. Rear too loose on turn-in.** New check `[turn-in]`: from a straight at 80 / 150 / 220 km/h the wheel is turned in 0.25 s to the lock of a steady ~85-90 % corner (1.3 / 1.5 / 1.7 g), three ways: holding speed, lifting off, and trail braking (35 % brake released over 1.2 s). It reports the rear / front slip angle ratio, the peak rear combined slip, body slip and yaw-rate overshoot.

| Turn-in (aR/aF, rear rho, body slip) | 80 km/h | 150 km/h | 220 km/h |
|---|---|---|---|
| hold, before | 0.85, 0.39, 0.4° | 0.80, 0.42, 2.1° | 0.75, 0.41, 2.2° |
| hold, after | 0.79, 0.38, 0.4° | 0.75, 0.41, 1.9° | 0.70, 0.40, 2.1° |
| lift, before | 0.87, 0.39, 0.5° | 0.85, 0.48, 2.5° | 0.85, 0.54, 3.2° |
| lift, after | 0.82, 0.38, 0.6° | 0.79, 0.46, 2.2° | 0.79, 0.50, 2.9° |
| trail brake, before | 1.40, 0.73, 1.5° | **1.16, 2.70, 16.1° (spin)** | **1.01, 1.96, 12.7° (spin)** |
| trail brake, after | 1.09, 0.44, 1.6° | 0.95, 0.65, 3.1° | 0.88, 0.72, 4.3° |

Limits: hold / lift ratio < 0.90, rear rho < 0.80, body slip < 3.5°; trail braking ratio < 1.12, rho < 0.95, body slip < 4.5°; yaw overshoot < 45 %. The old `[trail braking]` check still asks that 40 % brake rotates the car more than a lift: +5 % yaw, 2.3° of body slip (before: +37 % and 6.4°, nearly gone).

What changed, and why:

- **Brake torque split (the main cause).** Each wheel had the same 4500 Nm capacity, so the 57 % brake bias was a 57 / 43 *torque* split. Under 1.3-2 g of braking the rear carries only about 30-38 % of the load, so any brake held into a corner saturated the rear tyres first: they lost their lateral grip and the car spun. In the real car the bias is a balance-bar *pressure* split, and the front 6-piston calipers on 390 mm discs make more torque per bar than the rear 4-piston on 380 mm. Now the caliper / disc capacities are front 5000, rear 3550 Nm: 57 % on the balance bar is 65 % of the torque at the front. Total torque per unit pedal is about unchanged (35.7 vs 36.6 m/s²).
- **Rear tyre:** the rear slick is the bigger tyre (31/71-18 vs 30/68-18; Pirelli 325/705 vs 325/680 on 13" vs 12.5" rims). Reference load 3800 vs 3500 N, so the heavier, aero-loaded rear loses less friction to load sensitivity. Peak slip angle 6.8 vs 7.0°, for a slightly stiffer carcass. Before, both axles had the front tyre.
- **Yaw inertia** 2300 to 2700 kg m² (dynamic index 0.76 to 0.9, typical of a long front-mid-engined GT car).
- **Unchanged after measuring:**
  - Rear toe-in (already 0.2° per wheel) and aero balance: 0.40 made the car more understeery without fixing trail braking.
  - Rear ARB: softer moved the trail-brake spin from 150 to 220 km/h.
  - Dampers, relaxation length and diff coast ramp: no effect on these scenarios.
  - Tyre load sensitivity 0.17: lowering it to 0.13 only shaved the 220 km/h overshoot from 34 % to 32 %.
- **Lap:** headless best 2:08.454 before, 2:08.384 after, 0 wall hits, 0 resets. G levels:
  - lateral: fast corners up to 2.40 g, medium 1.53 g average, slow 1.48 g average. Slow corners read 1.60 g before only because of the washboard spikes.
  - braking: 1.96 g peak from 283 km/h.
  - balance: steady understeer ratio 0.85 / 0.59 / 0.47 at 100 / 180 / 250 km/h (was 0.88 / 0.64 / 0.53).

  A re-bake of the line (`-bakeline`) predicts the same lap (126.55 vs 126.54 s), so `line.csv` is unchanged.
- **Research basis:**
  - BMW press releases: 2,917 mm wheelbase, 5,020 mm length, 12.5x18 / 13x18 rims. The EVO brought new front and rear ARBs, larger rear discs (390 mm 6-piston front, 380 mm 4-piston rear), a finer, easier-to-adjust differential, and "less tyre and brake wear … better and more consistent drivability".
  - SRO BoP: 1265 kg homologation, about 1300-1320 kg with ballast, without driver.
  - Bathurst 12h: pole 2:01.98 (van der Linde, M4, 2024); best M4 2:01.69 (2025) and 2:01.87 (2026, EVO).
  - Driver guides (Coach Dave Academy) describe the car as long, stable in mid- and high-speed corners, turning in better than its length suggests and running brake bias "unusually far rearward". In our model that is only possible if the rear calipers make less torque than the fronts.

`-motionshots` (with `-test -autodrive -shots`) saves pairs of screenshots on the first lap: one with the motion and the next frame with a rigid camera. The pairs are at braking into Hell Corner, the Skyline crest, the Dipper compression, the Conrod hump and the Chase. The numbers go to `shots\log.txt`.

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

## Speed pass: road texture you can read at speed

The complaint was "it still feels slow". The view keeps the true geometric FOV; this pass adds the visual cues that real speed is read from.

**Diagnosis (before):**

- **Anisotropic filtering:** 8x on Medium / High / Ultra (4x on Low). From a ~1.0 m eye (measured 1.00-1.12 m above the road with the default seat), the road 8-20 m ahead is seen at 8:1-20:1 anisotropy, so at 8x the aggregate blurred along the direction of travel, exactly where it should stream past.
- **Detail layer:** the close-range scan detail faded out between 7 and 21 m from the eye. From a GT3 seat the bonnet hides the road to about 8-10 m ahead, so in the centre screen it was almost never visible. In the side screens the road was a flat grey (see `conrod_side_road_before`).
- **Mid-scale texture:** almost none. The tar snakes were sparse, and the joints and patches were rare. Nothing 0.3-3 m in size crossed the view at 20-100 m, so the optic flow had nothing to grip.
- **Scale:** the scan is 2 m per tile with ~1 mm texels, and kerb blocks are 1 m. Both are right. Road widths come from OpenStreetMap / the DEM.
- **Motion blur:** the shutter is 1/100 s and the blur is capped at 3 % of the screen height (43 px). At 280 km/h, anything within ~50 m abeam on the side screens is at the cap (at 150 km/h, within ~30 m). See "What to look for".
- **Frame pacing:** the panels run at 180 Hz with v-sync on. Without G-SYNC, ~115 fps means each frame is shown for one or two refreshes at random, and that judder makes motion read slower.

**Changes:**

- **Road sampler:** a new sampler (s6) for the asphalt and kerbs, 16x on Medium and above. The global sampler stays at 8x: 16x on every texture cost 0.8 ms on High at 7680x1440; on the road alone it costs ~0.05 ms.
- **Aggregate grain:** a procedural, tileable texture (`MakeAggregateTexture`, 1024², 0.8 m per tile). It has 2-6 mm crushed chips (light quartz, dark basalt, grey), binder and voids, with box-filtered mips. It is sampled once, rotated by atan(3/4), so it repeats only every 4 m along the road and cannot strobe at speed (the car moves 0.65 m per frame at 280 km/h). It replaces the 3-fetch scan detail layer and is skipped beyond 35 m, where its mips are flat. At speed it smears into fine streaks in the side screens.
- **Mid-scale features** (all in `MatAsphalt`, the full path only; Low is unchanged):
  - mottling at 0.3-1.5 m and 3-6 m, and darker stains
  - crack-sealer "tar snakes": 3-6 cm meandering black bands, more on old sections, with a sheen but no sky reflection
  - transverse thermal cracks at irregular 7 m spacing, some sealed and some open
  - open hairline cracks on old sections
  - lane joints and patch edges as wandering sealer bands
  - lock-up skid-mark pairs (1.65 m track) in braking zones
  - stronger, streaked braking-zone rubber
  - oil drips and an oily strip down the middle of the racing line, mostly in braking zones (the line offset is now in the surface map's row texture, channel B)
  - rubber marbles and small stones where the map says dust
  - paint that is chipped where aggregate tops poke through, with grain and rubber on it
- **Stability:** every thin feature uses an exact box-filtered coverage (`LineCov`) rather than a widening AA band. Curved cracks use the world distance to the iso-line from screen derivatives (`IsoDist`) and dots fade to their mean (`Spots`). A 1 cm crack fades out at distance instead of turning into a pixel-wide grey line that crawls. The layout comes from the surface map, so patches, joints, braking zones, rubber and dust match grip / FFB / audio. The cracks, snakes and drips are flush, purely visual features.
- **Verges and kerbs:** the verge mesh now carries the road-side edge, and the dirt / grass verge shaders use it for:
  - tyre ruts (two compacted bands a track apart, coming and going along the lap)
  - stones thrown off the road
  - dry clumps
  - asphalt crumbs at the edge

  Kerb paint has aggregate grain, chips and streaked rubber. Grass tufts are a little denser near the road edge and on dirt verges, so the nearest things to the car stream past on the side screens.
- **Tree shadows:** checked, not changed. The cascades reach 160 / 220 / 260 m (Medium / High / Ultra), and near and mid trees cast shadows. The cockpit takes min(sun cascades, cockpit map), so tree shadows do cross the dash and bonnet. At midday (sun 58° up), only trees within ~10 m of the road on the sun side reach the tarmac (Conrod, the Esses). Golden hour gives long dappled shadows everywhere.
- **V-sync at half refresh** (Settings > Graphics, `vsyncInterval=2`, a Graphics profile key): perfectly even pacing, e.g. 90 fps on a 180 Hz panel. It is not needed with G-SYNC / FreeSync. The log now records the display refresh rate.

**Performance:** `-test -bench 7680x1440`, same session, A/B against the previous build with its own shaders. This PC was under more background load than in earlier passes (the baseline High was 113.7 fps, against 117-122 before).

| 7680x1440 | Low | Medium | High | Ultra |
|---|---|---|---|---|
| before, avg fps | 172.9 | 121.7 | 113.7 | 106.7 |
| after, avg fps | 171.8 | 120.3 | 112.7 | 105.6 |
| main pass ms, before / after | 4.01 / 4.03 | 5.98 / 6.04 | 6.45 / 6.51 | 6.86 / 6.93 |

The first attempt (16x on every texture, two aggregate layers) cost 11 fps on High; that is why the road has its own sampler.

**What to look for:**

- **Side screens:** at speed the road beside the car is fine streaky grain with mottling, and sealer lines whip past. Compare `conrod_side_road_before/after`.
- **Centre:** tar snakes, transverse cracks and skid marks flow toward you from 20-100 m. There should be no shimmer or crawl on the far road: a thin crack fades out instead of flickering.
- **Braking zones:** Hell Corner and the Chase have darker rubber, skid-mark pairs and oil spots down the line.
- **Mountain:** older and more cracked than Conrod. Fresh Conrod has fewer cracks but the same grain and mottling.
- **Frame pacing:** if motion still judders, try G-SYNC in the NVIDIA control panel (Surround supports it when all three panels do), or V-sync at half refresh.

**Inspection:** `APEXSIM.exe -test -autodrive -speedshots [-shotres 7680x1440] [-preset N]` takes eight road / verge / shadow shots on the first lap (Hell braking, the Mountain close-up and verge, Reid Park and the Dipper trees, Conrod at speed and close-up, the Chase braking), each with its own look direction. It logs the eye height above the road and then exits. `-shotres WxH` renders those test shots offscreen at that size without the bench cycle.

## Testing tools

- `build\physics_test.exe` runs headless manoeuvres (skidpad, braking, acceleration, step steer, lift-off, walls) against GT3 targets, then the M3 feel tests: power oversteer with TC off/on (open loop and with a reacting driver), trail braking, a 260 km/h crest with a kink, flat and sausage kerbs, FFB torque vs front slip, counter-steer pull, tyre warm-up, and the M7 surface tests (surface map determinism, grip per surface type, micro-bump amplitude per section, road texture in the rim torque), the feel-pass checks (balance, tyre transient, FFB effect layers at their worst case, the road-texture layer and camera vibration by section), three headless autopilot laps of Bathurst, and the feel pass 2 checks (turn-in stability at 80 / 150 / 220 km/h holding, lifting and trail braking; high-frequency camera rotation in corners and on kerbs). `-trace turnin` runs only the handling checks, `-trace camera` only the camera measurement (with the breakdown by source). `physics_test.exe -lap bathurst [-laps N]` runs only the laps (about 1 s per lap); `-bakeline bathurst` re-optimises the racing line (`line.csv`); `-trace brake|accel|po|lap` prints time series.
- `build\audio_test.exe` renders the audio synth offline over a scripted drive with the real car physics, writes `build\audio_test.wav` and prints level, clipping, engine-order, tyre-slip and crossfade checks (plus the granular-engine checks when `data\sounds\engine\grains.bin` exists). `-granular` runs only those and writes the preview WAVs. `-device` only checks that the audio device opens and closes, silently.
- `build\profile_test.exe` checks settings profiles headless: round trip, clamping of a hostile file, fuzzing, cross-PC defaults, folder operations. It exits non-zero on any FAIL.
- `build\APEXSIM.exe -test -uishots` screenshots every menu screen, settings tab and wizard step (including the GPU test), plus the Profiles screens (list, load from another PC, save, delete confirm, export) using demo profiles in `shots\profiles`, to `build\shots\ui_*.png`. `-test -autodrive -robust` injects faults while driving (GPU device lost, input rescan, audio device closed, resizes, minimise) and logs the recovery to `apexsim.log`. More M5 flags: `-at <metres>` (start further along the track), `-hud -1|0|1`, `-vdash -1|0|1`, `-wizard`, `-dynres`.
- `build\APEXSIM.exe -test -autodrive -shots [-triple] [-track test]` runs windowed with force feedback off. The autopilot laps the track and writes screenshots and a log to `build\shots\`. On Bathurst it shoots named corners on lap 1 and stops after the second (flying) lap; `log.txt` ends with a `final:` line (lap times, wall hits, resets).
- `build\APEXSIM.exe -bench 7680x1440` (or any WxH) renders the autopilot lap offscreen at that resolution, so you can measure triple-screen performance on any monitor. It cycles Low/Medium/High/Ultra in 2-second slices over one lap and writes `build\shots\bench_WxH.txt` (average fps, 1% low, GPU ms average and 99th percentile, draw calls, CPU submit time) plus one screenshot per preset. Other test flags: `-quick` (four shots in 15 s), `-preset 0..3`, `-tod 0..2`, `-fovscale X` and `-seat x,y,z` and `-camlook yaw,pitch` (deg, inspection only), `-nomodel` (procedural cockpit even when the car model is present; `APEXSIM_CARHIDE=name,...` hides model materials by name for inspection), `-debugview 2..6` (shadow, cascades, cockpit shadow, albedo, normals).
- `tools\trackgen\` (Node.js, no other dependencies) rebuilds `data\tracks\bathurst\` from OpenStreetMap and the NSW 5 m DEM (or local 1 m LiDAR tiles; SRTM via OpenTopoData only as a cross-check): `node tools\trackgen\fetch_osm.mjs` once, then `node tools\trackgen\trackgen.mjs`, then `build\physics_test.exe -bakeline bathurst` (racing line). Downloads are cached in `tools\trackgen\cache\`. Sources and licences: `data\tracks\bathurst\CREDITS.txt`.
