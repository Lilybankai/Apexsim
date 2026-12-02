# APEXSIM: GT3 tech demo plan

**Goal:** one car, one track, cockpit view only. Driving it should feel like a real GT3: grip you can lean on, a limit you can feel coming, and slides you can catch. It should never feel flat or snappy.

**Defaults chosen (override any of them):**

| Decision | Choice | Why |
|---|---|---|
| Track | **Mount Panorama, Bathurst** | It hosts a GT3 race (Bathurst 12 Hour), which the BMW M4 GT3 runs. It has huge elevation change (about 174 m) with crests, compressions and the Dipper, which shows off the suspension and tyre physics. The concrete walls mean we can skip modelling gravel traps for v1. |
| Car | **2026 BMW M4 GT3 EVO** (public specs plus GT3 class estimates) | As requested. |
| Engine | **Custom C++20 with Direct3D 11**, built with the VS 2022 Build Tools you already have | Physics, force feedback and rendering run in one process: the tyres compute rack torque at 1 kHz and it goes straight to the wheel with no telemetry hop. That removes MyFFB's biggest limit, LMU's 100 Hz interpolated shaft torque. We fully control the triple-screen projection and the frame rate. There's no Unreal or Unity install and no editor or GUI, so I can build and test everything from the command line without you. |
| Libraries | Dear ImGui (debug and tuning UI), miniaudio, cgltf, stb_image, DirectInput (from MyFFB), XInput | All header-only or small, with no installers. |
| Build | `build.bat` (MSVC), same style as MyFFB | Nothing to install. |

**Target hardware:** 60–75 fps at 1080p on a GTX 1660 or RX 580. 120 fps or more at 7680×1440 triple screen on an RTX 3060 Ti class card. Your RTX 5070 and triple 2560×1440 Surround setup is the reference rig.

---

## 1. Feel pillars (what "exciting, not frustrating" means in code)

Every physics decision is checked against these five pillars:

1. **Progressive limit.** GT3 slicks have a broad peak. The tyre curve plateaus and then falls off gently (about 10–15% beyond the peak, not 30% or more). Slip builds through relaxation-length dynamics, so a slide takes time to develop. Snap oversteer only happens when you provoke it.
2. **The limit announces itself, three ways:**
   - **Wheel:** pneumatic trail collapses before peak front grip, so the rim goes light *before* the car washes out. When the rear steps out, the rack loads naturally toward counter-steer.
   - **Ears:** tyre scrub sounds progress through hiss, then scrub, then squeal, tied to slip ratio and angle. This is the most under-used limit cue in sims.
   - **Body:** a subtle G-driven head motion, plus seat-of-the-pants yaw shown through the view.
3. **Catchable rear.** The car has a long wheelbase (2,917 mm) and real yaw inertia. A clutch-pack LSD gives a predictable throttle response, and GT3-style TC and ABS (adjustable levels) let you lean on the car like real drivers do. "No TC" is still catchable, just harder.
4. **Commitment is rewarded.** Aero load builds grip with speed, so fast corners feel planted and brave inputs pay off. The tyres warm into their window in 1–2 laps, which feels like progress, not a punishment.
5. **No fake frustration.** Nothing spins you for unrealistic reasons: no low-speed tyre jitter, no damper chatter, no harsh kerb launches, and no punishing pressure or temperature cliffs. Kerbs are rideable the way GT3 drivers ride them.

## 2. Architecture

```
┌──────────── main thread ───────────┐      ┌────────── physics thread (1 kHz fixed) ─────────┐
│ window / input poll / ImGui        │      │ input → car sim (substeps) → rack torque → FFB  │
│ render (interpolated car state)    │◄────►│ track queries, collisions, timing, recorder      │
│ audio mixer (miniaudio callback)   │ SPSC │ (wheel read and force write happen HERE, 1 ms)  │
└────────────────────────────────────┘      └──────────────────────────────────────────────────┘
```

- The physics loop uses MyFFB's loop pattern: a waitable timer plus QPC, with dt clamped. It publishes a double-buffered state, and the renderer interpolates between the last two states. That keeps rendering smooth at any refresh rate, whether 60, 144 or 240 Hz.
- It's deterministic: a fixed step plus recorded inputs gives exact replays, which drive the headless test suite (section 7).

```
src/
  core/      math, timer, job/thread utils, config (ini), log
  platform/  window, DirectInput wheel + FFB (from MyFFB wheel.cpp), XInput, keyboard
  physics/   tyre, suspension, chassis (rigid body), drivetrain, aero, steering, assists, car.cpp
  ffb/       ffb.cpp: rack torque → wheel force (MyFFB pipeline, minus the LMU-specific parts)
  track/     spline track, surface queries, walls, timing lines, track builder (offline)
  render/    d3d11 device, triple-screen views, shaders (hlsl), sky, shadows, post, cockpit
  audio/     engine, tyres, wind, transmission, impacts (procedural + samples)
  app/       main, sessions, HUD (minimal), settings menu
tools/       trackgen (OSM + DEM → track asset), headless physics test runner
data/        car.ini, track/, ffb.ini, shaders, textures, sounds
```

## 3. Physics model

**Chassis:** a 6-DOF rigid body with a full inertia tensor (estimated from mass distribution). It's integrated semi-implicitly at 1 kHz, with tyres sub-stepped at 2–4 kHz, which is cheap.

**Suspension (per corner):** a vertical slider with spring, bump and rebound damping (2-way, digressive), a bump stop and anti-roll bars. Camber and toe change as lookup curves of travel, a simple kinematics table instead of full multi-link. Ride height and rake feed the aero model.

**Tyres:** the core of the demo.
- **Base curve:** Pacejka-style "simplified Magic Formula" per axle for Fx and Fy, shaped for a broad GT3 slick peak (about 7–9° slip angle, 8–10% slip ratio).
- **Load sensitivity:** μ = μ0 · (1 − k·(Fz/Fz0 − 1)). This drives load transfer balance, so ARBs and the diff actually matter.
- **Combined slip:** a friction-ellipse/normalised-slip combination. Trail braking works, and throttle on exit rotates the car progressively.
- **Transient:** first-order relaxation length (lateral and longitudinal). This is a key source of "feel" and stability.
- **Low speed:** blends to a damped slip model below about 3 m/s, so there's no jitter at standstill or in the pits.
- **Aligning moment:** pneumatic trail with an early drop-off, plus mechanical trail from caster and KPI. This produces real rack torque.
- **Thermal:** three nodes (surface, core, carcass). Grip has a wide window of ±3–4% across normal temperatures, and pressure follows core temperature. Kept mild on purpose.
- **Camber thrust** and **rolling resistance**.

**Steering:** the rack torque goes through the steering ratio into a 2nd-order column model (inertia, compliance, friction). That produces the wheel torque. For the GT3, wheel rotation is 400° lock-to-lock (MyFFB's GT value).

**Drivetrain:**
- **Engine:** S58-style twin-turbo I6 with a torque curve, turbo spool lag (small) and engine braking. Power is BoP-capped at about 550–590 hp.
- **Gearbox:** 6-speed sequential with paddle shifts, roughly 50 ms upshift cut and blipped downshifts.
- **Clutch:** used for launches only.
- **Diff:** clutch-pack LSD with preload and power/coast ramps.
- **Assists:** Bosch-style **ABS** (levels 1–12) and **TC** (TC1 slip and TC2 cut). They're modelled as controllers acting on slip, not magic grip.

**Aero:** downforce and drag as functions of speed, front/rear ride height and pitch. The balance shifts slightly rearward at speed for high-speed stability. Wings and ride height are adjustable in a mini setup screen (v2).

**Collisions (v1):** walls are 2D segments with height. The response is impulse-based with friction and a capped damage-free bounce, so you lose time without being launched. The car's own body uses OBB contacts against walls and terrain.

**BMW M4 GT3 EVO data**

These are public figures. Most depend on BoP, so I'll verify them during the build:

| | |
|---|---|
| Length / width / wheelbase | 5,020 / 2,040 / 2,917 mm |
| Mass | about 1,300 kg dry (BoP); run at about 1,400 kg with driver and fuel |
| Engine | 3.0 L twin-turbo I6 (P58), about 590 hp maximum, BoP-limited |
| Gearbox | 6-speed sequential (Xtrac), paddle shift |
| Tyres | 30/68-18 front, 31/71-18 rear slicks |

These are **estimated to GT3 class norms**, documented in `car.ini`, and tuned against the targets in section 7:
- CoG height, weight distribution
- Spring rates and damping
- ARBs
- Aero (CLA about 3.0–3.5 m² as a starting point)
- Inertia

## 4. Force feedback (MyFFB reuse)

| MyFFB part | Use in APEXSIM |
|---|---|
| `wheel.cpp` (DirectInput constant force and damper, MOZA match) | Reused almost as-is |
| Slew limiter, soft-knee limiter, fade in/out, safety zeroing | Reused |
| Software bump stop, direction calibration, test pulse | Reused |
| Low-speed, high-speed and wobble-guard stability damping | Reused, likely needs less (the column model is natively stable) |
| `settings` ini system with AC EVO-named sliders | Reused and trimmed: gain, damping, road, kerbs, slips, ABS |
| `realfeel.cpp` understeer, oversteer cues | **Not needed**: those cues now come out of the tyre physics directly. Lock-up, wheelspin, surface and impact vibrations are kept as optional seasoning. |
| `autotune` strength (p98 torque ÷ 1.9) | Reused to set the default torque reference for the car |
| 100 Hz telemetry interpolation, vJoy, LMU shared memory | Dropped. Physics and FFB run in the same 1 kHz loop. |

The tuned `baseline-v2` values (gain 0.42, centre boost 0.06, and so on) are the starting FFB preset, so the wheel starts from the setup you already tuned.

## 5. Track: Mount Panorama from public data

**Sources (all free):**
- **Centreline:** OpenStreetMap (ODbL), the circuit way, resampled and smoothed. Satellite imagery is used for manual cross-checks only.
- **Elevation:** Geoscience Australia 5 m LiDAR DEM (ELVIS portal, CC-BY 4.0) if it can be fetched automatically. Otherwise SRTM 1″ (30 m), constrained by the known elevation profile (Skyline/Reid Park crest and Conrod drop). Profile anchor points come from published track data.
- **Widths, kerbs, walls:** published track maps plus curvature-based kerb placement. Walls follow the outer edge where the real circuit has them.

**`tools/trackgen` (offline, run once) produces a `.trk` asset:**
- A road ribbon parameterised as (s, t), meaning distance along and lateral offset. It stores height, banking and camber, and a **micro-bump layer**, so road texture in the FFB comes from geometry rather than canned effects.
- Kerbs (sausage and flat), with a surface ID per area: asphalt, kerb, grass, dirt.
- Wall segments with height, catch fences, and the pit straight and pit lane (visual only in v1).
- Terrain mesh from the DEM, plus foliage scatter (trees and grass) and timing lines.

**Physics queries are analytic.** The track takes (x, y) → (s, t) via a spatial grid, then → height, normal and surface. That costs under a microsecond per wheel and is robust, with no triangle-mesh raycasts.

## 6. Rendering: looks great, runs fast

**Forward+ renderer** with 4× MSAA, so thin geometry (fences, roll cage, cockpit edges) stays sharp without TAA smear. It runs in HDR linear and tonemaps with AgX.

**Triple screens:**
- One 7680×1440 swapchain (NVIDIA Surround or AMD Eyefinity) with **three viewports**. Each has an asymmetric frustum computed from screen size, bezels, side-screen angle and eye distance.
- The geometry is drawn **once**, instanced into the 3 viewports with `SV_ViewportArrayIndex` from the vertex shader (D3D11.3, supported by all modern GPUs). Shadow maps and culling are shared across all three, so triple screen costs about 1.6× a single screen, not 3×.
- A fallback mode handles 3 separate monitors without Surround (a borderless window across the desktop).
- **Single monitor:** a correct FOV calculator (screen size and distance) is built in, which matters for speed perception.

**Lighting:**
- Physically based sky (Hillaire-style LUT atmosphere) with a sun and time-of-day presets: morning, midday, golden hour.
- Cascaded shadows: 3 cascades, plus a dedicated high-resolution cockpit shadow so the interior light and shade looks great.
- Image-based ambient lighting from the sky, and baked AO on track and terrain.

**Materials and effects:**
- PBR (GGX) throughout.
- Asphalt with detail normals and a racing-line rubber/darkening mask.
- Grass shell or instanced cards near the track, impostor trees in the distance.
- Bloom and a subtle lens effect. No motion blur by default.

**Cockpit:** v1 uses a procedurally built GT3 interior: roll cage, GT3 steering wheel with a live display, digital dash, mirrors rendering real rear views, A-pillars, seat and harness. v2 can swap in a modelled glTF interior (CC-licensed or commissioned).

**Performance budget:**
- Under 1,500 draw calls, about 2–3M triangles visible.
- Under 4 ms GPU at 1440p on a midrange card.
- Physics under 0.3 ms per step on one core.
- Dynamic resolution scaling as a safety net.

## 7. Validation: how we know it feels real

The headless test runner (`tools/physics_test.exe`) runs scripted manoeuvres and asserts targets:

| Test | Target (GT3 class, real-world data) |
|---|---|
| Steady-state skidpad at 100 km/h / 200 km/h | about 1.5 g / about 2.0 g lateral (aero) |
| 200 to 0 km/h braking (ABS) | about 1.9–2.2 g peak |
| Standing start 0–100 km/h | about 3.4–3.8 s (traction-limited) |
| Top speed on Conrod Straight | about 275–285 km/h |
| Bathurst lap (AI line, no driver error) | **about 2:01–2:05** (recent B12H GT3 pace) |
| Step steer at 150 km/h | yaw-rate overshoot under 25%, settles in under 1 s |
| Lift-off oversteer test | rotation present but recoverable with less than 90° of counter-steer |
| Parked or 1 km/h | zero jitter in forces or FFB |

The recorder writes CSV in the same style as MyFFB's recorder, so every tuning step can be compared.

## 8. Milestones (fastest path to drivable, then make it beautiful)

| # | Milestone | Done when |
|---|---|---|
| **M0** | Skeleton | Window, D3D11, triple-screen views, ImGui, wheel and pedals in, FFB out, physics thread running a box on a flat plane |
| **M1** | **It drives** | Full tyre, suspension, drivetrain, aero and ABS/TC on a test track (skidpad plus straight plus a few corners). FFB from rack torque. Tests in section 7 mostly passing. **First drive for you.** |
| **M2** | Bathurst | trackgen working, full circuit drivable with walls, kerbs, surfaces and lap timing. Elevation feels right over Skyline and the Dipper. |
| **M3** | Feel pass | Tyre and audio cues (scrub and squeal, engine, transmission, wind), head motion, kerb tuning, TC and ABS levels, a lap-time target hit. **Second drive for you, with feedback.** |
| **M4** | Stunning pass | Sky, shadows, PBR asphalt, foliage, procedural cockpit with dash and mirrors, post-processing |
| **M5** | Ship the demo | Performance pass (GTX 1660 test), settings menu (graphics, FOV/triple, FFB, controls), keyboard and gamepad fallback, packaged zip |
| **M6** | Real car model (private tech demo) | glTF loader; the user's local BMW M4 GT3 EVO model (CC BY-NC-SA, never committed or shipped) replaces the procedural cockpit when present: aligned to the physics and eye point, livery removed, live displays/LEDs/wheel, real mirrors and rear wing in mirror views, within the triple-screen fps budget. Procedural cockpit stays the fallback. |
| **M7** | Track surface | NSW Spatial Services LiDAR (1 m DEM via ELVIS, CC BY; 5 m state service as automatic fallback) for true road cambers, crests and compressions; one shared surface map driving visuals, tyre grip and FFB (patches, seams, rubbered line vs dusty off-line, paint, ripples in braking zones); surface-aware tyre/road audio; own optimised racing line to close the lap-time gap. |
| Polish | Final detail pass | User's deferred notes (e.g. hollow wind noise at speed), golden-hour cabin brightness, FFB busy/retry live check. |

**Status (M5):** M0-M4 done. M5 "Ship the demo" done: first-run setup wizard (display + true FOV with live preview, wheel/pedal binding, rotation check, FFB direction, 3-second GPU test that picks the preset for a 60/90/120/144 fps goal), Esc main/pause menu with Settings and Controls screens (F1 dev panels kept), drivable keyboard/gamepad fallback (speed-sensitive virtual steering, counter-steer help, automatic gearbox; verified by headless "gamepad" laps in physics_test), lap validity by track limits + delta to a saved personal best, optional minimal HUD and virtual dash offset, M4 visual fixes (paint, signs, fences, LOD crossfade, brake boards, rear deck + wing), performance pass, robustness (crash-safe FFB zeroing, GPU device loss, device hot-plug, audio device loss, apexsim.log), and `package.bat` producing `dist\APEXSIM-demo.zip`. Not done: the GTX 1660 test needs real hardware (Low preset is sized for it).

**Status (M6):** done. cgltf (v1.14) loader with a one-time bake into a gitignored cache (merged per part and material, baked AO / sky visibility, BC7/BC5 textures via texconv); the model is aligned from its four tyres onto the physics axles and ground (wheelbase 2.917 m, scale 1.000) and gives its own eye point (on the steering wheel centre line, the user's default seat offsets stay relative to it); generic steel-blue paint, decals / banners / plates / sponsor panels dropped and brand marks painted out of the kept atlases; live steering wheel, dash display, rear-view camera screen, shift LEDs, knob rings and door mirrors (auto-aim). The procedural cockpit is the fallback (`-nomodel` forces it). Details in README.md.

**Status (M7):** done. NSW 5 m DEM elevation and cambers (1 m LiDAR drop-in), one shared road surface map for grip, micro-bumps, FFB, audio and the shader, and an optimised racing line (headless laps 2:14.5 -> 2:08.5). Details in README.md.

**Status (Polish):** done. Non-resonant, quieter wind with an `audio_test` spectrum and modulation check; a golden-hour cabin lift plus lift-only eye adaptation (midday unchanged); a cheaper Low road material; a live interior mirror (4th mirror slot, half rate, Medium and above). Not done here: the FFB busy/retry live check needs the real wheel. Details in README.md.

**Where I need you (about 3 touchpoints):** a quick drive and a few lines of feedback at **M1** and **M3**, and a final check at **M5**. Everything else runs without you.

## 9. Risks and mitigations

- **Elevation data quality.** A 30 m DEM is too coarse for a road surface. *Mitigation:* use the DEM only for gross height and fit the road profile to anchor points, then add procedural micro-bumps. Use the 5 m LiDAR if we can get it.
- **"Feel" is subjective.** *Mitigation:* the objective tests in section 7 come first, then your M1 and M3 drives, with ImGui sliders exposed live so tuning is quick.
- **The cockpit is the biggest art item.** *Mitigation:* the procedural cockpit is good enough for a tech demo, and a glTF swap path is ready.
- **Licensing.** BMW and Bathurst names, logos and liveries are fine for a private demo. Any public release should use generic naming ("GT3 Bavarian coupe", "Mountain circuit") with no logos, and keep the OSM/DEM attribution in the credits.
