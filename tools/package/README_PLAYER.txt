APEXSIM - GT3 cockpit demo
==========================

One GT3 car, one mountain circuit, cockpit view only. Physics and force feedback run at 1000 Hz
in the same loop, so the wheel feels the tyres directly. Works with a force-feedback wheel, a
gamepad or the keyboard, on one screen or on triple screens (NVIDIA Surround / AMD Eyefinity).

The car is a generic GT3 coupe modelled on public data for a 2026 German GT3 car; the circuit is
built from public map and elevation data of Mount Panorama, Bathurst (Australia). No logos, no
real liveries. This is a free, non-commercial tech demo.


REQUIREMENTS
------------
- Windows 10 or 11, 64-bit
- A Direct3D 11 graphics card with a current driver. Rough guide:
    GTX 1660 / RX 580 class   : 1080p, Low preset, 60-75 fps
    RTX 3060 Ti class          : 1440p High, or triple 1440p Medium
    RTX 4070 / 5070 class      : triple 1440p (7680x1440) High at 120+ fps
- Optional: a force-feedback wheel (DirectInput: MOZA, Fanatec, Simucube, Logitech, Thrustmaster...),
  pedals, or an Xbox-style gamepad.


START
-----
1. Extract the whole APEXSIM folder anywhere (APEXSIM.exe and the data folder must stay side by side).
2. Run APEXSIM.exe. It opens fullscreen on your main display.
   Windows SmartScreen may warn about an unknown publisher: More info > Run anyway.
3. The first start shows a 2-minute setup (you can skip it and run it later from the menu):
   - Screen: enter your screen size (diagonal + aspect, or width x height in cm) and the distance
     from your eyes to the screen. APEXSIM then shows a true-to-life field of view: things appear at
     their real size, which is what makes speed and braking points feel right. Triple screens:
     also the bezel width (side screen angle is automatic). The view behind updates live.
   - Wheel and pedals: the force-feedback wheel is found and bound automatically. Click Detect next
     to Throttle, Brake, Clutch, Shift up and Shift down and press each control.
   - Rotation check: set the rotation in your wheelbase software (e.g. MOZA Pit House 720 deg) and
     enter it; turn the wheel a quarter turn to confirm it reads 90 deg. APEXSIM applies the car's
     own steering lock with a soft stop.
   - Force feedback: click Test pulse - the wheel must turn RIGHT. If it turns left, take your hands
     off and click Calibrate direction.
   - Graphics: pick a frame-rate goal (60/90/120/144), run the 3-second GPU test and APEXSIM picks
     the quality preset. Dynamic resolution stays on as a safety net.
4. Click Drive. Esc opens the menu at any time (it pauses the car).

Settings are saved in apexsim.ini next to the exe. Your personal best lap is saved per track
(personal_best_bathurst.txt). A log for troubleshooting is written to apexsim.log.


CONTROLS
--------
Action              Keyboard                     Gamepad (Xbox layout)      Wheel
Steer               A / D  or  Left / Right      Left stick                 wheel
Throttle            W  or  Up                    Right trigger              pedal
Brake               S  or  Down                  Left trigger               pedal
Shift up            E  or  Left Shift            A  or  RB                  paddle (bind it)
Shift down          Q  or  Left Ctrl             X  or  LB                  paddle (bind it)
Back to the grid    F5                           View / Back                (bindable)
Menu / pause menu   Esc
Pause               P
Fullscreen          F11
Developer panels    F1  (telemetry, physics tuning, all force-feedback sliders)

Keyboard and gamepad driving: steering is speed-sensitive (the lock is limited to what the front
tyres can use at the current speed), with optional counter-steer help, and the gearbox shifts
automatically when no wheel is bound. Everything is adjustable in Esc > Settings > Controls.

ABS and traction control are on (levels 4 / 4, like a GT3 race car) and adjustable in
Settings > Car, or with bound buttons.


LAPS
----
- Laps are timed from the start/finish line. A lap is invalid if all four wheels go beyond the white
  line and the kerb (the standard GT3 track-limits rule); invalid laps do not count for best times.
- The optional HUD (Esc > Settings > Display) shows gear, speed, lap time and the live delta to your
  personal best. It is on by default on a single screen and off on triple screens (the car's own
  dash display shows the same).
- Esc > Restart session clears the session times; Back to the grid (F5) puts the car on the grid.


SINGLE SCREEN TIPS
------------------
At the true field of view a single 27" screen shows only the top of the dashboard. The "virtual dash
offset" (Settings > Display, automatic by default on one screen) raises the dash display and the
steering wheel just into view, as many sims do. You can also turn it off, or set a fixed amount.


TROUBLESHOOTING
---------------
- The wheel turns the wrong way under force feedback: Settings > Force feedback > Calibrate direction.
- Steering lock feels wrong / the wheel and the on-screen wheel disagree: the rotation in Settings >
  Controls must match your wheelbase software.
- Low frame rate: Settings > Graphics > run the GPU test, or choose a lower preset.
- No sound: the default Windows output device is used; it is reopened automatically if it changes.
- Anything else: look at apexsim.log next to the exe.
- Force feedback is always switched off when APEXSIM exits, including after a crash.


CREDITS AND LICENCES
--------------------
APEXSIM - code, physics, procedural car model, procedural audio: (c) 2026 the APEXSIM author.
All car sounds are synthesised in real time (no recordings are included).

Track data (data/tracks/bathurst):
  Map data (c) OpenStreetMap contributors, available under the Open Database License (ODbL) 1.0:
  https://www.openstreetmap.org/copyright . The track centreline and wall files are a Derivative
  Database of OpenStreetMap and are made available under the ODbL.
  Elevation: NSW 5 m Elevation DEM, (c) Spatial Services, NSW Department of Customer Service,
  licensed under CC BY 4.0 (https://creativecommons.org/licenses/by/4.0/). Cross-check: SRTM GL1
  (NASA / USGS, public domain), via the OpenTopoData API.
  Details: data/tracks/bathurst/CREDITS.txt

Textures (data/textures): CC0 1.0 scans from Poly Haven and ambientCG (Lennart Demes), with thanks.
  Details: data/CREDITS.txt

Libraries:
  Dear ImGui (c) 2014-2024 Omar Cornut - MIT licence (licenses/dear_imgui_LICENSE.txt)
  miniaudio by David Reid - public domain or MIT-0 (licenses/miniaudio_LICENSE.txt)
  cgltf (c) 2018-2021 Johannes Kuhlmann - MIT licence (licenses/cgltf_LICENSE.txt)

Names: "Mount Panorama" and "Bathurst" are used only to describe the real-world location the
public track data comes from. No affiliation with or endorsement by any circuit, series,
manufacturer or team is implied.
