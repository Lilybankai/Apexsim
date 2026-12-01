# APEXSIM: GT3 cockpit tech demo

The car is the 2026 BMW M4 GT3 EVO (public specs plus GT3 class estimates). The physics runs at 1 kHz internally, with tyres and drivetrain at 4 kHz. Force feedback comes straight from the tyre and rack physics in the same loop. The view is locked to the cockpit, and the three screens use correct off-axis projection.

The plan and milestones are in [PLAN.md](PLAN.md). **Current milestone: M1. The car drives, on a flat test circuit. Bathurst comes next (M2).**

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

## Testing tools

- `build\physics_test.exe` runs headless manoeuvres (skidpad, braking, acceleration, step steer, lift-off) against GT3 targets.
- `build\APEXSIM.exe -test -autodrive -shots [-triple]` runs windowed with force feedback off. The autopilot laps the track and writes screenshots and a log to `build\shots\`.
