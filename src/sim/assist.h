#pragma once
// Driving aids for keyboard and gamepad (no wheel): a "virtual steering wheel" that turns a stick or key
// press into a steering angle the car can actually use at the current speed, optional counter-steer help,
// and an automatic gearbox. Physics-only (no Windows input code), so the headless tests can drive through it.
#include "../physics/car.h"

struct DriveAssists {
    double steerSpeedSens = 0.75;  // 0 = full lock at any speed .. 1 = limit lock to what the front tyres can use
    double counterSteer = 0.5;     // 0 off .. 1 strong: steers the front wheels toward the direction of travel in a slide
    double steerSpeed = 1.0;       // virtual wheel speed scale (0.5 slow .. 2 fast)
    int autoShift = 2;             // 0 off (paddles / keys), 1 on, 2 automatic only without a wheel
};

class VirtualSteer {
public:
    // target: stick or keys, -1..1 (+ = right, already shaped / dead-zoned); source 2 = gamepad, 3 = keyboard.
    // Returns CarInput::steer (fraction of half the car's lock).
    double Update(double target, int source, const Car& c, const DriveAssists& a, double dt);
    void Reset() { cur_ = 0; cs_ = 0; }
    double LockLimit() const { return limit_; }   // last speed-dependent lock limit (fraction of half lock)
    // Speed-dependent lock limit (fraction of half lock) the front tyres can use: kinematic angle for the
    // available lateral grip + the peak slip angle. sens 0 = no limit.
    static double Limit(const Car& c, double sens);
private:
    double cur_ = 0, cs_ = 0, limit_ = 1;
};

class AutoShifter {
public:
    // Adds shiftUp / shiftDown edges to `in` (keeps any manual request). Call every physics tick.
    void Update(const Car& c, CarInput& in, double dt);
    void Reset() { hold_ = 0; }
private:
    double hold_ = 0;
};
