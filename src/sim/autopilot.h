#pragma once
// Racing-line autopilot: minimum-curvature line + grip/power-limited speed profile, and a driver model
// that follows it (steering feed-forward + preview correction, pedals from the profile, auto shifting).
#include <vector>
#include "../physics/car.h"

class Autopilot {
public:
    void Build(const Track& t, const Car& car);        // line + speed profile for this car on this track
    bool Built(const Track& t) const { return track_ == &t && vProfile_.size() == t.pts.size(); }
    CarInput Drive(const Car& c, const CarInput& base); // call every physics tick (keeps shift timing)
    // Write the racing line / speed profile (s, offset, |k|, v) for offline inspection.
    bool DumpProfile(const char* path) const;
    // Offline: minimum-lap-time line for this car (QSS coordinate descent from the min-curvature line).
    // Returns the predicted lap; out = offsets, vOut = speed profile. physics_test -bakeline saves it.
    double Optimise(const Track& t, const Car& car, std::vector<double>& out, std::vector<double>& vOut, int sweeps = 12);
    // driver margin: fraction of mu0 the speed profile uses laterally / longitudinally. M7: 0.69 -> 0.75 once the
    // controller tracked the line's own stations (lateral error ~2 m -> < 0.7 m); 0.78 starts touching walls.
    static constexpr double kMarginLat = 0.75, kMarginLong = 0.777;
    // the grip physics_test measures (no margin): line optimisation and predictedFullLap
    static constexpr double kFullLat = 0.69 / 0.9, kFullLong = 0.715 / 0.9;
    const std::vector<double>& LineOffsets() const { return lineOff_; }   // racing line lateral offset per track point (m)

    bool minCurvature = false;    // true: ignore the track's (optimised) line, drive the plain minimum-curvature one
    double marginScale = 1;       // < 1: a less precise driver (e.g. physics_test's keyboard / pad human): set before Build
    double predictedLap = 0;      // speed-profile lap estimate at the autopilot's grip margin (s)
    double predictedFullLap = 0;  // the same line at the full grip physics_test measures (s)
    double target = 0;            // current target speed (m/s)
    double lineErr = 0;           // lateral error to the racing line (m, + = right)
private:
    const Track* track_ = nullptr;
    std::vector<double> vProfile_, lineOff_, lineK_;  // per track point: target speed, line offset, |curvature|
    std::vector<V3> line_;                            // racing line points
    int hold_ = 0;                                    // ticks until the next shift is allowed
    double mu0_ = 1.5, ka_ = 0, kd_ = 0, pWheel_ = 0, mass_ = 1300;
    double Solve(const std::vector<double>& o, double muLat, double muLong, std::vector<double>& v, std::vector<double>* kOut) const;
};
