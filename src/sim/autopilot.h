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
    const std::vector<double>& LineOffsets() const { return lineOff_; }   // racing line lateral offset per track point (m)

    double predictedLap = 0;      // speed-profile lap estimate at the autopilot's grip margin (s)
    double predictedFullLap = 0;  // the same line at the full grip physics_test measures (s)
    double target = 0;            // current target speed (m/s)
    double lineErr = 0;           // lateral error to the racing line (m, + = right)
private:
    const Track* track_ = nullptr;
    std::vector<double> vProfile_, lineOff_, lineK_;  // per track point: target speed, line offset, |curvature|
    std::vector<V3> line_;                            // racing line points
    int hold_ = 0;                                    // ticks until the next shift is allowed
};
