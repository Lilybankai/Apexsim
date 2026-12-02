#pragma once
// Racing line = lateral offset (m, + = right of the centreline) per track point.
//   - bounds: road width minus the car's half width + margin (more beside close walls), part of the kerbs
//   - MinCurvatureLine: K1999-style relaxation (fast, used at load when no baked line exists)
//   - the optimised minimum-lap-time line is baked by `physics_test -bakeline <track>` (Autopilot::Optimise)
//     into data/tracks/<track>/line.csv; LoadTrack uses it when it matches the geometry (hash) and the
//     autopilot, the surface map (rubbered line) and the renderer all read Track::line.
#include <cstdint>
#include <string>
#include <vector>

class Track;

void RacingLineBounds(const Track& t, std::vector<double>& lo, std::vector<double>& hi);
void MinCurvatureLine(const Track& t, const std::vector<double>& lo, const std::vector<double>& hi, std::vector<double>& o);
// signed horizontal curvature (1/m) of the line through the given offsets, +-h samples
void LineCurvature(const Track& t, const std::vector<double>& o, int h, std::vector<double>& k);
uint32_t TrackGeomHash(const Track& t);
// line.csv: "# hash <hex> n <count> lap <s>" then "offset,v" per point. False (+why) if missing / stale.
bool LoadRacingLine(const std::string& path, const Track& t, std::vector<double>& o, std::vector<double>* v, std::string* why);
bool SaveRacingLine(const std::string& path, const Track& t, const std::vector<double>& o, const std::vector<double>& v, double lapTime);
