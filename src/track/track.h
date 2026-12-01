#pragma once
// Track = closed centreline (sampled every ~2 m) with width, height, banking and surfaces.
// Physics queries are analytic: (x,z) -> nearest centreline segment -> (s, t) -> height/normal/surface.
#include <vector>
#include <string>
#include "../core/mathx.h"

enum Surface : int { SURF_ASPHALT = 0, SURF_KERB = 1, SURF_GRASS = 2, SURF_GRAVEL = 3, SURF_DIRT = 4, SURF_COUNT };

struct SurfaceProps {
    double grip;       // friction multiplier
    double rolling;    // extra rolling resistance coefficient
    double bumpAmp;    // m, amplitude of surface noise
    double bumpScale;  // m, wavelength of surface noise
};
const SurfaceProps& GetSurface(int s);
// Smooth 2D value noise, roughly -1..1, feature size = scale (m). Two octaves.
double RoadNoise(double x, double z, double scale);

struct GroundHit {
    double h = 0;          // ground height
    V3 n{0, 1, 0};         // ground normal
    int surface = SURF_GRASS;
    double s = 0, t = 0;   // distance along track, lateral offset (+ = right of centreline)
    int seg = -1;
};

struct TrackPoint {
    V3 p;               // centreline position (y = road height)
    double halfWidth;   // m, road half width
    double bank;        // rad, + = right side lower
    double kerbL, kerbR; // kerb width (m) at the left/right edge (0 = none)
    double s;           // cumulative distance
    V3 fwd, right;      // unit tangent / right vector (horizontal)
};

struct Wall { double x0, z0, x1, z1, h; };

class Track {
public:
    std::string name;
    std::vector<TrackPoint> pts;  // closed loop: pts.back() connects to pts[0]
    std::vector<Wall> walls;
    std::vector<double> curv;     // signed curvature per point (1/m, + = right-hander)
    double length = 0;
    double groundY = 0;           // height of terrain away from the track (flat test track)
    V3 startPos; double startYaw = 0; // grid / pit exit pose

    void Finalize();              // computes s, fwd, right, spatial grid
    GroundHit Query(double x, double z, int hintSeg = -1) const;
    // Point on centreline at distance s (wraps), plus lateral offset t.
    V3 At(double s, double t, V3* fwd = nullptr) const;

private:
    struct Cell { std::vector<int> segs; };
    double cellSize_ = 20, minX_ = 0, minZ_ = 0; int nx_ = 0, nz_ = 0;
    std::vector<Cell> grid_;
    double ProjectSeg(int i, double x, double z, double& t, double& u) const;
};

// Built-in flat test circuit (~3.4 km): long straight, hairpin, esses, fast sweepers, skidpad area.
Track MakeTestTrack();
