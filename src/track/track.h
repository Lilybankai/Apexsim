#pragma once
// Track = closed centreline (sampled every ~2 m) with width, height, banking and surfaces.
// Physics queries are analytic: (x,z) -> nearest centreline segment -> (s, t) -> height/normal/surface.
#include <vector>
#include <string>
#include "../core/mathx.h"
#include "surface_map.h"

enum Surface : int { SURF_ASPHALT = 0, SURF_KERB = 1, SURF_GRASS = 2, SURF_GRAVEL = 3, SURF_DIRT = 4, SURF_COUNT };

struct SurfaceProps {
    double grip;       // friction multiplier
    double rolling;    // extra rolling resistance coefficient
    double bumpAmp;    // m, amplitude of surface noise
    double bumpScale;  // m, wavelength of surface noise
};
const SurfaceProps& GetSurface(int s);
// Kerbs carry transverse rumble ridges (rounded, so a tyre rolls over them rather than being kicked):
// this pitch sets the kerb rumble rhythm heard and felt (speed / pitch Hz).
constexpr double kKerbRidgePitch = 0.5;   // m
constexpr double kKerbRidgeHeight = 0.006; // m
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
    int surfL = SURF_GRASS, surfR = SURF_GRASS; // surface beyond the kerb on each side
    double wallL = 99, wallR = 99;               // distance centreline -> nearest wall (m, 99 = none)
    double kerbH = 0.025;                        // kerb crown height (m): ~0.025 flat kerb, 0.06-0.1 sausage
};

// Vertical concrete wall: 2D segment, height above local ground, optional debris fence on top.
// nx,nz (derived in Finalize): unit normal pointing to the side the racing surface is on. Walls are
// one-sided for collision, so a car can never be resolved to the far side. endA/endB: free end
// (not joined to another wall piece), the only places a car can get round the wall.
struct Wall { double x0, z0, x1, z1, h, fence = 0; double nx = 0, nz = 0; bool endA = true, endB = true; };

class Track {
public:
    std::string name;
    std::vector<TrackPoint> pts;  // closed loop: pts.back() connects to pts[0]
    std::vector<Wall> walls;
    std::vector<double> curv;     // signed curvature per point (1/m, + = right-hander)
    double length = 0;
    double groundY = 0;           // terrain height when there is no heightfield (flat test track)
    double elevBaseAsl = 0;       // y = 0 corresponds to this altitude (m ASL), for display
    double airDensity = 0;        // kg/m^3 at this venue (track.ini air_density; 0 = the car's default)
    V3 startPos; double startYaw = 0, startS = 0; // grid pose
    bool hasPits = false; V3 pitA, pitB;          // pit building footprint line (far side of the pit lane)
    // racing line (lateral offset per point, m, + right): baked line.csv when present, else minimum curvature.
    // The autopilot drives it, the surface map rubbers it in, the renderer shows it.
    std::vector<double> line, lineV;              // lineV: baked predicted speed (m/s), may be empty
    bool lineBaked = false; std::string lineNote; // where the line came from (for the log)
    SurfaceMap surf;                              // road surface map (grip, micro-bumps, type, shader textures)
    // racing line + surface map for this geometry (LoadTrack / MakeTestTrack call it; call again after edits)
    void BuildLineAndSurface(const std::string& lineCsv, const SurfaceConfig& cfg);

    // Terrain heightfield (row-major z, x), bilinear. Empty = flat at groundY.
    std::vector<float> hf; int hfNx = 0, hfNz = 0; double hfX0 = 0, hfZ0 = 0, hfCell = 10;
    double TerrainH(double x, double z) const;
    V3 TerrainN(double x, double z) const;

    void Finalize();              // computes s, fwd, right, spatial grids
    GroundHit Query(double x, double z, int hintSeg = -1) const;
    // Point on centreline at distance s (wraps), plus lateral offset t.
    V3 At(double s, double t, V3* fwd = nullptr) const;
    // Walls whose segment passes within ~4 m of the cell containing (x,z).
    const std::vector<int>& WallsNear(double x, double z) const;

private:
    struct Cell { std::vector<int> segs; };
    double cellSize_ = 20, minX_ = 0, minZ_ = 0; int nx_ = 0, nz_ = 0;
    std::vector<Cell> grid_;
    double wCell_ = 16, wMinX_ = 0, wMinZ_ = 0; int wNx_ = 0, wNz_ = 0;
    std::vector<std::vector<int>> wallGrid_;
    double ProjectSeg(int i, double x, double z, double& t, double& u) const;
    double SurfaceH(int seg, double x, double z, int* surf, double* blend) const;
public:
    // Centreline height at fraction u along segment seg: a Catmull-Rom (cubic Hermite) curve through the
    // points, so the road profile is C1 (no slope kink every 2 m: a polyline gave the tyres a tonal v / 2 m
    // excitation as large as the real road texture). slope (optional): dh/ds along the segment.
    double CentreH(int seg, double u, double* slope = nullptr) const;
};

// Built-in flat test circuit (~3.4 km): long straight, hairpin, esses, fast sweepers, skidpad area.
Track MakeTestTrack();
// Load a processed track folder (track.csv, walls.csv, terrain.bin, track.ini). False + err on failure.
bool LoadTrack(const std::string& dir, Track& out, std::string& err);
