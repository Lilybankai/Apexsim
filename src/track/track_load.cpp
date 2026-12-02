// Loads a processed track folder written by tools/trackgen (no network, no third-party parsers):
//   track.csv   x,y,z,halfWidth,bank,kerbL,kerbR,surfL,surfR,wallL,wallR per ~2 m, from the finish line
//   walls.csv   x0,z0,x1,z1,height,fenceHeight
//   terrain.bin "APXT" nx nz x0 z0 cell yBaseAsl + nx*nz floats (row-major z, x)
//   track.ini   [track] name, start_s, elev_base_asl, air_density   [pits] x0,z0,x1,z1
//               [surface] age = s:age, s:age, ... (surface age knots 0..1 along s), seed
//   line.csv    optional baked racing line (physics_test -bakeline), ignored when stale
#include "track.h"
#include "../core/ini.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>

static bool ReadCsv(const std::string& path, int minCols, std::vector<std::vector<double>>& rows) {
    FILE* f = fopen(path.c_str(), "r");
    if (!f) return false;
    char line[512];
    while (fgets(line, sizeof line, f)) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
        std::vector<double> r;
        for (char* p = line; *p;) {
            char* e; double v = strtod(p, &e);
            if (e == p) break;
            r.push_back(v); p = e;
            while (*p == ',' || *p == ' ') p++;
        }
        if ((int)r.size() >= minCols) rows.push_back(std::move(r));
    }
    fclose(f);
    return true;
}

bool LoadTrack(const std::string& dir, Track& tr, std::string& err) {
    std::vector<std::vector<double>> rows;
    if (!ReadCsv(dir + "track.csv", 7, rows) || rows.size() < 100) { err = "missing or short " + dir + "track.csv"; return false; }
    Ini ini; ini.Load(dir + "track.ini");
    tr = Track{};
    tr.name = ini.GetS("track", "name", "Track");
    for (auto& r : rows) {
        TrackPoint p{V3{r[0], r[1], r[2]}, r[3], r[4], r[5], r[6], 0, {}, {}};
        if (r.size() >= 9) { p.surfL = Clamp((int)r[7], 0, SURF_COUNT - 1); p.surfR = Clamp((int)r[8], 0, SURF_COUNT - 1); }
        if (r.size() >= 11) { p.wallL = r[9]; p.wallR = r[10]; }
        tr.pts.push_back(p);
    }
    // De-quantise the profile: track.csv stores heights to 1 mm and bank to 0.001 rad, i.e. random +-0.5 mm
    // steps every 2 m point and 1.7 mm left-right steps across the axle wherever the bank ticks over. The
    // tyres felt that rounding as a uniform, slightly tonal (speed / 2 m) "texture" everywhere, as large as
    // the real surface: the old FFB road texture and camera shake were mostly this. A circular Gaussian
    // (sigma 2 points = 4 m) removes it; trackgen already smoothed the profile over 12 m, so the geometry
    // (crests, the Dipper, cambers) moves by well under a millimetre. x, z and widths are untouched (the
    // racing-line geometry hash does not change).
    {
        const int n = (int)tr.pts.size(), R = 6;
        double wk[2 * R + 1], ws = 0;
        for (int k = -R; k <= R; k++) { wk[k + R] = std::exp(-0.5 * (k / 2.0) * (k / 2.0)); ws += wk[k + R]; }
        std::vector<double> y(n), b(n);
        for (int i = 0; i < n; i++) {
            double sy = 0, sb = 0;
            for (int k = -R; k <= R; k++) { const TrackPoint& q = tr.pts[((i + k) % n + n) % n]; sy += wk[k + R] * q.p.y; sb += wk[k + R] * q.bank; }
            y[i] = sy / ws; b[i] = sb / ws;
        }
        for (int i = 0; i < n; i++) { tr.pts[i].p.y = y[i]; tr.pts[i].bank = b[i]; }
    }
    std::vector<std::vector<double>> w;
    if (ReadCsv(dir + "walls.csv", 5, w))
        for (auto& r : w) tr.walls.push_back(Wall{r[0], r[1], r[2], r[3], r[4], r.size() > 5 ? r[5] : 0.0});

    if (FILE* f = fopen((dir + "terrain.bin").c_str(), "rb")) {
        char magic[4]; int32_t nx = 0, nz = 0; float x0, z0, cell, base;
        bool ok = fread(magic, 1, 4, f) == 4 && memcmp(magic, "APXT", 4) == 0 && fread(&nx, 4, 1, f) && fread(&nz, 4, 1, f) &&
                  fread(&x0, 4, 1, f) && fread(&z0, 4, 1, f) && fread(&cell, 4, 1, f) && fread(&base, 4, 1, f);
        if (ok && nx > 1 && nz > 1 && nx * nz < 50000000) {
            fseek(f, 32, SEEK_SET);
            tr.hf.resize((size_t)nx * nz);
            if (fread(tr.hf.data(), 4, tr.hf.size(), f) == tr.hf.size()) { tr.hfNx = nx; tr.hfNz = nz; tr.hfX0 = x0; tr.hfZ0 = z0; tr.hfCell = cell; }
            else tr.hf.clear();
        }
        fclose(f);
    }
    tr.elevBaseAsl = ini.Get("track", "elev_base_asl", 0);
    tr.airDensity = ini.Get("track", "air_density", 0);
    tr.Finalize();
    // ground level for anything that still asks for a single height (e.g. the far horizon)
    double lo = 1e9; for (float h : tr.hf) lo = std::min(lo, (double)h);
    tr.groundY = tr.hf.empty() ? 0 : lo;
    if (ini.Has("pits", "x0")) {
        tr.hasPits = true;
        tr.pitA = V3{ini.Get("pits", "x0", 0), 0, ini.Get("pits", "z0", 0)};
        tr.pitB = V3{ini.Get("pits", "x1", 0), 0, ini.Get("pits", "z1", 0)};
    }
    SurfaceConfig sc;
    sc.seed = (uint32_t)ini.Get("surface", "seed", 1);
    {
        std::string a = ini.GetS("surface", "age", "");
        for (const char* p = a.c_str(); *p;) {
            char* e; double sv = strtod(p, &e); if (e == p) break; p = e;
            while (*p == ' ') p++;
            if (*p != ':') break; p++;
            double av = strtod(p, &e); if (e == p) break; p = e;
            sc.ageS.push_back(sv); sc.ageV.push_back(av);
            while (*p == ',' || *p == ' ') p++;
        }
    }
    tr.BuildLineAndSurface(dir + "line.csv", sc);
    tr.startS = ini.Get("track", "start_s", 20);
    V3 fw; tr.startPos = tr.At(tr.startS, -1.5, &fw); // grid slot slightly left of centre
    tr.startYaw = std::atan2(fw.x, fw.z);
    return true;
}
