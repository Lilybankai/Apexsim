#ifndef MATERIALS_HLSLI
#define MATERIALS_HLSLI
// World materials: scanned CC0 PBR sets (data/textures, see textures.txt) + procedural detail.
#include "lighting.hlsli"

Texture2D asphaltA : register(t10); Texture2D asphaltN : register(t11); Texture2D asphaltR : register(t12);
Texture2D concreteA : register(t13); Texture2D concreteN : register(t14); Texture2D concreteR : register(t15);
Texture2D grassA : register(t16); Texture2D grassN : register(t17); Texture2D grassR : register(t18);
Texture2D dirtA : register(t19); Texture2D dirtN : register(t20); Texture2D dirtR : register(t21);
Texture2D gravelA : register(t22); Texture2D gravelN : register(t23); Texture2D gravelR : register(t24);
Texture2D rockA : register(t25); Texture2D rockN : register(t26); Texture2D rockR : register(t27);
Texture2D barkA : register(t28); Texture2D barkN : register(t29); Texture2D barkR : register(t30);
Texture2D leavesA : register(t31); Texture2D leavesN : register(t32); Texture2D leavesR : register(t33);
Texture2D fabricA : register(t34); Texture2D fabricN : register(t35); Texture2D fabricR : register(t36);

struct TexS { float3 albedo; float2 nxy; float rough; float ao; float height; };

TexS SampleSetS(SamplerState ss, Texture2D A, Texture2D Nm, Texture2D R, float2 uv) {
    TexS t;
    t.albedo = A.Sample(ss, uv).rgb;
    t.nxy = Nm.Sample(ss, uv).rg * 2 - 1;
    float3 r = R.Sample(ss, uv).rgb;
    t.rough = r.r; t.ao = r.g; t.height = r.b;
    return t;
}
TexS SampleSet(Texture2D A, Texture2D Nm, Texture2D R, float2 uv) { return SampleSetS(sWrap, A, Nm, R, uv); }
TexS LerpS(TexS a, TexS b, float w) {
    TexS t;
    t.albedo = lerp(a.albedo, b.albedo, w); t.nxy = lerp(a.nxy, b.nxy, w);
    t.rough = lerp(a.rough, b.rough, w); t.ao = lerp(a.ao, b.ao, w); t.height = lerp(a.height, b.height, w);
    return t;
}
// Anti-tiling: blend the set with a rotated, rescaled copy of itself, weighted by large-scale noise,
// using the height map to make the transition look like material rather than a cross-fade.
TexS SampleSetATS(SamplerState ss, Texture2D A, Texture2D Nm, Texture2D R, float2 uv, float2 wxz) {
    TexS a = SampleSetS(ss, A, Nm, R, uv);
    float2 uv2 = float2(uv.x * 0.766 - uv.y * 0.643, uv.x * 0.643 + uv.y * 0.766) * 0.71 + 0.37;
    TexS b = SampleSetS(ss, A, Nm, R, uv2);
    float2 c = float2(0.766, 0.643); // rotate the second set's normals back
    b.nxy = float2(b.nxy.x * c.x + b.nxy.y * c.y, -b.nxy.x * c.y + b.nxy.y * c.x);
    float m = noiseTex.Sample(sWrap, wxz / 61.0).g;
    float w = saturate((m - 0.5 + (b.height - a.height) * 0.6) * 5 + 0.5);
    return LerpS(a, b, w);
}
TexS SampleSetAT(Texture2D A, Texture2D Nm, Texture2D R, float2 uv, float2 wxz) { return SampleSetATS(sWrap, A, Nm, R, uv, wxz); }

// Normal mapping without precomputed tangents (cotangent frame from screen derivatives). nxy: OpenGL convention.
float3 PerturbNormal(float3 N, float3 wp, float2 uv, float2 nxy, float strength) {
    float3 dp1 = ddx(wp), dp2 = ddy(wp);
    float2 duv1 = ddx(uv), duv2 = ddy(uv);
    float3 dp2perp = cross(dp2, N), dp1perp = cross(N, dp1);
    float3 T = dp2perp * duv1.x + dp1perp * duv2.x;
    float3 B = dp2perp * duv1.y + dp1perp * duv2.y;
    float invmax = rsqrt(max(max(dot(T, T), dot(B, B)), 1e-20));
    nxy *= strength;
    float nz = sqrt(saturate(1 - dot(nxy, nxy)));
    return normalize(T * (invmax * nxy.x) - B * (invmax * nxy.y) + N * nz);
}

float AAStep(float edge, float x) { float fw = max(fwidth(x), 1e-5); return saturate((x - edge) / fw + 0.5); }
float AABand(float x, float halfW) { float fw = max(fwidth(x), 1e-5); return saturate((halfW - abs(x)) / fw + 0.5); }

// ---------------- asphalt: u = lateral (m), v = distance (m), aux = half width; vertex col: r rubber, g edge dust, a AO
// Road surface map (src/track/surface_map.h, the same bytes the tyres / audio use), bound by the scene:
//   surfMap  65 x rows: r wear (0.5 + rubber/2 - dust/2), g patch signed distance (128 + 64 m), b braking zone, a joint distance (m)
//   surfRow   1 x rows: r surface age (0 fresh .. 1 old), b racing-line offset (t / 20 m + 0.5)
// matP: x = 1 / rows, y = row step (m), z = 1 when the map is bound.
Texture2D surfMap : register(t38);
Texture2D surfRow : register(t39);
static const float kLane = 3.6;            // longitudinal paving joints at u = k * kLane (surface_map.cpp)
static const float kPaintInset = 0.32, kPaintHalf = 0.075; // SurfaceMap::kPaint*
// Low preset (wind.w = 1): one scan sample (no anti-tiling, no close-range detail) plus the surface map, with the
// procedural noise terms replaced by their means (about 10 fewer texture samples on the biggest pixel load).
// The other presets take the full path (identical look).
// Procedural road aggregate (src/render/texture.cpp MakeAggregateTexture): R albedo factor / 2 (mean 1), G height,
// B/A normal x/y (OpenGL convention like the scans). Box-filtered mips: the grain fades to its mean with distance.
Texture2D aggTex : register(t40);
static const float kAggTileM = 0.8;        // metres per aggregate tile (3-8 mm stones)

// integer hash -> [0, 1): stable for the large cell indices along a 6 km road (the float Hash() loses precision there)
float HashI(int2 c, uint seed) {
    uint h = (uint)c.x * 374761393u + (uint)c.y * 668265263u + seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16;
    return (h & 0xffffffu) / 16777215.0;
}
// Exact box-filtered coverage of the band |x| < halfW over a pixel footprint fw (same units). A thin line keeps its
// true average coverage at distance (it fades) instead of widening to a pixel-wide grey smear that crawls.
float LineCov(float x, float halfW, float fw) {
    fw = max(fw, 1e-5);
    return saturate((min(x + fw * 0.5, halfW) - max(x - fw * 0.5, -halfW)) / fw);
}
// World distance to the iso-line n = c of a smooth field sampled at road coordinates p (m), from the screen-space
// derivatives (no extra fetches). Returns (distance, pixel footprint across the line), both in metres.
// Must be called in uniform control flow.
float2 IsoDist(float n, float c, float2 p) {
    float2 dpx = ddx(p), dpy = ddy(p);
    float dnx = ddx(n), dny = ddy(n);
    float det = dpx.x * dpy.y - dpx.y * dpy.x;
    det = abs(det) > 1e-12 ? det : 1e-12;
    float2 g = float2(dpy.y * dnx - dpx.y * dny, -dpy.x * dnx + dpx.x * dny) / det;
    float gl = max(length(g), 1e-3);
    return float2(abs(n - c) / gl, (abs(dnx) + abs(dny)) / gl);
}
// Scattered small spots in cells of size cellM (road coords, m): returns coverage; `dens` = probability per cell,
// radius r (m), stretched along v by `elong`. Fades to the mean coverage once a spot is under ~1.5 pixels.
float Spots(float2 p, float2 cellM, float dens, float r, float elong, uint seed, float fwM) {
    float2 q = p / cellM;
    int2 c = (int2)floor(q);
    float h = HashI(c, seed);
    float2 ctr = (float2(HashI(c, seed + 1u), HashI(c, seed + 2u)) * 0.6 + 0.2) * cellM;
    float rr = r * (0.6 + 0.8 * HashI(c, seed + 3u));
    float2 d = (p - (float2(c) * cellM + ctr)) / float2(1, elong);
    float cov = saturate((rr - length(d)) / max(fwM, 1e-5) + 0.5) * step(h, dens);
    float mean = dens * 3.1416 * r * r * elong / (cellM.x * cellM.y);
    return lerp(cov, saturate(mean), saturate(fwM / r * 0.7 - 0.5));
}

void MatAsphalt(inout Surface s, float3 wp, float3 uva, float4 vcol) {
    float u = uva.x, v = uva.y, hw = uva.z;
    float2 ruv = float2(u, v);                  // road coordinates (m): u across (+ right), v along
    float2 uv = ruv / 2.0;
    const bool cheap = wind.w > 0.5;
    TexS t;
    [branch] if (cheap) t = SampleSetS(sRoad, asphaltA, asphaltN, asphaltR, uv);
    else t = SampleSetATS(sRoad, asphaltA, asphaltN, asphaltR, uv, wp.xz);
    // surface map (fallback without it: vertex rubber / dust, mid age)
    float rub = vcol.r, dust = vcol.g * 0.6, patchSd = 2, brake = 0, joint = 1, age = 0.5, lineU = 0;
    if (matP.z > 0.5) {
        float2 suv = float2((u / 0.3 + 32.5) / 65.0, (v / matP.y + 0.5) * matP.x);
        float4 m = surfMap.Sample(sWrap, suv);
        float4 row = surfRow.Sample(sWrap, float2(0.5, suv.y));
        age = row.r; lineU = (row.b - 0.5) * 20;
        rub = saturate((m.r - 0.502) * 2); dust = saturate((0.502 - m.r) * 2);
        patchSd = (m.g * 255 - 128) / 64; brake = m.b; joint = m.a;
    }
    float fwV = max(fwidth(v), 1e-5), fwU = max(fwidth(u), 1e-5);
    // procedural noise terms (Low: their means). HLSL ?: evaluates both sides, so these are real branches.
    float macro = 0.5, rubN = 0.5, marb = 0.5, paintN = 0.5;
    float4 n1 = 0.5, n2 = 0.5, ag = float4(0.5, 0.5, 0.5, 0.5);
    [branch] if (!cheap) {
        macro = noiseTex.Sample(sWrap, wp.xz / 140.0).r;
        rubN = noiseTex.Sample(sWrap, float2(u * 1.1, v / 23.0)).b;     // streaky along the direction of travel
        marb = noiseTex.Sample(sWrap, wp.xz / 1.3).b;
        paintN = noiseTex.Sample(sWrap, float2(v / 3.0, u)).b;
        n1 = noiseTex.Sample(sWrap, ruv / 23.0);                        // g: mottling 0.3-1.5 m, b: stains, r: crack warp
        n2 = noiseTex.Sample(sWrap, ruv * float2(1 / 27.0, 1 / 71.0));  // g: sealed-crack network, r: its mask, b: open cracks
        // aggregate grain, rotated by atan(3/4): the tile then repeats only every 5 tiles (4 m) along and across the
        // road, so it neither shows a pattern nor strobes at speed (at 280 km/h the car moves 0.65 m per frame).
        // Beyond ~35 m its mips are flat (mean 1): skip the fetch there.
        float2 ra = float2(ruv.x * 0.8 + ruv.y * 0.6, -ruv.x * 0.6 + ruv.y * 0.8) / kAggTileM;
        float2 rax = ddx(ra), ray = ddy(ra);
        [branch] if (dot(wp - eyeMain.xyz, wp - eyeMain.xyz) < 35 * 35) {
            ag = aggTex.SampleGrad(sRoad, ra, rax, ray);
            float2 nx = ag.ba * 2 - 1;
            ag.ba = float2(nx.x * 0.8 + nx.y * 0.6, -nx.x * 0.6 + nx.y * 0.8) * 0.5 + 0.5;   // back to road axes (y is image-up)
        }
    }
    float aggA = ag.r * 2, aggH = ag.g;
    float2 aggN = ag.ba * 2 - 1;
    // derivative-based crack distances (uniform control flow; meaningless on Low, masked there)
    float2 snakeD = IsoDist(n2.g, 0.5, ruv);
    float2 openD = IsoDist(n2.b, 0.5, ruv);

    float3 alb = t.albedo * (0.85 + 0.3 * macro);
    // aggregate contrast (the scan was flattened when it was brightened)
    float l0 = dot(t.albedo, float3(0.33, 0.34, 0.33));
    alb *= saturate(0.55 + l0 / 0.065 * 0.45);
    // grain: light chips and dark binder at close range (mips fade it to 1 with distance)
    alb *= lerp(1, aggA, 0.6);
    float rough = lerp(0.62, 0.95, t.rough) * lerp(1, 1.12 - 0.24 * aggH, 0.5);
    // surface age: old asphalt is bleached and open (lighter, greyer, rougher); fresh is dark and tight
    alb *= lerp(0.86, 1.10, age);
    alb = lerp(alb, dot(alb, 0.333), 0.25 * age);
    rough = lerp(rough * 0.92, min(1, rough * 1.05), age);
    // laid in strips: slightly different aggregate tone per paving lane
    float run = Hash(float2(floor(v / 160.0), floor(u / kLane + 10)));
    alb *= 0.95 + 0.10 * run;
    // mottling (0.3-1.5 m): uneven wear, binder-rich and lean spots. This is the texture that reads as motion at 10-60 m
    alb *= (0.84 + 0.32 * n1.g) * (0.88 + 0.24 * n1.r);
    // stains: darker, slightly glossy blotches (oil, coolant, old rubber)
    float stain = saturate((n1.b - 0.66) * 5) * (cheap ? 0 : 1);
    alb *= 1 - 0.28 * stain;
    rough = lerp(rough, rough * 0.8, stain);
    // repair patches (from the map): darker, smoother fresh asphalt with a sealed edge
    float inPatch = saturate(-patchSd / max(fwidth(patchSd), 1e-4) + 0.5);
    if (inPatch > 0.001) {
        float tone = 0.80;
        [branch] if (!cheap) tone = 0.70 + 0.14 * noiseTex.Sample(sWrap, wp.xz / 37.0).r;
        alb = lerp(alb, alb * tone, inPatch);
        rough = lerp(rough, rough * 0.86, inPatch);
    }
    float edgeSeal = LineCov(patchSd, 0.035, max(fwidth(patchSd), 1e-5));
    // paving joints: transverse run ends (map distance field) + longitudinal lane joints, crack-sealed (dark, glossy bands)
    float jT = LineCov(joint, 0.022, max(fwidth(joint), 1e-5));
    float dl = u - kLane * round(u / kLane) + (cheap ? 0 : (n1.r - 0.5) * 0.12);   // the sealer wanders a little
    float jL = LineCov(dl, 0.028, fwU) * step(abs(u), hw - 0.5) * 0.85;
    float seal = max(edgeSeal, max(jT, jL));
    // sealed cracks ("tar snakes"): meandering glossy black bands of crack sealer, more on the old surface; and
    // short transverse cracks every few metres (thermal cracking), some sealed, some open
    float open = 0;
    [branch] if (!cheap) {
        float inRoad = step(abs(u), hw - 0.45) * (1 - inPatch);
        float snakeMask = saturate((n2.r - 0.63 + 0.30 * age) * 5) * inRoad;
        float snakeW = 0.016 + 0.012 * n1.g;
        seal = max(seal, LineCov(snakeD.x, snakeW, snakeD.y) * snakeMask);
        // open hairline cracks on the old surface (dark, not glossy)
        float openMask = saturate((n2.r - 0.80 + 0.5 * age) * 4) * saturate(age * 2 - 0.7) * inRoad;
        open = LineCov(openD.x, 0.0035, openD.y) * openMask;
        // transverse cracks: irregular spacing (no periodic strobing), part- or full-width, wavy
        float vw = v + (n1.r - 0.5) * 0.8 + (n2.b - 0.5) * 0.05;
        const float P = 7.0;
        int k = (int)floor(vw / P);
        float c = (0.2 + 0.6 * HashI(int2(k, 3), 11u)) * P;
        float dv = vw - (k * P + c);
        float present = step(HashI(int2(k, 5), 11u), 0.3 + 0.5 * age);
        float ua = lerp(-hw, hw, HashI(int2(k, 7), 11u) * 0.7), ub = ua + (0.5 + 1.5 * HashI(int2(k, 9), 11u)) * hw;
        float span = saturate((u - ua) / fwU + 0.5) * saturate((ub - u) / fwU + 0.5);
        float sealed = step(0.35, HashI(int2(k, 13), 11u));
        float tc = present * span * inRoad;
        seal = max(seal, LineCov(dv, 0.032, fwV) * tc * sealed);
        open = max(open, LineCov(dv, 0.004, fwV) * tc * (1 - sealed) * saturate(age * 2));
    }
    alb = lerp(alb, float3(0.018, 0.018, 0.019), seal * 0.88);
    rough = lerp(rough, 0.55, seal);                                  // crack sealer has a sheen toward the sun, but stays dark
    s.spec = lerp(1, 0.55, seal);                                     // against the sky at grazing angles
    alb *= 1 - 0.75 * open;
    // racing line rubber: darker, smoother (two tyre tracks), streaked along the direction of travel; dust / marbles off line
    rub *= 0.55 + 0.6 * rubN;
    alb *= 1 - 0.42 * rub;
    rough = lerp(rough, rough * 0.75, rub);
    alb = lerp(alb, alb * float3(1.25, 1.18, 1.08) * (0.92 + 0.16 * marb), dust * 0.6);
    rough = lerp(rough, min(1, rough * 1.08), dust);
    // braking zones: dark tyre marks streaked along the direction of travel
    if (brake > 0.02) {
        float st = 0.5;
        [branch] if (!cheap) st = noiseTex.Sample(sWrap, float2(u * 0.9, v / 37.0)).g * 0.7 + noiseTex.Sample(sWrap, float2(u * 2.3 + 0.4, v / 11.0)).b * 0.3;
        float mark = saturate(brake * 1.6) * saturate((st - 0.36) * 3.5);
        alb *= 1 - 0.62 * mark;
        rough = lerp(rough, rough * 0.75, mark);
    }
    float oil = 0, pellet = 0, stone = 0;
    [branch] if (!cheap) {
        // lock-up skid marks in the braking zones: pairs of dark tyre-width stripes (1.65 m track), 6-26 m long, fading out
        // along their length, scattered around the racing line. Long and dark: they read at 50-150 m.
        if (brake > 0.05) {
            const float SP = 19.0;
            int k = (int)floor(v / SP);
            float h0 = HashI(int2(k, 1), 51u), h1 = HashI(int2(k, 2), 51u), h2 = HashI(int2(k, 3), 51u);
            float v0 = k * SP + h1 * SP * 0.5, len = 6 + 20 * h2;
            float along = (v - v0) / len;
            float inLen = saturate(along / max(fwV / len, 1e-4) + 0.5) * saturate((1 - along) / max(fwV / len, 1e-4) + 0.5);
            float cu = lineU + (HashI(int2(k, 4), 51u) - 0.5) * 1.6 + (n1.r - 0.5) * 0.4 * along;
            float tyre = max(LineCov(u - cu - 0.825, 0.14, fwU), LineCov(u - cu + 0.825, 0.14, fwU));
            float skid = tyre * inLen * step(h0, 0.25 + 0.6 * saturate(brake * 1.5)) * (1 - 0.7 * saturate(along)) * (0.6 + 0.4 * rubN);
            alb *= 1 - 0.6 * skid;
            rough = lerp(rough, rough * 0.7, skid);
        }
        // oil drips down the middle of the racing line (between the tyre tracks), most where the cars brake and idle
        float du = u - lineU;
        float band = saturate(1 - abs(du) / 0.55);
        [branch] if (band > 0) {
            float dens = band * (0.06 + 0.5 * brake);
            oil = Spots(float2(du, v), float2(0.16, 0.45), dens, 0.03, 2.2, 21u, fwV);
            oil = max(oil, band * band * (0.05 + 0.25 * brake) * saturate(n1.b * 1.6 - 0.3));   // the diffuse oily strip
        }
        // marbles (rubber pellets) and small stones off line, where the map says dust
        float md = saturate(dust * 1.4 - 0.15) * step(abs(u), hw - 0.1);
        [branch] if (md > 0) {
            pellet = Spots(ruv, float2(0.07, 0.07), md * 0.55, 0.008, 1.3, 31u, fwV);
            stone = Spots(ruv + 0.031, float2(0.11, 0.11), md * 0.35, 0.006, 1.0, 41u, fwV);
        }
    }
    alb *= 1 - 0.55 * oil;
    rough = lerp(rough, 0.3, oil * 0.8);
    alb = lerp(alb, float3(0.025, 0.024, 0.024), pellet * 0.9);
    alb = lerp(alb, float3(0.30, 0.29, 0.27), stone * 0.8);
    // white edge lines (worn paint): chips and aggregate tops showing through, grain in the paint, rubber on it
    float edgeL = LineCov(abs(u) - (hw - kPaintInset), kPaintHalf, fwU) * saturate(0.55 + paintN);
    float chip = cheap ? 0 : saturate((aggH - 0.80) * 8) * 0.7 + saturate((n2.b - 0.72) * 6) * 0.6;
    edgeL *= 1 - saturate(chip);
    // start / finish line + grid boxes
    float sl = LineCov(v - 0.5, 0.35, fwV) * step(abs(u), hw - 0.2);
    float3 paint = float3(0.62, 0.62, 0.60) * (0.85 + 0.3 * t.albedo.g * 4) * lerp(1, aggA, 0.18) * (1 - 0.35 * rub);
    float pcov = max(edgeL, sl);
    alb = lerp(alb, paint, pcov);
    rough = lerp(rough, 0.55, pcov);
    s.albedo = alb;
    s.rough = rough;
    s.ao = lerp(1, t.ao, 0.8) * vcol.a * lerp(1, saturate(0.75 + 0.5 * aggH), 0.6);
    float2 nxy = t.nxy + aggN * 0.9 * (1 - seal);
    s.N = PerturbNormal(s.N, wp, uv, nxy, lerp(1.0, 0.45, max(pcov, max(seal, rub * 0.5))) * (0.8 + 0.4 * age));
}

// ---------------- kerb: painted concrete, red/white blocks along v
void MatKerb(inout Surface s, float3 wp, float3 uva, float4 vcol) {
    float2 uv = float2(uva.x, uva.y) / 1.8;
    TexS t = SampleSetS(sRoad, concreteA, concreteN, concreteR, uv);
    float blk = frac(uva.y / 2.0);
    float fw = fwidth(uva.y / 2.0);
    float w = smoothstep(0.5 - fw, 0.5 + fw, blk) - smoothstep(1 - fw, 1, blk);
    float wear = noiseTex.Sample(sWrap, wp.xz / 4.0).b;
    float3 red = float3(0.42, 0.03, 0.025), white = float3(0.62, 0.62, 0.60);
    float3 paint = lerp(red, white, w);
    float4 ag = aggTex.Sample(sWrap, float2(uva.x, uva.y) / kAggTileM);
    float chip = saturate((wear - 0.62) * 3) + saturate((ag.g - 0.78) * 6) * 0.6;
    float3 alb = lerp(paint * lerp(1, ag.r * 2, 0.22), t.albedo * 0.5, saturate(chip));
    // rubber on the kerb where cars ride it, streaked along the direction of travel
    float streak = noiseTex.Sample(sWrap, float2(uva.x * 1.7, uva.y / 13.0)).b;
    alb *= 1 - (0.25 + 0.3 * streak) * saturate(vcol.r * 1.2);
    s.albedo = alb * (0.85 + 0.3 * t.albedo.g);
    s.rough = lerp(0.5, 0.8, t.rough);
    s.ao = t.ao * vcol.a;
    s.N = PerturbNormal(s.N, wp, uv, t.nxy, 0.6);
}

// Verge detail beside the road (uva = lateral t, s, road-side edge |t| > 0; uva.z = 0 elsewhere): tyre ruts where cars
// run wide (two compacted bands a track apart, coming and going along the lap), stones thrown off the road, clumps.
// Returns (rut coverage, stone coverage, clump, edge proximity 0..1).
float4 VergeDetail(float3 uva) {
    float e = abs(uva.x) - uva.z, v = uva.y;
    float fwE = max(fwidth(e), 1e-5);
    float4 nn = noiseTex.Sample(sWrap, float2(e / 3.0, v / 29.0));
    float rutOn = saturate((noiseTex.Sample(sWrap, float2(v / 97.0, 0.37)).r - 0.42) * 4);
    float rOff = 0.30 + 0.3 * nn.r;
    float rut = max(LineCov(e - rOff - 0.15, 0.14, fwE), LineCov(e - rOff - 1.8, 0.14, fwE)) * rutOn;
    float4 ag = aggTex.Sample(sWrap, float2(uva.x, v) / (kAggTileM * 3.2));
    float stone = saturate((ag.g - 0.5) * 3) * saturate(1.3 - e * 0.3) * (0.4 + 0.6 * nn.g);
    float clump = saturate((nn.b - 0.6) * 4);
    return float4(rut, stone * (0.55 + 0.45 * ag.r), clump, saturate(1 - e / 0.7));
}
// ---------------- grass verges + terrain (dry Australian summer grass, dirt wear, rock on steep slopes)
void MatGround(inout Surface s, float3 wp, float3 uva, float4 vcol, bool far) {
    float2 uvG = wp.xz / 2.5;
    TexS g = SampleSetAT(grassA, grassN, grassR, uvG, wp.xz);
    float m1 = noiseTex.Sample(sWrap, wp.xz / 420.0).r, m2 = noiseTex.Sample(sWrap, wp.xz / 85.0).g, m3 = noiseTex.Sample(sWrap, wp.xz / 23.0).b;
    // dryness / greenness variation (no saturated greens)
    float dry = saturate(m1 * 1.4 - 0.35 + (far ? 0.2 : -0.1));
    float3 alb = g.albedo * lerp(float3(0.78, 1.0, 0.95), float3(1.08, 1.0, 0.80), dry);
    alb *= 0.72 + 0.45 * m2;
    // clumps / darker tussocks at mid scale (breaks up the flat look at distance)
    alb *= 0.8 + 0.35 * noiseTex.Sample(sWrap, wp.xz / 9.0).b;
    // worn dirt patches
    float dirtW = saturate((m2 * 0.7 + m3 * 0.3 - 0.66) * 6) + vcol.g;
    if (dirtW > 0.001) {
        TexS d = SampleSet(dirtA, dirtN, dirtR, wp.xz / 1.5);
        float hb = saturate(dirtW + (d.height - g.height) * 0.8);
        g = LerpS(g, d, saturate(hb)); alb = lerp(alb, d.albedo * 0.9, saturate(hb));
    }
    // rock on steep terrain (biplanar)
    float steep = saturate((0.82 - s.Ng.y) * 6) * (1 - vcol.b);
    if (steep > 0.001) {
        float2 uvR = abs(s.Ng.x) > abs(s.Ng.z) ? wp.zy / 2.7 : wp.xy / 2.7;
        TexS r = SampleSet(rockA, rockN, rockR, uvR);
        float hb = saturate(steep + (r.height - 0.5) * 0.6);
        g = LerpS(g, r, hb); alb = lerp(alb, r.albedo * float3(0.95, 0.85, 0.75), hb);
    }
    // vertex blue: distant ring / skirt beyond the DEM -> forested ridges and paddocks (dark olive with dry patches)
    if (vcol.b > 0.01) {
        float m4 = noiseTex.Sample(sWrap, wp.xz / 1700.0).r, m5 = noiseTex.Sample(sWrap, wp.xz / 260.0).g;
        float3 bush = float3(0.045, 0.055, 0.032) * (0.8 + 0.4 * m5);
        float3 paddock = g.albedo * float3(1.05, 0.98, 0.78) * 0.9;
        float3 farAlb = lerp(bush, paddock, saturate((m4 - 0.55) * 4));
        alb = lerp(alb, farAlb, vcol.b);
    }
    // verge strip beside the road (uva.z = road-side edge): tyre ruts worn to dirt, stones thrown off the road
    if (!far && uva.z > 0.5) {
        float4 vd = VergeDetail(uva);
        float3 bare = float3(0.16, 0.11, 0.07) * (0.8 + 0.4 * vd.z);
        alb = lerp(alb, bare, vd.x * 0.75);
        alb = lerp(alb, float3(0.20, 0.19, 0.17) * (0.6 + 0.8 * vd.y), saturate(vd.y * 1.2) * vd.w);
    }
    s.albedo = alb;
    s.rough = lerp(0.75, 1.0, g.rough);
    s.spec = 0.5;
    s.ao = lerp(1, g.ao, 0.7) * vcol.a;
    s.N = PerturbNormal(s.N, wp, uvG, g.nxy, 0.9);
}

void MatDirt(inout Surface s, float3 wp, float3 uva, float4 vcol) {
    float2 uv = wp.xz / 1.5;
    TexS d = SampleSetAT(dirtA, dirtN, dirtR, uv, wp.xz);
    float3 da = d.albedo;
    da = lerp(dot(da, float3(0.3, 0.5, 0.2)).xxx, da, 0.6) * float3(1.0, 0.95, 0.9);   // dusty, less saturated red-brown
    float3 alb = da * (0.75 + 0.3 * noiseTex.Sample(sWrap, wp.xz / 50).g);
    float rough = lerp(0.8, 1.0, d.rough), nStr = 1.0;
    float4 vd = VergeDetail(uva);
    if (uva.z > 0.5) {
        alb *= 1 - 0.32 * vd.x; rough = lerp(rough, 0.72, vd.x); nStr = 1 - 0.6 * vd.x;              // ruts: compacted, darker, smooth
        alb = lerp(alb, float3(0.20, 0.19, 0.17) * (0.6 + 0.8 * vd.y), saturate(vd.y * 1.4));     // grey stones / road chips
        alb = lerp(alb, alb * float3(0.72, 0.70, 0.55), vd.z * 0.8);                               // dry grass / organic clumps
        alb = lerp(alb, lerp(alb, float3(0.16, 0.15, 0.14), 0.35), vd.w * 0.7);                    // asphalt crumbs + dust at the edge
    }
    s.albedo = alb;
    s.rough = rough; s.spec = 0.6; s.ao = d.ao * vcol.a;
    s.N = PerturbNormal(s.N, wp, uv, d.nxy, nStr);
}
void MatGravel(inout Surface s, float3 wp, float3 uva, float4 vcol) {
    float2 uv = wp.xz / 2.0;
    TexS d = SampleSetAT(gravelA, gravelN, gravelR, uv, wp.xz);
    s.albedo = d.albedo * float3(0.92, 0.88, 0.80);
    s.rough = lerp(0.6, 0.95, d.rough); s.ao = d.ao * vcol.a;
    s.N = PerturbNormal(s.N, wp, uv, d.nxy, 1.0);
}

// ---------------- concrete walls: u along the wall (m), v height above the base (m)
void MatConcrete(inout Surface s, float3 wp, float3 uva, float4 vcol) {
    float2 uv = float2(uva.x, -uva.y) / 1.8;
    TexS t = SampleSet(concreteA, concreteN, concreteR, uv);
    float3 alb = t.albedo * 0.95;
    float h = uva.y;
    // painted sections (white, worn) on some runs
    float sec = Hash(float2(floor(uva.x / 48.0), 4.2));
    float wear = noiseTex.Sample(sWrap, float2(uva.x, uva.y * 3) / 5.0).b;
    if (sec < 0.35) alb = lerp(alb, float3(0.68, 0.68, 0.66), saturate(0.85 - wear * 0.6));
    // road grime splash at the bottom, tyre rub marks
    float grime = saturate(1 - h / 0.7) * (0.6 + 0.4 * noiseTex.Sample(sWrap, float2(uva.x / 3, h)).g);
    alb *= 1 - 0.45 * grime;
    // precast barrier units (3 m): a slightly different tone per unit and a dark sealed joint between them. Regular
    // close verticals are what the eye reads speed from on the walled sections (Conrod, the Mountain)
    float unitN = uva.x / 3.0;
    alb *= 0.93 + 0.14 * Hash(float2(floor(unitN), 7.7));
    float joint = AABand(frac(unitN + 0.5) - 0.5, 0.006);
    alb = lerp(alb, alb * 0.25, joint * 0.85);
    s.albedo = alb;
    s.rough = lerp(0.7, 0.95, t.rough);
    s.ao = t.ao * vcol.a * lerp(0.75, 1, saturate(h / 0.25));
    s.N = PerturbNormal(s.N, wp, uv, t.nxy, 1.0);
}

// ---------------- chain-link debris fence: analytic coverage so the wire stays stable at any distance
// u along (m), v height (m). Returns alpha (coverage).
float ChainLink(float2 uv) {
    const float cell = 0.06, wire = 0.0035;
    float a = (uv.x + uv.y) / cell, b = (uv.x - uv.y) / cell;
    float w = wire / cell * 1.414;
    // exact box filter of a periodic wire (width w per unit period) over the pixel footprint: the integral of the
    // wire pattern from x - f/2 to x + f/2, divided by f. Keeps the average coverage right at any distance, so
    // the mesh fades to an even haze instead of moire.
    float fa = max(fwidth(a), 1e-4), fb = max(fwidth(b), 1e-4);
    // integral of the 0/1 wire pattern from 0 to x (wire centred on integers)
    #define WIRE_I(x) (floor(x) * w + clamp(frac(x) - (1 - w * 0.5), 0, w * 0.5) + min(frac(x), w * 0.5))
    float ca = (WIRE_I(a + fa * 0.5) - WIRE_I(a - fa * 0.5)) / fa;
    float cb = (WIRE_I(b + fb * 0.5) - WIRE_I(b - fb * 0.5)) / fb;
    #undef WIRE_I
    ca = saturate(ca); cb = saturate(cb);
    return 1 - (1 - ca) * (1 - cb);
}

// ---------------- generic (brand-free) signage: abstract colour fields, stripes, roundels, chevrons (no text/logos)
// base colour = material colour x vertex colour (already in s.albedo); uva.x = metres along the board,
// uva.y = 0..1 up the board, uva.z = seed + 1000 * board height in decimetres (0 = 1 m). matP.x adds to the seed.
float SignBox(float2 p, float2 lo, float2 hi) {
    float2 fw = max(fwidth(p), 1e-4);
    float2 a = saturate((p - lo) / fw + 0.5) * saturate((hi - p) / fw + 0.5);
    return a.x * a.y;
}
void MatSign(inout Surface s, float3 uva) {
    // uva.z is interpolated: round it before hashing, or interpolation error picks a different design per pixel (speckle)
    float code = floor(uva.z + 0.5);
    float seed = fmod(code, 1000) + floor(matP.x + 0.5);
    float H = max(floor(code / 1000) * 0.1, 0.0); if (H < 0.05) H = 1;
    float2 p = float2(uva.x, uva.y * H);              // metres on the board
    float h0 = Hash(float2(seed, 1.7)), h1 = Hash(float2(seed, 5.1)), h2 = Hash(float2(seed, 9.2));
    float3 c0 = s.albedo;
    float lum = dot(c0, float3(0.2126, 0.7152, 0.0722));
    float3 c1 = lum > 0.2 ? float3(0.015, 0.016, 0.02) : float3(0.72, 0.72, 0.70);   // contrasting ink
    float3 c2 = lerp(float3(0.62, 0.035, 0.02), float3(0.85, 0.45, 0.01), h1);         // accent red .. amber
    if (abs(c0.r - c2.r) + abs(c0.g - c2.g) < 0.2) c2 = float3(0.01, 0.09, 0.35);
    float period = max(H * 2.6, 1.2) * (1 + h2);
    float x = (frac(p.x / period) - 0.5) * period;     // metres from the repeat centre
    int type = (int)(h0 * 4.0);
    float ink = 0, acc = 0;
    if (type == 0) {           // band along the bottom + roundel
        ink = SignBox(p, float2(-1e4, 0), float2(1e4, H * 0.22));
        float r = length(float2(x, p.y - H * 0.6)) - H * 0.26;
        acc = saturate(0.5 - r / max(fwidth(r), 1e-4));
    } else if (type == 1) {    // diagonal two-tone split
        float dgl = frac((p.x + p.y * 0.8) / period);
        ink = SignBox(float2(dgl, 0.5), float2(0.25, 0), float2(0.6, 1));
    } else if (type == 2) {    // frame + abstract block mark (bars of differing length, not letters)
        float fr = H * 0.07;
        ink = 1 - SignBox(float2(frac(p.x / period) * period, p.y), float2(fr, fr), float2(period - fr, H - fr));
        float b1 = SignBox(float2(x, p.y), float2(-period * 0.3, H * 0.55), float2(period * (0.05 + 0.2 * h1), H * 0.72));
        float b2 = SignBox(float2(x, p.y), float2(-period * 0.3, H * 0.3), float2(period * 0.3, H * 0.45));
        acc = max(b1, b2);
    } else {                   // chevrons
        float cx = abs(frac(p.x / (H * 0.9)) - 0.5) * 2;
        float cv = frac((p.y / H) * 1.2 + cx * 0.6);
        ink = SignBox(float2(cv, 0.5), float2(0.0, 0), float2(0.45, 1)) * SignBox(p, float2(-1e4, H * 0.12), float2(1e4, H * 0.88));
    }
    // far away the design shrinks below a few pixels: blend to its average coverage instead of aliasing
    float fpx = max(fwidth(p.x), fwidth(p.y));
    float far = saturate(fpx / (H * 0.06) - 0.6);
    const float inkAvg[4] = {0.22, 0.35, 0.25, 0.30}, accAvg[4] = {0.14, 0.0, 0.12, 0.0};
    ink = lerp(ink, inkAvg[type], far); acc = lerp(acc, accAvg[type], far);
    float3 alb = lerp(c0, c1, ink);
    alb = lerp(alb, c2, acc);
    // weathering: faint dust toward the bottom, sun-fade
    alb *= 0.9 + 0.1 * saturate(p.y / max(H, 0.1) + 0.3);
    s.albedo = alb;
    s.rough = 0.45; s.spec = 0.8;
}
#endif
