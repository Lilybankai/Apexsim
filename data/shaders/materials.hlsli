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

TexS SampleSet(Texture2D A, Texture2D Nm, Texture2D R, float2 uv) {
    TexS t;
    t.albedo = A.Sample(sWrap, uv).rgb;
    t.nxy = Nm.Sample(sWrap, uv).rg * 2 - 1;
    float3 r = R.Sample(sWrap, uv).rgb;
    t.rough = r.r; t.ao = r.g; t.height = r.b;
    return t;
}
TexS LerpS(TexS a, TexS b, float w) {
    TexS t;
    t.albedo = lerp(a.albedo, b.albedo, w); t.nxy = lerp(a.nxy, b.nxy, w);
    t.rough = lerp(a.rough, b.rough, w); t.ao = lerp(a.ao, b.ao, w); t.height = lerp(a.height, b.height, w);
    return t;
}
// Anti-tiling: blend the set with a rotated, rescaled copy of itself, weighted by large-scale noise,
// using the height map to make the transition look like material rather than a cross-fade.
TexS SampleSetAT(Texture2D A, Texture2D Nm, Texture2D R, float2 uv, float2 wxz) {
    TexS a = SampleSet(A, Nm, R, uv);
    float2 uv2 = float2(uv.x * 0.766 - uv.y * 0.643, uv.x * 0.643 + uv.y * 0.766) * 0.71 + 0.37;
    TexS b = SampleSet(A, Nm, R, uv2);
    float2 c = float2(0.766, 0.643); // rotate the second set's normals back
    b.nxy = float2(b.nxy.x * c.x + b.nxy.y * c.y, -b.nxy.x * c.y + b.nxy.y * c.x);
    float m = noiseTex.Sample(sWrap, wxz / 61.0).g;
    float w = saturate((m - 0.5 + (b.height - a.height) * 0.6) * 5 + 0.5);
    return LerpS(a, b, w);
}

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
//   surfRow   1 x rows: r surface age (0 fresh .. 1 old)
// matP: x = 1 / rows, y = row step (m), z = 1 when the map is bound.
Texture2D surfMap : register(t38);
Texture2D surfRow : register(t39);
static const float kLane = 3.6;            // longitudinal paving joints at u = k * kLane (surface_map.cpp)
static const float kPaintInset = 0.32, kPaintHalf = 0.075; // SurfaceMap::kPaint*
// Low preset (wind.w = 1): one scan sample (no anti-tiling, no close-range detail) plus the surface map, with the
// procedural noise terms replaced by their means (about 10 fewer texture samples on the biggest pixel load).
// The other presets take the full path (identical look).
void MatAsphalt(inout Surface s, float3 wp, float3 uva, float4 vcol) {
    float u = uva.x, v = uva.y, hw = uva.z;
    float2 uv = float2(u, v) / 2.0;
    const bool cheap = wind.w > 0.5;
    TexS t;
    [branch] if (cheap) t = SampleSet(asphaltA, asphaltN, asphaltR, uv);
    else t = SampleSetAT(asphaltA, asphaltN, asphaltR, uv, wp.xz);
    // close-range detail: the same scan at 4x frequency, faded out with distance (crisp aggregate near the car)
    float2 uvD = uv * 3.7 + 0.21;
    float dFade = cheap ? 0 : saturate(1.5 - length(wp - eyeMain.xyz) / 14.0);
    if (dFade > 0.01) {
        TexS d = SampleSet(asphaltA, asphaltN, asphaltR, uvD);
        float dl = dot(d.albedo, 0.333) / max(dot(t.albedo, 0.333), 1e-3);
        t.albedo *= lerp(1, clamp(dl, 0.6, 1.5), 0.5 * dFade);
        t.nxy = lerp(t.nxy, t.nxy + d.nxy * 0.8, dFade);
        t.rough = lerp(t.rough, d.rough, 0.4 * dFade);
    }
    // surface map (fallback without it: vertex rubber / dust, mid age)
    float rub = vcol.r, dust = vcol.g * 0.6, patchSd = 2, brake = 0, joint = 1, age = 0.5;
    if (matP.z > 0.5) {
        float2 suv = float2((u / 0.3 + 32.5) / 65.0, (v / matP.y + 0.5) * matP.x);
        float4 m = surfMap.Sample(sWrap, suv);
        age = surfRow.Sample(sWrap, float2(0.5, suv.y)).r;
        rub = saturate((m.r - 0.502) * 2); dust = saturate((0.502 - m.r) * 2);
        patchSd = (m.g * 255 - 128) / 64; brake = m.b; joint = m.a;
    }
    // procedural noise terms (Low: their means). HLSL ?: evaluates both sides, so these are real branches.
    float macro = 0.5, rubN = 0.5, marb = 0.5, paintN = 0.5;
    [branch] if (!cheap) {
        macro = noiseTex.Sample(sWrap, wp.xz / 140.0).r;
        rubN = noiseTex.Sample(sWrap, wp.xz / 9.0).b;
        marb = noiseTex.Sample(sWrap, wp.xz / 1.3).b;
        paintN = noiseTex.Sample(sWrap, float2(v / 3.0, u)).b;
    }
    float3 alb = t.albedo * 1.0 * (0.85 + 0.3 * macro);
    // aggregate contrast (the scan was flattened when it was brightened)
    float l0 = dot(t.albedo, float3(0.33, 0.34, 0.33));
    alb *= saturate(0.55 + l0 / 0.065 * 0.45);
    float rough = lerp(0.62, 0.95, t.rough);
    // surface age: old asphalt is bleached and open (lighter, greyer, rougher); fresh is dark and tight
    alb *= lerp(0.86, 1.10, age);
    alb = lerp(alb, dot(alb, 0.333), 0.25 * age);
    rough = lerp(rough * 0.92, min(1, rough * 1.05), age);
    // laid in strips: slightly different aggregate tone per paving lane
    float run = Hash(float2(floor(v / 160.0), floor(u / kLane + 10)));
    alb *= 0.95 + 0.10 * run;
    // repair patches (from the map): darker, smoother fresh asphalt with a sealed edge
    float inPatch = saturate(-patchSd / max(fwidth(patchSd), 1e-4) + 0.5);
    if (inPatch > 0.001) {
        float tone = 0.84;
        [branch] if (!cheap) tone = 0.78 + 0.12 * noiseTex.Sample(sWrap, wp.xz / 37.0).r;
        alb = lerp(alb, alb * tone, inPatch);
        rough = lerp(rough, rough * 0.88, inPatch);
    }
    float edgeSeal = AABand(patchSd, 0.025);
    // paving joints: transverse run ends (map distance field) + longitudinal lane joints, sealed (dark, thin)
    float jT = AABand(joint, 0.012);
    float dl = u - kLane * round(u / kLane);
    float jL = AABand(dl, 0.010) * step(abs(u), hw - 0.5) * 0.6;
    float seal = max(edgeSeal, max(jT, jL));
    alb = lerp(alb, float3(0.028, 0.028, 0.03), seal * 0.75);
    rough = lerp(rough, 0.55, seal);
    // sealed cracks (tar snakes): more of them on the old surface
    [branch] if (!cheap) {
        float cr = noiseTex.Sample(sWrap, wp.xz / 19.0).a;
        float crMask = saturate(noiseTex.Sample(sWrap, wp.xz / 230.0).g * 3 - 1.4 + 0.8 * (age - 0.5));
        float crack = AAStep(0.955, cr) * step(abs(u), hw - 0.6) * crMask * (1 - inPatch);
        alb = lerp(alb, float3(0.02, 0.02, 0.021), crack * 0.8);
        rough = lerp(rough, 0.6, crack);
    }
    // racing line rubber: darker, smoother (two tyre tracks); dust / marbles off line, lighter edges
    rub *= 0.75 + 0.25 * rubN;
    alb *= 1 - 0.38 * rub;
    rough = lerp(rough, rough * 0.78, rub);
    alb = lerp(alb, alb * float3(1.25, 1.18, 1.08) * (0.92 + 0.16 * marb), dust * 0.6);
    rough = lerp(rough, min(1, rough * 1.08), dust);
    // braking zones: dark tyre marks streaked along the direction of travel
    if (brake > 0.02) {
        float st = 0.5;
        [branch] if (!cheap) st = noiseTex.Sample(sWrap, float2(u * 0.9, v / 37.0)).g * 0.7 + noiseTex.Sample(sWrap, float2(u * 2.3 + 0.4, v / 11.0)).b * 0.3;
        float mark = brake * saturate((st - 0.42) * 3.5);
        alb *= 1 - 0.45 * mark;
        rough = lerp(rough, rough * 0.8, mark);
    }
    // white edge lines (worn paint)
    float edgeL = AABand(abs(u) - (hw - kPaintInset), kPaintHalf) * saturate(0.55 + paintN);
    // start / finish line + grid boxes
    float sl = AABand(v - 0.5, 0.35) * step(abs(u), hw - 0.2);
    float3 paint = float3(0.62, 0.62, 0.60) * (0.85 + 0.3 * t.albedo.g * 4);
    alb = lerp(alb, paint, max(edgeL, sl));
    rough = lerp(rough, 0.55, max(edgeL, sl));
    s.albedo = alb;
    s.rough = rough;
    s.ao = lerp(1, t.ao, 0.8) * vcol.a;
    s.N = PerturbNormal(s.N, wp, uv, t.nxy, lerp(1.0, 0.45, max(edgeL, max(sl, rub * 0.5))) * (0.8 + 0.4 * age));
}

// ---------------- kerb: painted concrete, red/white blocks along v
void MatKerb(inout Surface s, float3 wp, float3 uva, float4 vcol) {
    float2 uv = float2(uva.x, uva.y) / 1.8;
    TexS t = SampleSet(concreteA, concreteN, concreteR, uv);
    float blk = frac(uva.y / 2.0);
    float fw = fwidth(uva.y / 2.0);
    float w = smoothstep(0.5 - fw, 0.5 + fw, blk) - smoothstep(1 - fw, 1, blk);
    float wear = noiseTex.Sample(sWrap, wp.xz / 4.0).b;
    float3 red = float3(0.42, 0.03, 0.025), white = float3(0.62, 0.62, 0.60);
    float3 paint = lerp(red, white, w);
    float3 alb = lerp(paint, t.albedo * 0.5, saturate((wear - 0.62) * 3)) ;
    alb *= 1 - 0.3 * saturate(vcol.r);  // rubber on the kerb where cars ride it
    s.albedo = alb * (0.85 + 0.3 * t.albedo.g);
    s.rough = lerp(0.5, 0.8, t.rough);
    s.ao = t.ao * vcol.a;
    s.N = PerturbNormal(s.N, wp, uv, t.nxy, 0.6);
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
    s.albedo = alb;
    s.rough = lerp(0.75, 1.0, g.rough);
    s.spec = 0.5;
    s.ao = lerp(1, g.ao, 0.7) * vcol.a;
    s.N = PerturbNormal(s.N, wp, uvG, g.nxy, 0.9);
}

void MatDirt(inout Surface s, float3 wp, float4 vcol) {
    float2 uv = wp.xz / 1.5;
    TexS d = SampleSetAT(dirtA, dirtN, dirtR, uv, wp.xz);
    float3 da = d.albedo;
    da = lerp(dot(da, float3(0.3, 0.5, 0.2)).xxx, da, 0.6) * float3(1.0, 0.95, 0.9);   // dusty, less saturated red-brown
    s.albedo = da * (0.75 + 0.3 * noiseTex.Sample(sWrap, wp.xz / 50).g);
    s.rough = lerp(0.8, 1.0, d.rough); s.spec = 0.6; s.ao = d.ao * vcol.a;
    s.N = PerturbNormal(s.N, wp, uv, d.nxy, 1.0);
}
void MatGravel(inout Surface s, float3 wp, float4 vcol) {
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
