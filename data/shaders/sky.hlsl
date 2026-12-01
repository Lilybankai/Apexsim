// Physically based sky: single-scattering Rayleigh + Mie + ozone into a lat-long LUT (cheap, resolution
// independent), irradiance from the LUT, and the per-pixel sky with sun disk and a lit cloud layer.
#include "lighting.hlsli"

struct FSOut { float4 pos : SV_Position; float2 ndc : NDC; float2 uv : UV; };

static const float Re = 6360e3, Ra = 6460e3;
static const float3 bR = float3(5.802e-6, 13.558e-6, 33.1e-6);
static const float3 bO = float3(0.650e-6, 1.881e-6, 0.085e-6);
static const float bMs = 3.996e-6, bMe = 4.40e-6;

float2 RaySphere(float r0, float mu, float R) {   // distances along the ray to a sphere of radius R (origin centre)
    float b = r0 * mu, c = r0 * r0 - R * R;
    float d = b * b - c;
    if (d < 0) return float2(-1, -1);
    float s = sqrt(d);
    return float2(-b - s, -b + s);
}
float HazeMul() { return max(0.2, fog.x / 1.2e-5); }

float3 Extinction(float h, out float dR, out float dM) {
    dR = exp(-h / 8000.0);
    dM = exp(-h / 1200.0) * HazeMul();
    float dO = max(0, 1 - abs(h - 25000.0) / 15000.0);
    return bR * dR + bMe * dM + bO * dO;
}
float3 SunT(float r, float muS) {
    float2 g = RaySphere(r, muS, Re);
    if (g.x > 0) return 0;
    float tTop = RaySphere(r, muS, Ra).y;
    float3 od = 0;
    const int N = 8;
    for (int i = 0; i < N; i++) {
        float t = (i + 0.5) / N * tTop;
        float rr = sqrt(r * r + t * t + 2 * r * t * muS);
        float dR, dM; od += Extinction(rr - Re, dR, dM) * (tTop / N);
    }
    return exp(-od);
}

float4 PSSkyLut(FSOut i) : SV_Target {
    float3 dir = SkyDir(i.uv);
    float r0 = Re + max(groundAlbedo.w, 1.0);
    float mu = dir.y;
    float2 top = RaySphere(r0, mu, Ra);
    float2 gnd = RaySphere(r0, mu, Re);
    bool hitG = gnd.x > 0;
    float tMax = hitG ? gnd.x : top.y;
    tMax = min(tMax, 400e3);
    float3 L = 0, T = 1;
    float cosT = dot(dir, sunDir.xyz);
    float pR = 3.0 / (16 * PI) * (1 + cosT * cosT);
    const float g = 0.78;
    float pM = 3.0 / (8 * PI) * ((1 - g * g) * (1 + cosT * cosT)) / ((2 + g * g) * pow(1 + g * g - 2 * g * cosT, 1.5));
    const int N = 32;
    float tPrev = 0;
    for (int k = 0; k < N; k++) {
        float t = tMax * pow((k + 0.5) / N, 1.6);
        float tNext = tMax * pow((k + 1.0) / N, 1.6);
        float ds = tNext - tPrev; tPrev = tNext;
        float3 p = float3(0, r0, 0) + dir * t;
        float r = length(p);
        float dR, dM;
        float3 ext = Extinction(r - Re, dR, dM);
        float muS = dot(p / r, sunDir.xyz);
        float3 Ts = SunT(r, muS);
        float3 scat = bR * dR * pR * 1.12 + bMs * dM * pM;   // 1.12: rough multiple-scattering lift
        float3 Tstep = exp(-ext * ds);
        L += T * scat * Ts * (1 - Tstep) / max(ext, 1e-12);
        T *= Tstep;
    }
    L *= sunDir.w;
    if (hitG) {   // ground below the horizon: lit diffuse ground seen through the atmosphere
        float3 Eg = sunColor.rgb * max(sunDir.y, 0) + sunColor.rgb * 0.22;
        L += T * groundAlbedo.rgb / PI * Eg;
    }
    return float4(L, 1);
}

float4 PSIrradiance(FSOut i) : SV_Target {
    float3 n = SkyDir(i.uv);
    float3 E = 0;
    const int N = 128;
    for (int k = 0; k < N; k++) {
        float z = 1 - (k + 0.5) * 2.0 / N;
        float rr = sqrt(1 - z * z), ph = k * 2.39996323;
        float3 w = float3(rr * cos(ph), z, rr * sin(ph));
        float c = dot(n, w);
        if (c > 0) E += skyLut.SampleLevel(sSky, SkyUV(w), 3).rgb * c;
    }
    return float4(E * (4 * PI / N), 1);
}

// ---- per-pixel sky (main views and mirrors) ----
struct SkyOut {
    float4 pos : SV_Position;
    float2 ndc : NDC;
    nointerpolation uint view : VIEWIDX;
#if MULTIVIEW
    uint vpi : SV_ViewportArrayIndex;
#endif
};

SkyOut VSSky(uint id : SV_VertexID, uint iid : SV_InstanceID) {
    SkyOut o;
    float2 p = float2((id << 1) & 2, id & 2);
    o.ndc = p * float2(2, -2) + float2(-1, 1);
    o.pos = float4(o.ndc, 0, 1);
    uint cnt = max(drawInfo.y, 1u);
    uint vi = (drawInfo.x >> ((iid % cnt) * 4)) & 15;
    o.view = vi;
#if MULTIVIEW
    o.vpi = vi;
#endif
    return o;
}

float4 PSSky(SkyOut i) : SV_Target {
    ViewData vd = views[i.view];
    float4 h = mul(float4(i.ndc, 0.5, 1), vd.invViewProj);
    float3 dir = normalize(h.xyz / h.w - vd.eye.xyz);
    float3 col = SkyRadiance(dir, 0);
    float cosA = dot(dir, sunDir.xyz);
    // sun disk with limb darkening (clamped so R11G11B10 holds it; bloom turns it into glare)
    const float sunR = 0.00465;
    float ang = acos(clamp(cosA, -1, 1));
    if (ang < sunR * 1.05) {
        float x = saturate(ang / sunR);
        float limb = 0.35 + 0.65 * sqrt(saturate(1 - x * x));
        col += sunColor.rgb * 4200.0 * limb * saturate((sunR * 1.05 - ang) / (sunR * 0.1));
    }
    // cloud layer
    if (dir.y > 0.0) {
        float t = (kCloudH - vd.eye.y) / max(dir.y, 0.01);
        float2 p = vd.eye.xz + dir.xz * t;
        float dens = CloudDensity(p);
        if (dens > 0.001) {
            float2 toSun = sunDir.xz / max(sunDir.y, 0.15);
            float d1 = CloudDensity(p + toSun * 250), d2 = CloudDensity(p + toSun * 700);
            float light = exp(-(d1 * 1.6 + d2 * 1.0));
            float phase = 0.55 + 1.8 * pow(saturate(cosA), 10) + 0.3 * pow(saturate(cosA), 2);
            float3 amb = Irradiance(float3(0, 1, 0)) / PI;
            float3 cc = sunColor.rgb / PI * (light * phase * 0.9 + 0.12) + amb * (0.95 - 0.4 * dens);
            cc *= lerp(1.05, 0.7, dens * dens);   // thick cores read as darker bases from below
            float3 T = exp(-t * float3(5.8e-6, 13.5e-6, 33.1e-6) * 0.5);   // distant clouds fade into the sky
            cc = cc * T + col * (1 - T);
            float fade = smoothstep(0.0, 0.08, dir.y);
            col = lerp(col, cc, saturate(dens * 1.4) * fade);
        }
    }
    return float4(col, 1);
}
