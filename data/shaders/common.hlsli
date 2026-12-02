#ifndef COMMON_HLSLI
#define COMMON_HLSLI
// Shared constants (must match src/render/renderer.cpp CbFrame / ViewGpu / CbObj / CbPost).
#ifndef MULTIVIEW
#define MULTIVIEW 0
#endif
#define MAX_VIEWS 8

struct ViewData {
    row_major float4x4 viewProj;
    row_major float4x4 invViewProj;
    float4 eye;     // xyz eye (world)
    float4 right;   // camera right (world)
    float4 up;
    float4 info;    // x 1 = shadow view, y 1 = mirror view, z mirror index, w 1 = alpha-to-coverage active
};

cbuffer Frame : register(b0) {
    float4 sunDir;        // xyz toward the sun, w top-of-atmosphere illuminance
    float4 sunColor;      // rgb sun illuminance at the ground
    float4 fog;           // x haze extinction (1/m), y -, z haze scale height (m), w time (s)
    float4 misc;          // x exposure, y resolution scale, z cloud cover, w cloud shadows on
    row_major float4x4 shadowVP[4];
    float4 cascadeInfo[4]; // x texel size (m), y depth range (m)
    float4 shadowParams;  // x cascade count, y PCF taps, z PCSS on, w resolution
    row_major float4x4 cockpitVP;
    float4 cockpitInfo;   // x on, y texel size (m), z depth range (m), w resolution
    row_major float4x4 mirrorVP[4];   // slots: 0 rear camera, 1 left door, 2 right door, 3 interior
    float4 mirrorInfo;    // convex scale per slot (0 = slot off)
    float4 groundAlbedo;  // rgb average ground albedo, w camera altitude ASL (m)
    float4 wind;          // xy direction, z strength, w 1 = cheap road material (Low preset)
    float4 grade;         // x saturation, y contrast, z vignette, w bloom strength
    float4 wbal;          // rgb white balance
    float4 eyeMain;       // xyz main eye, w grass draw distance
    float4 mirrorPlane3;  // interior mirror: re-aimed glass plane (xyz normal, w = dot(n, p)); 0 = off
};
cbuffer ViewCB : register(b1) { ViewData views[MAX_VIEWS]; };
cbuffer Obj : register(b2) {
    row_major float4x4 world;
    float4 color;
    float4 params;        // x rough, y metal, z emissive, w material id
    float4 params2;       // x car (cabin) part, y mode (0 mesh, 1 instanced, 2 billboard), z interior, w alpha-tested
    uint4 drawInfo;       // x view list (4 bits each), y view count, z first instance, w draw flags
    float4 matP;          // material specific
};
cbuffer Post : register(b3) { float4 postA; float4 postB; };

SamplerState sWrap : register(s0);
SamplerState sClamp : register(s1);
SamplerComparisonState sCmp : register(s2);
SamplerState sPoint : register(s3);
SamplerState sSky : register(s4);   // wrap U, clamp V (lat-long)
SamplerState sRoad : register(s6);  // wrap, 16x anisotropic on Medium+ (road, kerb and verge surfaces)
Texture2D noiseTex : register(t8);   // tileable fbm: r low, g mid, b high, a ridged

static const float PI = 3.14159265;

#define MAT_PLAIN 0
#define MAT_ASPHALT 1
#define MAT_KERB 2
#define MAT_GRASS 3
#define MAT_EMISSIVE 4
#define MAT_PAINT 5
#define MAT_GLASS 6
#define MAT_CONCRETE 7
#define MAT_DIRT 8
#define MAT_GRAVEL 9
#define MAT_FOLIAGE 10
#define MAT_BARK 11
#define MAT_FENCE 12
#define MAT_CARBON 13
#define MAT_FABRIC 14
#define MAT_METAL 15
#define MAT_RUBBER 16
#define MAT_SCREEN 17
#define MAT_MIRROR 18
#define MAT_SIGN 19
#define MAT_TERRAIN 20
#define MAT_GRASSBLADE 21
#define MAT_IMPOSTOR 22
#define MAT_PLASTIC 23
#define MAT_GLTF 24
#define MAT_LED 25

float Hash(float2 p) {
    p = frac(p * float2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return frac(p.x * p.y);
}
float VNoise(float2 p) {
    float2 i = floor(p), f = frac(p);
    f = f * f * (3 - 2 * f);
    float a = Hash(i), b = Hash(i + float2(1, 0)), c = Hash(i + float2(0, 1)), d = Hash(i + float2(1, 1));
    return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
}
float IGN(float2 p) { return frac(52.9829189 * frac(dot(p, float2(0.06711056, 0.00583715)))); }

// lat-long sky LUT: u = azimuth, v = 0 zenith .. 0.5 horizon .. 1 nadir (sqrt mapping: detail near the horizon)
float2 SkyUV(float3 d) {
    float az = atan2(d.x, d.z);
    float el = asin(clamp(d.y, -1, 1));
    float v = 0.5 - 0.5 * sign(el) * sqrt(abs(el) / (PI * 0.5));
    return float2(az / (2 * PI) + 0.5, v);
}
float3 SkyDir(float2 uv) {
    float az = (uv.x - 0.5) * 2 * PI;
    float s = (0.5 - uv.y) * 2;
    float el = sign(s) * s * s * PI * 0.5;
    return float3(cos(el) * sin(az), sin(el), cos(el) * cos(az));
}

// cloud layer (2D, world xz at the cloud height): density 0..1
static const float kCloudH = 2300.0;
float CloudDensity(float2 p) {
    float2 w = wind.xy * fog.w * 7.0;
    float2 uv = (p + w) / 30000.0;
    float n = noiseTex.SampleLevel(sWrap, uv, 0).r * 0.78 + noiseTex.SampleLevel(sWrap, uv * 0.61 + 0.37, 0).g * 0.22;
    float cover = misc.z;
    float base = saturate((n - (1.0 - cover) * 0.85 - 0.08) * 2.0);
    // erode the edges with one finer octave (cumulus-like lumps with clear sky between, no speckle)
    float det = noiseTex.SampleLevel(sWrap, uv * 2.3 + 0.13, 0).g;
    float d = saturate(base * 1.25 - (1 - base) * det * 0.5);
    return d * d * (3 - 2 * d);
}
// The lit pixel shader sets gCloud from a per-vertex value (clouds are hundreds of metres across): saves
// three noise fetches per pixel. -1 = evaluate here.
static float gCloud = -1;
float CloudShadow(float3 wp) {
    if (gCloud >= 0) return gCloud;
    if (misc.w < 0.5) return 1;
    float h = kCloudH - wp.y;
    float2 p = wp.xz + sunDir.xz / max(sunDir.y, 0.12) * h;
    return 1 - 0.8 * CloudDensity(p);
}
#endif
