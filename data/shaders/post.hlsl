// Post: bloom chain (13-tap down with Karis average, tent up) + AgX tonemap, gentle grade, vignette, dither.
#include "common.hlsli"

struct FSOut { float4 pos : SV_Position; float2 ndc : NDC; float2 uv : UV; };

FSOut VSFull(uint id : SV_VertexID) {
    FSOut o;
    float2 p = float2((id << 1) & 2, id & 2);
    o.ndc = p * float2(2, -2) + float2(-1, 1);
    o.pos = float4(o.ndc, 0, 1);
    o.uv = p;
    return o;
}

Texture2D srcTex : register(t0);
Texture2D bloomTex : register(t1);
Texture2DMS<float> depthMS : register(t2);   // main view depth (reversed Z, 0 = sky), sample 0
Texture2D shaftTex : register(t3);           // radially blurred sun shafts (quarter res)

// post effects (renderer.cpp CbFx)
cbuffer Fx : register(b4) {
    row_major float4x4 prevVP[3];   // per main view: view-projection with the eye moved back by its travel over the shutter
    row_major float4x4 worldToCar;
    float4 rect[3];                 // main view viewport in HDR pixels (x, y, w, h)
    float4 sunNdc[3];               // sun position in NDC (xy), visibility (z), motion blur weight (w)
    float4 fx;                      // x motion blur taps (0 = off), y strength, z sun shaft strength, w film grain
    float4 fx2;                     // x view count, y/z HDR target size, w reversed-Z depth of the 2.2 m "near" limit
};

int ViewOf(float2 px) {
    int n = (int)(fx2.x + 0.5);
    for (int v = 0; v < n; v++) if (px.x < rect[v].x + rect[v].z) return v;
    return max(n - 1, 0);
}
float2 NdcOf(float2 px, int v) {
    float2 t = (px - rect[v].xy) / rect[v].zw;
    return float2(t.x * 2 - 1, 1 - t.y * 2);
}
float2 PxOf(float2 ndc, int v) { return rect[v].xy + float2(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5) * rect[v].zw; }

// ---- sun shafts: quarter-res mask of the sky near the sun (depth = far), then a radial blur toward the sun ----
float4 PSShaftMask(FSOut i) : SV_Target {
    float2 px = i.uv * fx2.yz;                        // HDR pixel (the frame covers [0, res scale])
    int v = ViewOf(px);
    float sky = 0; float3 c = 0;
    [unroll] for (int k = 0; k < 4; k++) {           // 2x2 depth taps over the 4x4 footprint
        float2 o = float2(k & 1, k >> 1) * 2 - 0.5;
        int2 p = int2(px + o);
        if (depthMS.Load(p, 0) <= 0) sky += 0.25;
    }
    if (sky <= 0) return 0;
    c = srcTex.SampleLevel(sClamp, i.uv, 0).rgb;
    float2 ndc = NdcOf(px, v);
    float4 h = mul(float4(ndc, 0.5, 1), views[v].invViewProj);
    float3 dir = normalize(h.xyz / h.w - views[v].eye.xyz);
    float w = exp((dot(dir, sunDir.xyz) - 1) * 22);   // ~17 deg around the sun
    float lum = dot(c, float3(0.2126, 0.7152, 0.0722));
    float cap = dot(sunColor.rgb, 0.333) * 0.6;       // the sun disk is ~1000x the sky: cap it
    c *= min(1, cap / max(lum, 1e-4));
    return float4(c * w * sky, 1);
}
float4 PSShaftBlur(FSOut i) : SV_Target {
    float2 px = i.uv * fx2.yz;
    int v = ViewOf(px);
    float vis = sunNdc[v].z;
    if (vis <= 0) return 0;
    float2 sunUV = PxOf(sunNdc[v].xy, v) / fx2.yz;
    float2 lo = rect[v].xy / fx2.yz, hi = (rect[v].xy + rect[v].zw) / fx2.yz - postA.xy;
    const int N = 16;   // jittered per pixel: the bilinear mask + the tonemap's bloom hide the banding
    float2 step = (sunUV - i.uv) * (0.9 / N);
    float jit = IGN(i.pos.xy);
    float3 acc = 0; float wt = 1, ws = 0;
    float2 uv = i.uv + step * jit;
    [loop] for (int k = 0; k < N; k++) {
        acc += srcTex.SampleLevel(sClamp, clamp(uv, lo, hi), 0).rgb * wt;
        ws += wt; wt *= 0.93; uv += step;
    }
    return float4(acc / ws * vis, 1);
}

float3 Down13(float2 uv, float2 ts, bool karis) {
    float3 a = srcTex.SampleLevel(sClamp, uv + ts * float2(-2, -2), 0).rgb, b = srcTex.SampleLevel(sClamp, uv + ts * float2(0, -2), 0).rgb;
    float3 c = srcTex.SampleLevel(sClamp, uv + ts * float2(2, -2), 0).rgb, d = srcTex.SampleLevel(sClamp, uv + ts * float2(-2, 0), 0).rgb;
    float3 e = srcTex.SampleLevel(sClamp, uv, 0).rgb, f = srcTex.SampleLevel(sClamp, uv + ts * float2(2, 0), 0).rgb;
    float3 g = srcTex.SampleLevel(sClamp, uv + ts * float2(-2, 2), 0).rgb, h = srcTex.SampleLevel(sClamp, uv + ts * float2(0, 2), 0).rgb;
    float3 i = srcTex.SampleLevel(sClamp, uv + ts * float2(2, 2), 0).rgb;
    float3 j = srcTex.SampleLevel(sClamp, uv + ts * float2(-1, -1), 0).rgb, k = srcTex.SampleLevel(sClamp, uv + ts * float2(1, -1), 0).rgb;
    float3 l = srcTex.SampleLevel(sClamp, uv + ts * float2(-1, 1), 0).rgb, m = srcTex.SampleLevel(sClamp, uv + ts * float2(1, 1), 0).rgb;
    if (karis) {   // firefly-safe first downsample
        float3 g0 = (j + k + l + m) * 0.25, g1 = (a + b + d + e) * 0.25, g2 = (b + c + e + f) * 0.25, g3 = (d + e + g + h) * 0.25, g4 = (e + f + h + i) * 0.25;
        float w0 = 1 / (1 + dot(g0, 0.333)), w1 = 1 / (1 + dot(g1, 0.333)), w2 = 1 / (1 + dot(g2, 0.333)), w3 = 1 / (1 + dot(g3, 0.333)), w4 = 1 / (1 + dot(g4, 0.333));
        return (g0 * w0 * 0.5 + (g1 * w1 + g2 * w2 + g3 * w3 + g4 * w4) * 0.125) / (w0 * 0.5 + (w1 + w2 + w3 + w4) * 0.125);
    }
    return e * 0.125 + (a + c + g + i) * 0.03125 + (b + d + f + h) * 0.0625 + (j + k + l + m) * 0.125;
}

float4 PSDownFirst(FSOut i) : SV_Target { return float4(min(Down13(i.uv * postA.zw, postA.xy, true), 30000.0), 1); }
float4 PSDown(FSOut i) : SV_Target { return float4(Down13(i.uv, postA.xy, false), 1); }
float4 PSUp(FSOut i) : SV_Target {
    float2 t = postA.xy;
    float3 s = srcTex.SampleLevel(sClamp, i.uv, 0).rgb * 4;
    s += (srcTex.SampleLevel(sClamp, i.uv + float2(-t.x, 0), 0).rgb + srcTex.SampleLevel(sClamp, i.uv + float2(t.x, 0), 0).rgb
        + srcTex.SampleLevel(sClamp, i.uv + float2(0, -t.y), 0).rgb + srcTex.SampleLevel(sClamp, i.uv + float2(0, t.y), 0).rgb) * 2;
    s += srcTex.SampleLevel(sClamp, i.uv + t, 0).rgb + srcTex.SampleLevel(sClamp, i.uv - t, 0).rgb
       + srcTex.SampleLevel(sClamp, i.uv + float2(t.x, -t.y), 0).rgb + srcTex.SampleLevel(sClamp, i.uv + float2(-t.x, t.y), 0).rgb;
    return float4(s / 16 * postB.x, 1);
}

// AgX (Troy Sobotka), polynomial fit by Benjamin Wrensch
float3 AgxContrast(float3 x) {
    float3 x2 = x * x, x4 = x2 * x2;
    return 15.5 * x4 * x2 - 40.14 * x4 * x + 31.96 * x4 - 6.868 * x2 * x + 0.4298 * x2 + 0.1191 * x - 0.00232;
}
float3 Agx(float3 v) {
    const float3x3 m = float3x3(0.842479062253094, 0.0423282422610123, 0.0423756549057051,
                                0.0784335999999992, 0.878468636469772, 0.0784336,
                                0.0792237451477643, 0.0791661274605434, 0.879142973793104);
    const float minEv = -12.47393, maxEv = 4.026069;
    v = mul(v, m);
    v = clamp(log2(max(v, 1e-10)), minEv, maxEv);
    v = (v - minEv) / (maxEv - minEv);
    return AgxContrast(v);
}
float3 AgxEotf(float3 v) {
    const float3x3 mi = float3x3(1.19687900512017, -0.0528968517574562, -0.0529716355144438,
                                 -0.0980208811401368, 1.15190312990417, -0.0980434501171241,
                                 -0.0990297440797205, -0.0989611768448433, 1.15107367264116);
    v = mul(v, mi);
    return pow(saturate(v), 2.2);
}

// Translational motion blur (speed): the world pixel's screen motion while the eye travels over the shutter time
// (rotation excluded), sampled along that vector. The car (inside its box in car space) stays sharp, and taps
// that land on near geometry (< 2.2 m: cockpit, pillars) are skipped so the cabin never smears into the view.
float3 MotionBlur(float2 uvH, float3 c, float2 svpos) {
    float2 px = uvH * fx2.yz;
    int v = ViewOf(px);
    float z = depthMS.Load(int2(px), 0);
    if (z <= 0 || z > fx2.w) return c;                 // sky (no parallax) / near cockpit
    float2 ndc = NdcOf(px, v);
    float4 h = mul(float4(ndc, z, 1), views[v].invViewProj);
    float3 wp = h.xyz / h.w;
    float3 lc = mul(float4(wp, 1), worldToCar).xyz;
    if (abs(lc.x) < 1.15 && lc.y < 1.0 && abs(lc.z) < 2.6) return c;   // the car itself (bonnet, mirrors)
    float4 pc = mul(float4(wp, 1), prevVP[v]);
    if (pc.w <= 1e-4) return c;
    float2 d = (px - PxOf(pc.xy / pc.w, v)) * fx.y * sunNdc[v].w;
    float len = length(d);
    float maxL = rect[v].w * 0.03;                     // cap: 3 % of the screen height
    if (len > maxL) { d *= maxL / len; len = maxL; }
    if (len < 0.75) return c;
    int n = (int)fx.x;
    float jit = IGN(svpos) - 0.5;
    float2 lo = rect[v].xy + 0.5, hi = rect[v].xy + rect[v].zw - 0.5;
    float3 acc = c; float ws = 1;
    [loop] for (int k = 0; k < n; k++) {
        float t = ((k + 0.5 + jit) / n - 0.5);
        float2 sp = clamp(px + d * t, lo, hi);
        float zs = depthMS.Load(int2(sp), 0);
        if (zs > fx2.w) continue;                      // cockpit: no bleeding
        acc += srcTex.SampleLevel(sClamp, sp / fx2.yz, 0).rgb; ws += 1;
    }
    return acc / ws;
}

float4 Tone(FSOut i, uniform bool fxOn) {
    float2 uvH = i.uv * postA.zw;
    float3 c = srcTex.SampleLevel(sClamp, uvH, 0).rgb;
    if (fxOn) {
        [branch] if (fx.x > 0.5 && sunNdc[ViewOf(uvH * fx2.yz)].w > 0) c = MotionBlur(uvH, c, i.pos.xy);
        if (fx.z > 0) c += shaftTex.SampleLevel(sClamp, uvH, 0).rgb * fx.z;
    }
    if (postB.w > 0.5) c = lerp(c, bloomTex.SampleLevel(sClamp, i.uv, 0).rgb, grade.w);
    c *= misc.x * 0.56 * wbal.rgb;
    float3 v = Agx(c);
    // gentle look: a touch of contrast and saturation back (AgX is flat by design)
    float luma = dot(v, float3(0.2126, 0.7152, 0.0722));
    // filmic S around mid grey (AgX base is very flat), then a little saturation back
    v = saturate(v);
    v = lerp(v, v * v * (3 - 2 * v), 0.35 * grade.y);
    v = pow(v, 1.06);
    luma = dot(v, float3(0.2126, 0.7152, 0.0722));
    v = luma + (v - luma) * (1.18 * grade.x);
    float3 lin = AgxEotf(v);
    // vignette per physical screen (triple: three lenses, not one)
    float aspect = postB.y / postB.z;
    float2 q = i.uv;
    if (aspect > 4.0) q.x = frac(q.x * 3);
    float2 d = (q - 0.5) * float2(1.6, 1.0);
    lin *= 1 - grade.z * saturate(dot(d, d) * 0.9);
    // dither in gamma space against banding in the sky
    float n = IGN(i.pos.xy + postB.x * 5.588) - 0.5;
    float3 g = pow(saturate(lin), 1 / 2.2) + n / 255.0;
    if (fxOn && fx.w > 0) {   // film grain: fine, per frame, strongest in the mid-tones (none in the blacks / highlights)
        float gl = dot(g, float3(0.2126, 0.7152, 0.0722));
        float gn = Hash(i.pos.xy * 0.731 + frac(postB.x * 0.6180339) * 117.0) + Hash(i.pos.yx * 1.37 + frac(postB.x * 0.381966) * 71.0) - 1;
        g += gn * fx.w * saturate(gl * 4) * saturate((1 - gl) * 3);
    }
    return float4(pow(saturate(g), 2.2), 1);
}
// two variants: without the effects (Low) the tone pass stays the lean original shader
float4 PSTone(FSOut i) : SV_Target { return Tone(i, false); }
float4 PSToneFx(FSOut i) : SV_Target { return Tone(i, true); }
