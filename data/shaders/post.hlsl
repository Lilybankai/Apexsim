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

float4 PSTone(FSOut i) : SV_Target {
    float3 c = srcTex.SampleLevel(sClamp, i.uv * postA.zw, 0).rgb;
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
    return float4(pow(saturate(g), 2.2), 1);
}
