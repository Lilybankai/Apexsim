cbuffer Frame : register(b0) {
    float4 sunDir;      // xyz toward sun
    float4 sunColor;
    float4 skyZenith;
    float4 skyHorizon;
    float4 groundCol;
    float4 misc;        // x fog density, y -, z exposure, w time
};
cbuffer ViewCB : register(b1) {
    row_major float4x4 viewProj;
    row_major float4x4 invViewProj;
    float4 eye;
};
cbuffer Obj : register(b2) {
    row_major float4x4 world;
    float4 color;
    float4 params;      // x rough, y metal, z emissive, w material id
    float4 params2;     // x cabin (inside the car: occluded light)
};

static const float PI = 3.14159265;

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
float Fbm(float2 p) {
    float s = 0, a = 0.5;
    [unroll] for (int i = 0; i < 5; i++) { s += a * VNoise(p); p = p * 2.03 + 17.1; a *= 0.5; }
    return s;
}

float3 SkyColor(float3 dir, bool withSun) {
    float t = saturate(dir.y);
    float3 col = lerp(skyHorizon.rgb, skyZenith.rgb, pow(t, 0.45));
    // horizon haze band
    col = lerp(col, skyHorizon.rgb * 1.05, exp(-t * 18.0) * 0.6);
    if (dir.y < 0) col = lerp(skyHorizon.rgb * 0.9, groundCol.rgb * 1.4, saturate(-dir.y * 6));
    float cosA = dot(dir, sunDir.xyz);
    col += sunColor.rgb * (0.05 * pow(saturate(cosA), 10) + 0.18 * pow(saturate(cosA), 200));
    if (withSun) col += sunColor.rgb * 30 * smoothstep(0.99990, 0.99995, cosA);
    // clouds on a virtual plane
    if (withSun && dir.y > 0.015) { // clouds only in the sky pass (cheap reflections / fog)
        float2 uv = dir.xz / dir.y * 0.9 + float2(misc.w * 0.0015, misc.w * 0.0007);
        float c = Fbm(uv * 1.3);
        float cover = smoothstep(0.52, 0.78, c);
        float fade = smoothstep(0.015, 0.12, dir.y);
        float3 cloudLit = lerp(float3(0.75, 0.78, 0.84), float3(1.08, 1.04, 0.98), saturate(c * 1.4 - 0.4)) * (1.0 + 0.6 * pow(saturate(cosA), 6));
        col = lerp(col, cloudLit * 1.25, cover * fade * 0.9);
    }
    return col * 1.15;
}
