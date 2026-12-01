#include "common.hlsli"

struct VSIn { float3 p : POSITION; float3 n : NORMAL; float3 uva : TEXCOORD0; float4 col : COLOR; };
struct PSIn { float4 pos : SV_Position; float3 wp : WPOS; float3 n : NRM; float3 uva : UVA; float4 col : VCOL; };

PSIn VSMain(VSIn i) {
    PSIn o;
    float4 wp = mul(float4(i.p, 1), world);
    o.wp = wp.xyz;
    o.pos = mul(wp, viewProj);
    o.n = mul(float4(i.n, 0), world).xyz;
    o.uva = i.uva;
    o.col = i.col;
    return o;
}

float D_GGX(float NoH, float a) { float a2 = a * a; float d = NoH * NoH * (a2 - 1) + 1; return a2 / (PI * d * d); }
float V_SmithJoint(float NoV, float NoL, float a) {
    float a2 = a * a;
    float gv = NoL * sqrt(NoV * NoV * (1 - a2) + a2), gl = NoV * sqrt(NoL * NoL * (1 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-5);
}

float AALine(float x, float w) { // 1 inside |x| < w, antialiased
    float fw = max(fwidth(x), 1e-4);
    return 1 - smoothstep(w - fw, w + fw, abs(x));
}

float4 PSMain(PSIn i) : SV_Target {
    float3 V = normalize(eye.xyz - i.wp);
    float3 N = normalize(i.n);
    if (dot(N, V) < 0) N = -N;
    float3 albedo = color.rgb * pow(i.col.rgb, 2.2);
    float rough = params.x, metal = params.y;
    int mat = (int)(params.w + 0.5);
    float u = i.uva.x, v = i.uva.y, hw = i.uva.z;
    float specScale = 1;

    if (mat == 1) { // asphalt
        float n1 = VNoise(i.wp.xz * 9.0), n2 = VNoise(i.wp.xz * 0.12), n3 = VNoise(i.wp.xz * 1.7);
        float g = 0.075 + 0.018 * n1 + 0.025 * n2 + 0.01 * n3;
        // rubbered racing groove: darker band that wanders with the road (cheap approximation)
        float groove = exp(-pow((u - 1.2 * sin(v * 0.004)) / (hw * 0.35), 2));
        g *= 1 - 0.25 * groove;
        albedo = float3(g, g, g * 1.04);
        // white edge lines
        float edge = AALine(abs(u) - (hw - 0.30), 0.12);
        albedo = lerp(albedo, float3(0.70, 0.70, 0.68), edge);
        // start / finish line
        float sl = AALine(v - 0.5, 0.4) * step(abs(u), hw - 0.2);
        float chk = step(0.5, frac(floor(u / 0.4) * 0.5 + floor(v / 0.4) * 0.5));
        albedo = lerp(albedo, lerp(float3(0.05, 0.05, 0.05), float3(0.75, 0.75, 0.75), chk), sl);
        rough = lerp(0.88, 0.55, edge);
        // micro sparkle normal
        float2 d = float2(VNoise(i.wp.xz * 31.0) - 0.5, VNoise(i.wp.zx * 29.0) - 0.5);
        N = normalize(N + float3(d.x, 0, d.y) * 0.12);
    } else if (mat == 2) { // kerb: red / white blocks
        float s = frac(v / 3.0);
        float fw = fwidth(v / 3.0);
        float w = smoothstep(0.5 - fw, 0.5 + fw, s) - smoothstep(1 - fw, 1, s);
        albedo = lerp(float3(0.55, 0.035, 0.03), float3(0.78, 0.78, 0.76), w);
        rough = 0.55;
    } else if (mat == 3) { // grass
        float n1 = VNoise(i.wp.xz * 0.7), n2 = VNoise(i.wp.xz * 0.06), n3 = VNoise(i.wp.xz * 7.0);
        float3 g = float3(0.060, 0.105, 0.030) * (0.7 + 0.4 * n1 + 0.3 * n2) * (0.85 + 0.3 * n3);
        float stripe = sin(i.wp.x * 0.35 + i.wp.z * 0.05) > 0 ? 1.0 : 0.86;
        albedo = g * stripe * color.rgb;
        rough = 0.95; specScale = 0.3;
    } else if (mat == 4) { // emissive
        return float4(albedo * params.z, 1);
    }

    float3 L = sunDir.xyz;
    float NoL = saturate(dot(N, L)), NoV = saturate(dot(N, V)) + 1e-4;
    float3 H = normalize(L + V);
    float NoH = saturate(dot(N, H)), VoH = saturate(dot(V, H));
    float a = max(rough * rough, 0.002);
    float3 F0 = lerp(0.04.xxx, albedo, metal);
    float3 F = F0 + (1 - F0) * pow(1 - VoH, 5);
    float3 spec = D_GGX(NoH, a) * V_SmithJoint(NoV, NoL, a) * F * specScale;
    float3 diff = (1 - metal) * albedo / PI;
    float cabin = params2.x;
    float sunVis = cabin > 0.5 ? 0.18 : 1.0;
    float3 col = (diff + spec) * sunColor.rgb * NoL * sunVis * PI;
    // ambient: sky hemisphere + simple specular reflection of the sky
    float3 hemi = lerp(groundCol.rgb * 1.2, lerp(skyHorizon.rgb, skyZenith.rgb, 0.4) * 1.1, N.y * 0.5 + 0.5);
    float ao = cabin > 0.5 ? 0.45 : 1.0;
    col += (1 - metal) * albedo * hemi * 0.9 * ao;
    float3 R = reflect(-V, N);
    float3 envF = F0 + (max(1 - rough, F0) - F0) * pow(1 - NoV, 5);
    col += SkyColor(R, false) * envF * (1 - rough * 0.7) * ao * 0.8;

    // aerial perspective
    float dist = length(i.wp - eye.xyz);
    float fog = 1 - exp(-dist * misc.x);
    float3 fogCol = SkyColor(normalize(float3(-V.x, 0.02, -V.z)), false);
    col = lerp(col, fogCol, fog);
    return float4(col, 1);
}
