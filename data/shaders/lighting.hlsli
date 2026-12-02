#ifndef LIGHTING_HLSLI
#define LIGHTING_HLSLI
#include "common.hlsli"

Texture2DArray<float> csmTex : register(t0);
Texture2DArray<float> cpTex : register(t1);
Texture2D skyLut : register(t2);
Texture2D irrTex : register(t3);

struct Surface {
    float3 albedo; float alpha;
    float3 N;      // shading normal
    float3 Ng;     // geometric normal (shadow bias, horizon occlusion)
    float rough, metal, ao;
    float3 emissive;
    float spec;    // specular scale
    float transl;  // foliage translucency
    float coat;    // clear coat (paint)
    float sheen;   // fabric sheen
};

Surface DefaultSurface(float3 Ng) {
    Surface s;
    s.albedo = 0.5; s.alpha = 1; s.N = Ng; s.Ng = Ng; s.rough = 0.6; s.metal = 0; s.ao = 1;
    s.emissive = 0; s.spec = 1; s.transl = 0; s.coat = 0; s.sheen = 0;
    return s;
}

static const float2 kPoisson[16] = {
    float2(-0.94201624, -0.39906216), float2(0.94558609, -0.76890725), float2(-0.09418410, -0.92938870), float2(0.34495938, 0.29387760),
    float2(-0.91588581, 0.45771432), float2(-0.81544232, -0.87912464), float2(-0.38277543, 0.27676845), float2(0.97484398, 0.75648379),
    float2(0.44323325, -0.97511554), float2(0.53742981, -0.47373420), float2(-0.26496911, -0.41893023), float2(0.79197514, 0.19090188),
    float2(-0.24188840, 0.99706507), float2(-0.81409955, 0.91437590), float2(0.19984126, 0.78641367), float2(0.14383161, -0.14100790)};

// PCF with optional PCSS-style contact hardening (the sun is 0.53 deg wide: penumbra = 0.0093 x blocker distance).
// lod: 0 = full quality (near cascade, cockpit), 1 = cheap (outer cascades: half the taps, no blocker search)
float FilterShadow(Texture2DArray<float> tex, float2 uv, float z, float slice, float res, float texelWorld, float range, float rnd, int lod = 0) {
    float texel = 1.0 / res;
    float sn, cs; sincos(rnd * 6.2831853, sn, cs);
    float2x2 R = float2x2(cs, -sn, sn, cs);
    float radius = 1.0;
    if (shadowParams.z > 0.5 && lod == 0) {
        float sum = 0, cnt = 0;
        [unroll] for (int k = 0; k < 6; k++) {
            float2 o = mul(kPoisson[k * 2 + 1], R) * (6.0 * texel);
            float d = tex.SampleLevel(sPoint, float3(uv + o, slice), 0);
            if (d < z) { sum += d; cnt += 1; }
        }
        if (cnt == 0) return 1;
        float dz = (z - sum / cnt) * range;
        radius = clamp(0.5 * dz * 0.0093 / texelWorld, 0.75, 6.0);
    }
    int taps = (int)shadowParams.y;
    if (lod > 0) { taps = max(4, taps / 2); radius = 1.25; }
    float acc = 0;
    [loop] for (int i = 0; i < taps; i++) {
        float2 o = mul(kPoisson[i], R) * (radius * texel);
        acc += tex.SampleCmpLevelZero(sCmp, float3(uv + o, slice), z);
    }
    return acc / taps;
}

float SunShadow(float3 wp, float3 Ng, float rnd, bool cheap = false) {
    int n = (int)shadowParams.x;
    float NoL = dot(Ng, sunDir.xyz);
    [loop] for (int c = 0; c < n; c++) {
        float tw = cascadeInfo[c].x;
        float3 p = wp + Ng * (tw * 1.4) + sunDir.xyz * (tw * 0.6 * (1 - abs(NoL)));
        float4 sp = mul(float4(p, 1), shadowVP[c]);
        float2 uv = sp.xy * float2(0.5, -0.5) + 0.5;
        float edge = min(min(uv.x, uv.y), min(1 - uv.x, 1 - uv.y));
        if (edge > 0.004 && sp.z < 1) {
            if (c + 1 < n && edge < 0.05 && rnd > edge / 0.05) continue;   // dithered hand-over to the next cascade
            float s = FilterShadow(csmTex, uv, sp.z, c, shadowParams.w, tw, cascadeInfo[c].y, rnd, (c > 0 || cheap) ? 1 : 0);
            if (c == n - 1) s = lerp(1, s, saturate(edge / 0.1));            // fade out at the shadow distance
            return s;
        }
    }
    return 1;
}

float CockpitShadow(float3 wp, float3 Ng, float rnd) {
    if (cockpitInfo.x < 0.5) return 1;
    float tw = cockpitInfo.y;
    float3 p = wp + Ng * (tw * 1.5) + sunDir.xyz * (tw * 0.5);
    float4 sp = mul(float4(p, 1), cockpitVP);
    float2 uv = sp.xy * float2(0.5, -0.5) + 0.5;
    if (any(uv < 0.002) || any(uv > 0.998) || sp.z > 1) return 1;
    return FilterShadow(cpTex, uv, sp.z, 0, cockpitInfo.w, tw, cockpitInfo.z, rnd);
}

float3 SkyRadiance(float3 dir, float mip) { return skyLut.SampleLevel(sSky, SkyUV(dir), mip).rgb; }
float3 Irradiance(float3 n) { return irrTex.SampleLevel(sSky, SkyUV(n), 0).rgb; }

float D_GGX(float NoH, float a) { float a2 = a * a; float d = NoH * NoH * (a2 - 1) + 1; return a2 / (PI * d * d); }
float V_SmithJoint(float NoV, float NoL, float a) {
    float a2 = a * a;
    float gv = NoL * sqrt(NoV * NoV * (1 - a2) + a2), gl = NoV * sqrt(NoL * NoL * (1 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-5);
}
float3 EnvBRDFApprox(float3 F0, float rough, float NoV) {
    const float4 c0 = float4(-1, -0.0275, -0.572, 0.022), c1 = float4(1, 0.0425, 1.04, -0.04);
    float4 r = rough * c0 + c1;
    float a004 = min(r.x * r.x, exp2(-9.28 * NoV)) * r.x + r.y;
    float2 AB = float2(-1.04, 1.04) * a004 + r.zw;
    return F0 * AB.x + AB.y;
}

// Full lighting of a surface. car: part of the car (cockpit shadow). interior: inside the cabin (ambient occluded).
float3 Shade(Surface s, float3 wp, float3 V, float2 svpos, bool interior) {
    float rnd = IGN(svpos + frac(fog.w * 7.13) * 0.0);
    float3 L = sunDir.xyz;
    float3 N = s.N;
    float NoL = saturate(dot(N, L)), NoV = saturate(dot(N, V)) + 1e-4;
    float sh = 1;
    if (dot(s.Ng, L) > -0.2 || s.transl > 0) {
        // foliage / grass: cheap filter (leaf clutter hides penumbra detail) and no car shadow lookup
        bool veg = s.transl > 0;
        sh = SunShadow(wp, s.Ng, rnd, veg) * CloudShadow(wp);
        if (!veg) sh = min(sh, CockpitShadow(wp, s.Ng, rnd));
    }
    // micro-shadowing: AO also darkens the direct light in crevices a little
    float microSh = saturate(abs(NoL) + 2 * s.ao * s.ao - 1);
    float3 H = normalize(L + V);
    float NoH = saturate(dot(N, H)), VoH = saturate(dot(V, H));
    float a = max(s.rough * s.rough, 0.002);
    float3 F0 = lerp(0.04.xxx, s.albedo, s.metal);
    float3 F = F0 + (1 - F0) * pow(1 - VoH, 5);
    float3 specD = D_GGX(NoH, a) * V_SmithJoint(NoV, NoL, a) * F * s.spec;
    float3 diff = (1 - s.metal) * s.albedo / PI * (1 - F * s.spec);
    float3 direct = (diff + specD) * NoL;
    if (s.coat > 0) {
        float ac = 0.05 * 0.05;
        float Fc = 0.04 + 0.96 * pow(1 - VoH, 5);
        direct = direct * (1 - Fc * s.coat) + D_GGX(NoH, ac) * V_SmithJoint(NoV, NoL, ac) * Fc * s.coat * NoL;
    }
    if (s.sheen > 0) direct += s.albedo * s.sheen * pow(1 - NoV, 4) * NoL * 0.5;
    float3 col = direct * sunColor.rgb * sh * microSh;
    if (s.transl > 0) {   // light through leaves: forward-scattered, also on the shaded side
        float fwd = pow(saturate(dot(-V, L)), 4);
        col += s.albedo * s.transl * sunColor.rgb * sh * (0.08 + 0.5 * fwd) * saturate(1 - dot(N, L) * 0.5);
    }
    // ambient: sky + ground bounce irradiance (from the sky LUT), occluded
    // (the baked vertex AO already contains the cabin's own occlusion: the extra interior factor is mild)
    // interior adaptation: with a low sun the sky (and so all indirect light) is dim; the driver's eyes adapt
    // to the cabin somewhat, so its indirect light is lifted (up to 1.8x, plus a warm fill floor below) (1x at midday).
    // Polish: x1.2 more at every time of day (the real car model's cabin is darker than the procedural one) and up to
    // x1.6 for a low sun: golden hour (sun 7 deg) gets ~2.6x in all, midday 1.2x. The renderer's eye adaptation
    // (lift-only exposure from the metered view out of the car) adds the rest in the golden-hour shade.
    float lowSunA = 1 - saturate(sunDir.y / 0.6);
    float adapt = interior ? lerp(1.0, 1.8, lowSunA) * (1.2 + 0.5 * lowSunA) : 1.0;
    float occ = s.ao * (interior ? 0.40 * adapt : 1.0);
    float3 irr = Irradiance(N);
    col += (1 - s.metal) * s.albedo / PI * irr * occ;
    if (interior) {
        // cabin fill: sky through the glasshouse from above/front + light bounced into the cabin off the sunlit
        // bonnet, road and dash top (stronger for a low sun shining into the car). Keeps the interior readable
        // at golden hour while it stays well below the outside.
        float3 skyDown = Irradiance(float3(0, -1, 0));
        float3 fill = Irradiance(float3(0, 1, 0)) * 0.10 + skyDown * 0.55 + sunColor.rgb * (0.025 + 0.035 * saturate(1 - sunDir.y * 2));
        // low sun: a warm fill floor (eye adaptation to the dim cabin; zero at midday), relative to the sun constant
        float lowSun = 1 - saturate(sunDir.y / 0.6);
        fill += sunDir.w * 0.20 * lowSun * float3(1.0, 0.86, 0.72);
        // inter-reflected light reaches the occluded corners too: only partly scaled by the (sky) AO
        col += (1 - s.metal) * s.albedo / PI * fill * (0.45 + 0.55 * s.ao) * adapt;
    }
    // specular ambient: sky LUT mips by roughness, horizon + interior occlusion
    float3 R = reflect(-V, N);
    float horizon = saturate(1 + 1.2 * dot(R, s.Ng)); horizon *= horizon;
    float specOcc = saturate(pow(NoV + s.ao, exp2(-16 * a - 1)) - 1 + s.ao) * horizon * (interior ? 0.25 : 1.0);
    float3 env = SkyRadiance(R, s.rough * 6.0) * EnvBRDFApprox(F0, s.rough, NoV) * s.spec * specOcc;
    if (s.coat > 0) {
        float Fc = 0.04 + 0.96 * pow(1 - NoV, 5);
        float3 envC = SkyRadiance(R, 0.4);
        // the world around the horizon (trees, walls, hills) is much darker than the sky: a darker band in the
        // clear coat gives the bonnet its curvature shading instead of one bright reflected horizon
        float band = smoothstep(-0.06, 0.02, R.y) * (1 - smoothstep(0.08, 0.24, R.y));
        float3 world = Irradiance(float3(0, 1, 0)) * groundAlbedo.rgb * 0.9;
        envC = lerp(envC, envC * 0.15 + world, band * 0.85);
        env = env * (1 - Fc * s.coat) + envC * Fc * s.coat * horizon * (interior ? 0.25 : 1.0);
    }
    col += env + s.emissive;
    return col;
}

// Aerial perspective: Rayleigh + height-falloff haze extinction, in-scatter from the sky LUT near the horizon.
// transmittance T and in-scattered light ins (col' = col * T + ins); smooth over a triangle, so the lit
// vertex shader evaluates it per vertex
void FogTerms(float3 wp, float3 eye, out float3 T, out float3 ins) {
    float3 d = wp - eye;
    float dist = length(d);
    T = 1; ins = 0;
    if (dist < 1) return;
    float3 dir = d / dist;
    float hAvg = max(0, (wp.y + eye.y) * 0.5 + 40);
    float3 ext = float3(5.8e-6, 13.5e-6, 33.1e-6) * 0.93 + fog.x * exp(-hAvg / fog.z);
    T = exp(-ext * dist);
    ins = SkyRadiance(normalize(float3(dir.x, max(dir.y, 0.035), dir.z)), 1.5) * (1 - T);
}
float3 ApplyFog(float3 col, float3 wp, float3 eye) {
    float3 T, ins; FogTerms(wp, eye, T, ins);
    return col * T + ins;
}

// Distant foliage / impostors: sun (shadowed) + leaf translucency + sky ambient. No specular: a rough leaf
// mass 50 m+ away shows none, and this saves the GGX and environment lookups on the biggest pixel load.
float3 ShadeFoliageLite(Surface s, float3 wp, float3 V, float2 svpos) {
    float3 L = sunDir.xyz;
    float sh = SunShadow(wp, s.Ng, IGN(svpos), true) * CloudShadow(wp);
    float NoL = saturate(dot(s.N, L));
    float3 col = s.albedo / PI * NoL * sunColor.rgb * sh;
    float fwd = pow(saturate(dot(-V, L)), 4);
    col += s.albedo * s.transl * sunColor.rgb * sh * (0.08 + 0.5 * fwd) * saturate(1 - dot(s.N, L) * 0.5);
    col += s.albedo / PI * Irradiance(s.N) * s.ao;
    return col + s.emissive;
}
#endif
