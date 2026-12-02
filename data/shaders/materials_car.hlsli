#ifndef MATERIALS_CAR_HLSLI
#define MATERIALS_CAR_HLSLI
// Car / cockpit materials. uva.xy = mesh UVs (procedural builders: local metres), uva.z = vertex aux.
// Cockpit vertex conventions (src/render/cockpit.cpp): col.rgb = sRGB tint (all materials respect it),
// col.a = baked local AO, aux >= 0 = baked sky visibility through the glass, aux < 0 = emissive backlight strength.
#include "materials.hlsli"

Texture2D displayTex : register(t4);   // live dash / wheel screens atlas (1024x512, sRGB)
Texture2D mirrorTex : register(t5);    // 4 mirror views side by side (HDR): rear camera, left, right, interior
static const float kMirrorSlots = 4.0;

// cabin parts are only drawn in the main views: the main eye gives the view vector inside material code
float3 MainV(float3 wp) { return normalize(eyeMain.xyz - wp); }

// Interior draws get a flat ambient (x0.28) / specular (x0.25) occlusion in Shade(). Cockpit vertices carry a
// ray-traced sky visibility (aux): surfaces that really see the sky through the glass get the difference back.
void CabinBoost(inout Surface s, float3 wp, float aux) {
    if (params2.z < 0.5 || aux <= 0) return;
    float k = saturate(aux * 1.1);
    float kd = max(0, k - 0.28), ks = max(0, k - 0.25);
    if (kd + ks <= 0) return;
    float3 V = MainV(wp);
    float3 N = s.N;
    float NoV = saturate(dot(N, V)) + 1e-4;
    float3 add = (1 - s.metal) * s.albedo / PI * Irradiance(N) * s.ao * kd;
    float3 R = reflect(-V, N);
    float horizon = saturate(1 + 1.2 * dot(R, s.Ng)); horizon *= horizon;
    float3 F0 = lerp(0.04.xxx, s.albedo, s.metal);
    add += SkyRadiance(R, s.rough * 6.0) * EnvBRDFApprox(F0, s.rough, NoV) * s.spec * s.ao * ks * horizon;
    if (s.coat > 0) {
        float Fc = 0.04 + 0.96 * pow(1 - NoV, 5);
        add += SkyRadiance(R, 0.4) * Fc * s.coat * s.ao * ks * horizon;
    }
    s.emissive += add;
}

// ---------------- painted bodywork: clear coat over a solid base, faint orange peel
void MatPaint(inout Surface s, float3 wp, float3 uva) {
    s.coat = 1; s.rough = max(params.x, 0.18); s.spec = 0.8;
    float2 p = uva.xy * 55.0;
    float fw = max(fwidth(p.x), fwidth(p.y));
    float2 nxy = float2(VNoise(p) - 0.5, VNoise(p.yx + 7.3) - 0.5) * 0.05 * saturate(1.5 - fw);
    s.N = PerturbNormal(s.N, wp, uva.xy, nxy, 1);
    CabinBoost(s, wp, uva.z);
}
void MatPaint(inout Surface s) { s.coat = 1; s.rough = max(s.rough, 0.25); }

// ---------------- carbon: 2x2 twill (3 mm tows, each tow a little cylinder -> moving highlight bands) under a
// clear lacquer (matP.x = coat amount); matP.y = 1: forged carbon (random chopped flakes)
void MatCarbon(inout Surface s, float3 wp, float3 uva) {
    float coat = matP.x > 0 ? matP.x : 0.6;
    float2 p = uva.xy / 0.003;
    float fw = max(fwidth(p.x), fwidth(p.y));
    float aa = saturate(1.6 - fw * 1.2);                     // fade the weave out when sub-pixel
    float3 tint = s.albedo;
    float shade; float2 nxy;
    if (matP.y > 0.5) {
        float2 q = uva.xy / 0.007;
        float w1 = VNoise(q + 3.1 * VNoise(q * 0.45 + 1.7));
        float w2 = VNoise(q * 1.9 + 5.2 + 2.0 * VNoise(q * 0.8));
        float flake = step(0.5, w1) * 0.6 + step(0.55, w2) * 0.4;
        shade = lerp(0.9, lerp(0.55, 1.45, flake), aa);
        nxy = (float2(w1, w2) - 0.5) * 0.5 * aa;
    } else {
        float2 c = floor(p);
        float warp = fmod(c.x + c.y, 4.0) < 2.0 ? 1.0 : 0.0;   // twill diagonal
        float2 f = frac(p);
        float across = warp > 0.5 ? f.x : f.y;                 // position across the tow
        float along = warp > 0.5 ? f.y : f.x;
        float crown = sin(across * 3.14159);
        float gap = smoothstep(0.0, 0.08, across) * smoothstep(1.0, 0.92, across) * smoothstep(0.0, 0.05, along) * smoothstep(1.0, 0.95, along);
        shade = lerp(0.9, (warp > 0.5 ? 1.12 : 0.78) * (0.6 + 0.4 * crown) * (0.55 + 0.45 * gap), aa);
        float tilt = (across - 0.5) * 1.1;
        nxy = (warp > 0.5 ? float2(tilt, 0) : float2(0, tilt)) * aa;
    }
    s.albedo = tint * 0.32 * shade;
    s.rough = lerp(0.5, params.x, aa);
    s.coat = coat;
    s.N = PerturbNormal(s.N, wp, uva.xy, nxy, 1);
    CabinBoost(s, wp, uva.z);
}

// ---------------- alcantara / flocked fabric: very rough, retro-reflective sheen. Tint = vertex colour,
// texture only modulates around its own mean (smallest mip).
void MatFabric(inout Surface s, float3 wp, float3 uva) {
    float2 uv = uva.xy / 0.22;
    TexS t = SampleSet(fabricA, fabricN, fabricR, uv);
    float3 mean = max(fabricA.SampleLevel(sWrap, uv, 12).rgb, 0.02);
    float lum = dot(t.albedo / mean, float3(0.3, 0.5, 0.2));
    s.albedo *= lerp(1, clamp(lum, 0.6, 1.5), 0.7);
    s.rough = 0.92; s.spec = 0.45; s.sheen = 0.9;
    s.N = PerturbNormal(s.N, wp, uv, t.nxy, 0.6);
    // ambient sheen (fibres lit at grazing angles; the dash nose / seat edges pick up a soft highlight)
    float3 V = MainV(wp);
    float NoV = saturate(dot(s.N, V));
    float vis = params2.z > 0.5 ? max(uva.z, 0.12) : 1.0;
    s.emissive += s.albedo * 0.9 * pow(1 - NoV, 3) * Irradiance(s.N) / PI * s.ao * vis;
    CabinBoost(s, wp, uva.z);
}

// ---------------- metal (anodised / bead-blasted / brushed along u). Tint = vertex colour.
void MatMetal(inout Surface s, float3 wp, float3 uva) {
    float n = noiseTex.Sample(sWrap, float2(uva.x * 0.3, uva.y * 18.0)).b;
    s.metal = 1;
    s.albedo = s.albedo * (0.88 + 0.2 * n);
    s.rough = clamp(params.x + (n - 0.5) * 0.12, 0.08, 1);
    CabinBoost(s, wp, uva.z);
}

void MatRubber(inout Surface s, float3 wp, float3 uva) {
    float2 p = uva.xy * 400;
    float n = VNoise(p) * 0.6 + noiseTex.Sample(sWrap, uva.xy * 3).b * 0.4;
    s.albedo *= 0.85 + 0.3 * n; s.rough = 0.82; s.spec = 0.55;
    float fw = max(fwidth(p.x), fwidth(p.y));
    float2 nxy = float2(VNoise(p + 3.7) - 0.5, VNoise(p.yx + 1.3) - 0.5) * 0.5 * saturate(1.5 - fw);
    s.N = PerturbNormal(s.N, wp, uva.xy, nxy, 1);
    CabinBoost(s, wp, uva.z);
}
void MatRubber(inout Surface s, float3 wp) { MatRubber(s, wp, float3(wp.xz, 0)); }

// ---------------- moulded plastic / satin paint: fine stipple (matP.x = strength), aux < 0 = backlit (emissive)
void MatPlastic(inout Surface s, float3 wp, float3 uva) {
    float2 p = uva.xy * 900;
    float fw = max(fwidth(p.x), fwidth(p.y));
    float k = (matP.x > 0 ? matP.x : 0.35) * saturate(1.5 - fw * 0.8);
    float2 nxy = float2(VNoise(p) - 0.5, VNoise(p.yx + 3) - 0.5) * k;
    s.N = PerturbNormal(s.N, wp, uva.xy, nxy, 1);
    if (uva.z < 0) { s.emissive += s.albedo * (-uva.z); s.albedo *= 0.3; }
    else CabinBoost(s, wp, uva.z);
}

// ---------------- glTF PBR (the real car model): base colour x factor (alpha), metal-roughness (G rough, B metal) x
// factors, tangent-free normal map, emissive. matP.x = texture bits (1 base, 2 normal, 4 metal-roughness, 8 emissive),
// matP.y = normal scale, matP.z = emissive from the base colour (backlit legends / buttons). aux = baked sky visibility.
Texture2D gltfBase : register(t41);
Texture2D gltfNormal : register(t42);
Texture2D gltfMR : register(t43);
Texture2D gltfEmis : register(t44);
void MatGltf(inout Surface s, float3 wp, float3 uva) {
    uint bits = (uint)(matP.x + 0.5);
    float2 uv = uva.xy;
    s.alpha = color.a;
    if (bits & 1) { float4 t = gltfBase.Sample(sWrap, uv); s.albedo *= t.rgb; s.alpha *= t.a; }
    if (bits & 4) { float3 mr = gltfMR.Sample(sWrap, uv).rgb; s.rough *= mr.g; s.metal *= mr.b; }
    s.rough = clamp(s.rough, 0.08, 1); s.metal = saturate(s.metal);
    if (bits & 2) { float2 nxy = gltfNormal.Sample(sWrap, uv).rg * 2 - 1; s.N = PerturbNormal(s.N, wp, uv, nxy, matP.y); }
    if (bits & 8) s.emissive += gltfEmis.Sample(sWrap, uv).rgb * params.z;
    else if (matP.z > 0) s.emissive += s.albedo * matP.z;
    CabinBoost(s, wp, uva.z);
}

// ---------------- indicator / shift LEDs: uva.z = LED index (0..23) in this draw, matP.x = lit bitmask,
// matP.y = 1: every lit LED flashes blue (limiter); vertex colour = the LED's own lit colour; params.z = brightness
void MatLed(inout Surface s, float3 uva, float4 vcol) {
    uint idx = (uint)(uva.z + 0.5);
    uint mask = (uint)(matP.x + 0.5);
    bool on = ((mask >> idx) & 1u) != 0;
    float3 lit = matP.y > 0.5 ? float3(0.12, 0.30, 1.0) : pow(abs(vcol.rgb), 2.2);
    s.albedo = 0.015; s.rough = 0.12; s.spec = 1; s.metal = 0; s.ao = 1;
    s.emissive = lit * params.z * (on ? 1.0 : 0.006);   // unlit: a faint tint of the coloured lens
}

// ---------------- screens: matP = uv rect (u0, v0, u1, v1) in the display atlas; emissive brightness = params.z
SamplerState sAniClamp : register(s5);
float3 DisplaySample(float2 uv) { return displayTex.SampleBias(sAniClamp, uv, -0.5).rgb; }   // mipped 2x atlas, slightly sharp
void MatScreen(inout Surface s, float3 wp, float3 uva) {
    float2 uv = lerp(matP.xy, matP.zw, saturate(uva.xy));
    float3 c = DisplaySample(uv);
    s.albedo = 0.004; s.rough = 0.06; s.spec = 1; s.metal = 0;   // glossy cover glass
    s.emissive = (c + 0.002) * params.z;                        // + LCD black-level glow
    CabinBoost(s, wp, uva.z);
}
void MatScreen(inout Surface s, float3 uva) { MatScreen(s, float3(0, 0, 0), float3(uva.xy, 0)); }

// ---------------- mirror glass: project the pixel with the mirror's own camera into its slot of the mirror atlas.
// Camera slots (matP.y = 1) are mapped by UV (mirrored), matP.z = horizontal crop (screen aspect / slot aspect),
// and shown like a real camera screen: tone-compressed, behind glossy cover glass.
void MatMirror(inout Surface s, float3 wp, float3 uva) {
    int k = (int)(matP.x + 0.5);
    bool cam = matP.y > 0.5;
    float2 ndc;
    if (cam) ndc = float2((1 - 2 * saturate(uva.x)) * (matP.z > 0 ? matP.z : 1), 1 - 2 * saturate(uva.y));
    else {
        float3 pp = wp;
        if (k == 3 && dot(mirrorPlane3.xyz, mirrorPlane3.xyz) > 0.5) {   // re-aimed plane: where the eye ray meets it
            float3 dir = wp - eyeMain.xyz;
            float dn = dot(dir, mirrorPlane3.xyz);
            if (abs(dn) > 1e-5) pp = eyeMain.xyz + dir * ((mirrorPlane3.w - dot(eyeMain.xyz, mirrorPlane3.xyz)) / dn);
        }
        float4 cp = mul(float4(pp, 1), mirrorVP[k]);
        float cv = k == 0 ? mirrorInfo.x : (k == 1 ? mirrorInfo.y : (k == 2 ? mirrorInfo.z : mirrorInfo.w));   // convex widening
        ndc = cp.xy / cp.w / max(cv, 1.0);
    }
    float2 uv = float2((k + ndc.x * 0.5 + 0.5) / kMirrorSlots, 0.5 - ndc.y * 0.5);
    float3 c = mirrorTex.SampleLevel(sClamp, uv, 0).rgb;
    float edge = saturate(min(1 - abs(ndc.x), 1 - abs(ndc.y)) * 25);
    if (cam) {
        float mid = dot(sunColor.rgb, float3(0.2126, 0.7152, 0.0722)) * 0.18 / PI + 1e-4;   // outdoor mid-grey radiance
        float3 sc = c / (c + mid * 2.5) * mid * 2.2;                                         // camera + LCD compression
        s.albedo = 0.004; s.spec = 1; s.rough = 0.06;
        s.emissive = (sc * max(params.z, 0.3) + mid * 0.004) * edge;
        CabinBoost(s, wp, 0.35);
    } else {
        s.albedo = 0; s.spec = 0; s.rough = 1;
        s.emissive = c * 0.82 * edge;
    }
}

// ---------------- windscreen / windows (blended, premultiplied): laminated glass absorption, Fresnel reflection
// (sky above, the dark dash below), ceramic frit band near the windscreen edges (aux = distance to the edge, m;
// side windows aux = 1), subtle dust/smear that lights up against the sun.
float4 GlassColor(Surface s, float3 wp, float3 V, float3 uva, float2 svpos) {
    float NoV = saturate(abs(dot(s.N, V)));
    float F = saturate((0.04 + 0.96 * pow(1 - NoV, 5)) * 1.6);   // two air/glass interfaces
    float3 R = reflect(-V, s.N);
    float3 L = sunDir.xyz;
    float3 sky = SkyRadiance(R, 1.5);
    // reflection of the cabin (dash top etc.): dark flock lit by sun and sky through the glass
    float3 dash = 0.035 / PI * (sunColor.rgb * saturate(L.y) * 0.55 + Irradiance(float3(0, 1, 0)) * 0.45);
    float dashW = saturate(-R.y * 3.0 + 0.35);
    float3 env = lerp(sky, dash, dashW);
    bool screen = uva.z < 0.9;
    float dust = noiseTex.Sample(sWrap, uva.xy * 0.9).b * 0.5 + noiseTex.Sample(sWrap, uva.xy * 0.13).r * 0.5;
    float smear = saturate(noiseTex.Sample(sWrap, float2(uva.x * 0.6, uva.y * 4.0)).a * 2 - 1.15);
    float haze = 0.008 + 0.022 * dust + 0.03 * smear;
    float sunScatter = pow(saturate(dot(-V, L)), 8) * 0.8 + 0.06;   // dust lights up looking toward the sun
    float3 hazeCol = (sunColor.rgb * sunScatter * 0.3 + Irradiance(s.N) / PI * 0.4) * haze;
    float absorb = screen ? 0.12 : 0.07;
    float3 rgb = env * F + hazeCol;
    float a = saturate(F + haze + absorb);
    if (screen) {
        // black ceramic frit: solid band, then a half-tone dot fade
        float d = uva.z;
        float2 g = frac(uva.xy / 0.0045) - 0.5;
        float dotR = saturate((0.05 - d) / 0.025) * 0.62;
        float dots = 1 - smoothstep(dotR - 0.06, dotR + 0.06, length(g));
        float frit = d < 0.025 ? 1 : (d < 0.05 ? dots : 0);
        float fw = fwidth(d);
        frit = lerp(frit, saturate((0.05 - d) / 0.025), saturate(fw * 400 - 0.5));   // average the dots when tiny
        float3 fritCol = env * (0.04 + 0.96 * pow(1 - NoV, 5)) + Irradiance(s.N) / PI * 0.01;
        rgb = lerp(rgb, fritCol, frit);
        a = lerp(a, 1, frit);
    }
    return float4(rgb, a);
}
#endif
