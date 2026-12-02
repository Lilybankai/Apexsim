#ifndef MATERIALS_VEG_HLSLI
#define MATERIALS_VEG_HLSLI
// Vegetation materials. instD (from the vertex shader): x tint, y variant, z grass fade, w sway.
//
// Trees are ONE draw per LOD: bark and leaves share MAT_FOLIAGE (or MAT_IMPOSTOR for the billboard LODs).
//  - bark vertices: uv.y >= 900 (u = around the stem in m, v = 1000 + metres along it); vcol rgb = bark tint, a = AO
//  - leaf cards:    uv = local + 4 * k, local in [-1,1]^2 across the card (+y = up), k.x = card seed,
//                   k.y = leaf cells per local unit (card half-size / 0.17 m) -> picks the atlas row (leaf scale).
//                   vcol rgb = leaf tint, a = AO; vertex normals are bent outward from the crown (soft lighting).
//    The card image comes from leafCardTex (t37): a 4x4 atlas of eucalyptus sprigs painted procedurally at
//    load by src/render/vegetation.cpp (row = leaf scale, column = variant). One fetch per pixel.
// Instance variant (0..1): canopy density and hue; > 0.94 = dead tree (bark only, leaves gone).
#include "materials.hlsli"

Texture2D leafCardTex : register(t37);

float CanopyDensity(float variant) { return variant > 0.94 ? 0 : lerp(0.8, 1.12, frac(variant * 7.31)); }

// card uv -> atlas uv
float2 LeafCardUV(float2 uv) {
    float2 k = round(uv * 0.25);
    float2 l = clamp(uv - 4 * k, -1, 1);
    float cpu = max(k.y, 1);
    float row = cpu <= 4.5 ? 0 : (cpu <= 9.5 ? 1 : (cpu <= 18.5 ? 2 : 3));
    float col = fmod(k.x, 4);
    const float pad = 14.0 / 512.0;
    float2 t = float2(l.x * 0.5 + 0.5, 0.5 - l.y * 0.5) * (1 - 2 * pad) + pad;
    return (float2(col, row) + t) * 0.25;
}

// coverage with mip compensation (box-filtered mips thin the leaves out) and per-tree density
float LeafAlpha(float a, float2 auv, float variant) {
    float lod = leafCardTex.CalculateLevelOfDetail(sWrap, auv);
    a = saturate(a * (1 + 0.22 * max(lod - 1, 0)));
    float d = CanopyDensity(variant);
    return saturate(a * d - (1 - d) * 0.25);
}

// shadow pass alpha (same image as the lit pass: one fetch)
float FoliageAlpha(float2 uv, float variant) {
    if (uv.y > 900) return 1;
    float2 auv = LeafCardUV(uv);
    return LeafAlpha(leafCardTex.Sample(sWrap, auv).a, auv, variant);
}

void MatBark(inout Surface s, float3 wp, float3 uva, float4 vcol, float4 instD) {
    float2 uv = uva.y > 900 ? uva.xy - float2(0, 1000) : uva.xy;
    TexS t = SampleSet(barkA, barkN, barkR, uv);
    // ghost-gum trunks: pale cream-grey with blotches of fresh bark (from the scan) + per-tree tint
    float3 alb = t.albedo * vcol.rgb * lerp(0.82, 1.08, saturate(instD.x - 0.5));
    if (instD.y > 0.94) alb = lerp(dot(alb, float3(0.3, 0.55, 0.15)).xxx, alb, 0.3) * 0.85;   // dead: grey, weathered
    alb *= 0.88 + 0.22 * noiseTex.Sample(sWrap, float2(uv.x * 0.35, uv.y * 0.06)).g;
    s.albedo = alb;
    s.rough = lerp(0.6, 0.95, t.rough);
    s.ao = t.ao * vcol.a;
    s.spec = 0.7;
    s.N = PerturbNormal(s.N, wp, uv, t.nxy, 1);
}

void VegLeaves(inout Surface s, float3 wp, float3 uva, float4 vcol, float4 instD) {
    float2 auv = LeafCardUV(uva.xy);
    float4 c = leafCardTex.Sample(sWrap, auv);
    float a = LeafAlpha(c.a, auv, instD.y);
    // skip the lighting where the sharpened alpha-to-coverage (lit.hlsl) would cover no sample anyway
    clip(a - max(0.2, 0.38 - 0.5 * fwidth(a)));
    // per-tree hue: blue-grey .. olive; tint (instD.x) = darker / lighter trees
    float hue = frac(instD.y * 3.71);
    float3 tone = lerp(float3(0.90, 1.0, 1.06), float3(1.06, 1.02, 0.84), hue);
    s.albedo = c.rgb * tone * vcol.rgb * instD.x * 0.8;
    s.alpha = a;
    s.rough = 0.5; s.spec = 0.5; s.transl = 0.4;
    s.ao = vcol.a;
}

void MatFoliage(inout Surface s, float3 wp, float3 uva, float4 vcol, float4 instD) {
    [branch] if (uva.y > 900) MatBark(s, wp, uva, vcol, instD);
    else VegLeaves(s, wp, uva, vcol, instD);
}

// billboard LODs: same encoding as MatFoliage (normals are already bent in billboard space)
void MatImpostor(inout Surface s, float3 wp, float3 uva, float4 vcol, float4 instD) {
    MatFoliage(s, wp, uva, vcol, instD);
    s.transl *= 0.8;
}

// grass blades: uva.y = 0 root .. 1 tip; vcol rgb = blade tint (r > g: drier), a = AO
void MatGrassBlade(inout Surface s, float3 wp, float3 uva, float4 vcol, float4 instD) {
    float3 g = grassA.Sample(sWrap, wp.xz / 2.5).rgb;
    float h = saturate(uva.y);
    float3 straw = float3(0.42, 0.33, 0.17);   // dry summer seed heads / tips (linear)
    float dry = saturate(vcol.r - vcol.g + 0.5) * 0.7 * h;
    float3 alb = lerp(g * 1.05, straw * dot(g, float3(0.3, 0.6, 0.1)) * 3.2, dry);
    s.albedo = alb * lerp(0.75, 1.1, h) * (0.85 + 0.3 * vcol.b);
    // thin blades: shade mostly like the ground they grow from (no dark flipped back faces)
    s.N = normalize(s.N * 0.45 + float3(0, 1, 0));
    s.rough = 0.75; s.transl = 0.35; s.spec = 0.45;
    s.ao = lerp(0.45, 1.0, h) * vcol.a;
}
#endif
