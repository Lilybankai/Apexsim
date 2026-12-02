// Main forward shader: every lit object in the main views and the mirrors.
#include "vertex.hlsli"
#include "materials_car.hlsli"
#include "materials_veg.hlsli"

struct VSOut {
    float4 pos : SV_Position;
    float3 wp : WPOS;
    float3 n : NRM;
    float3 uva : UVA;
    float4 col : VCOL;
    nointerpolation float4 inst : INSTD;
    nointerpolation uint view : VIEWIDX;
    float cloud : CLOUD;          // cloud shadow factor (per vertex)
    float3 fogT : FOGT;           // aerial perspective (per vertex): transmittance, in-scatter
    float3 fogI : FOGI;
#if MULTIVIEW
    uint vpi : SV_ViewportArrayIndex;
#endif
};

VSOut VSMain(VSIn i, uint iid : SV_InstanceID) {
    VSOut o;
    uint inst;
    uint vi = ViewIndex(iid, inst);
    float3 wp, n; float4 instD;
    TransformVertex(i, inst, vi, wp, n, instD);
    o.wp = wp; o.n = n;
    o.pos = mul(float4(wp, 1), views[vi].viewProj);
    o.uva = i.uva;
    o.col = i.col;
    o.inst = instD;
    o.view = vi;
    // cloud shadow + aerial perspective per vertex for regular meshes (big, few vertices); instanced vegetation
    // has far more vertices than covered pixels per instance, so it keeps the per-pixel path (flag: -1)
    if (params2.y > 0.5) { o.cloud = -1; o.fogT = -1; o.fogI = 0; }
    else { o.cloud = CloudShadow(wp); FogTerms(wp, views[vi].eye.xyz, o.fogT, o.fogI); }
#if MULTIVIEW
    o.vpi = vi;
#endif
    return o;
}

float4 PSMain(VSOut i) : SV_Target {
    ViewData vd = views[i.view];
    gCloud = i.cloud >= 0 ? saturate(i.cloud) : -1;
    float3 V = vd.eye.xyz - i.wp;
    float dist = length(V);
    V /= max(dist, 1e-4);
    float3 Ng = normalize(i.n);
    if (dot(Ng, V) < 0) Ng = -Ng;            // procedural geometry is two-sided
    Surface s = DefaultSurface(Ng);
    s.albedo = color.rgb * pow(abs(i.col.rgb), 2.2);
    s.rough = params.x; s.metal = params.y;
    s.ao = i.col.a;
    int mat = (int)(params.w + 0.5);
    // LOD crossfade (instanced vegetation): complementary screen-space dither between the two LODs in the band
    if (params2.y > 0.5 && matP.w > 0 && (i.inst.z < 1 || i.inst.w < 1)) {
        float n = IGN(i.pos.xy);
        if (n >= i.inst.z || 1 - n >= i.inst.w) discard;
    }
    bool interior = params2.z > 0.5;
    bool blendPass = (drawInfo.w & 16) != 0;

    [branch] switch (mat) {
        case MAT_ASPHALT: s.ao = 1; MatAsphalt(s, i.wp, i.uva, i.col); break;
        case MAT_KERB: MatKerb(s, i.wp, i.uva, i.col); break;
        case MAT_GRASS: MatGround(s, i.wp, i.uva, i.col, false); break;
        case MAT_TERRAIN: MatGround(s, i.wp, i.uva, i.col, true); break;
        case MAT_DIRT: MatDirt(s, i.wp, i.uva, i.col); break;
        case MAT_GRAVEL: MatGravel(s, i.wp, i.uva, i.col); break;
        case MAT_CONCRETE: MatConcrete(s, i.wp, i.uva, i.col); break;
        case MAT_EMISSIVE: return float4(s.albedo * params.z, 1);
        case MAT_PAINT: MatPaint(s, i.wp, i.uva); break;
        case MAT_CARBON: MatCarbon(s, i.wp, i.uva); break;
        case MAT_FABRIC: MatFabric(s, i.wp, i.uva); break;
        case MAT_METAL: MatMetal(s, i.wp, i.uva); break;
        case MAT_RUBBER: MatRubber(s, i.wp, i.uva); break;
        case MAT_PLASTIC: MatPlastic(s, i.wp, i.uva); break;
        case MAT_GLTF: MatGltf(s, i.wp, i.uva); break;
        case MAT_LED: MatLed(s, i.uva, i.col); break;
        case MAT_SCREEN: MatScreen(s, i.wp, i.uva); break;
        case MAT_MIRROR: MatMirror(s, i.wp, i.uva); break;
        case MAT_SIGN: MatSign(s, i.uva); break;
        case MAT_FOLIAGE: MatFoliage(s, i.wp, i.uva, i.col, i.inst); break;
        case MAT_BARK: MatBark(s, i.wp, i.uva, i.col, i.inst); break;
        case MAT_IMPOSTOR: MatImpostor(s, i.wp, i.uva, i.col, i.inst); break;
        case MAT_GRASSBLADE: MatGrassBlade(s, i.wp, i.uva, i.col, i.inst); break;
        case MAT_FENCE: s.alpha = ChainLink(i.uva.xy); s.metal = 0.3; s.rough = 0.55; break;
        default: break;
    }
    if (mat == MAT_GLASS) {
        float4 g = GlassColor(s, i.wp, V, i.uva, i.pos.xy);
        float3 gc = g.rgb * i.fogT + i.fogI;
        return float4(gc, g.a);   // premultiplied: reflection/haze added on top
    }
    if (fog.y > 1.5) {   // debug: 2 = sun shadow, 3 = cascade index, 4 = cockpit shadow, 5 = albedo, 6 = normal
        int dm = (int)(fog.y + 0.5);
        float rnd = IGN(i.pos.xy);
        if (dm == 2) return float4(SunShadow(i.wp, s.Ng, rnd).xxx, 1);
        if (dm == 4) return float4(CockpitShadow(i.wp, s.Ng, rnd).xxx, 1);
        if (dm == 5) return float4(s.albedo, 1);
        if (dm == 6) return float4(s.N * 0.5 + 0.5, 1);
        if (dm == 3) {
            for (int c = 0; c < (int)shadowParams.x; c++) {
                float4 sp = mul(float4(i.wp, 1), shadowVP[c]);
                float2 uv = sp.xy * float2(0.5, -0.5) + 0.5;
                if (all(uv > 0) && all(uv < 1)) return float4(c == 0, c == 1, c >= 2, 1) * (0.5 + 0.5 * csmTex.SampleLevel(sPoint, float3(uv, c), 0));
            }
            return float4(0.2, 0.2, 0.2, 1);
        }
    }
    bool lite = (mat == MAT_IMPOSTOR || (mat == MAT_FOLIAGE && dist > 50)) && s.transl > 0;
    // real branches (HLSL ?: evaluates both sides)
    float3 col;
    [branch] if (lite) col = ShadeFoliageLite(s, i.wp, V, i.pos.xy);
    else col = Shade(s, i.wp, V, i.pos.xy, interior);
    [branch] if (i.fogT.x >= 0) col = col * i.fogT + i.fogI;
    else col = ApplyFog(col, i.wp, vd.eye.xyz);
    float a = s.alpha;
    if (params2.w > 0.5) {
        if (vd.info.w > 0.5) a = saturate((a - 0.4) / max(fwidth(a), 1e-4) + 0.5);   // sharpened alpha-to-coverage
        else clip(a - 0.45);
    }
    if (blendPass) return float4(col * a, a);
    return float4(col, a);
}
