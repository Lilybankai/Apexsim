// Depth-only shadow pass (world cascades and the cockpit map). Views go to texture array slices.
#include "vertex.hlsli"
#include "materials_veg.hlsli"

Texture2D gltfBaseS : register(t41);   // glTF base colour (alpha-tested car parts)

struct SOut {
    float4 pos : SV_Position;
    float2 uv : UV;
    nointerpolation float variant : VAR;
#if MULTIVIEW
    uint rti : SV_RenderTargetArrayIndex;
#endif
};

SOut VSShadow(VSIn i, uint iid : SV_InstanceID) {
    SOut o;
    uint inst;
    uint vi = ViewIndex(iid, inst);
    float3 wp, n; float4 instD;
    TransformVertex(i, inst, vi, wp, n, instD);
    if (drawInfo.w & 128) wp -= sunDir.xyz * 0.6;
    o.pos = mul(float4(wp, 1), views[vi].viewProj);
    o.uv = i.uva.xy;
    o.variant = instD.y;
#if MULTIVIEW
    o.rti = vi;
#endif
    return o;
}

void PSShadowAlpha(SOut i) {
    int mat = (int)(params.w + 0.5);
    float a = 1;
    if (mat == MAT_FOLIAGE || mat == MAT_IMPOSTOR) a = FoliageAlpha(i.uv, i.variant);
    else if (mat == MAT_GLTF && ((uint)(matP.x + 0.5) & 1)) a = gltfBaseS.Sample(sWrap, i.uv).a * color.a;
    clip(a - 0.5);
}
