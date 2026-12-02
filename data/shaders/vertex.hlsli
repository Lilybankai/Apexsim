#ifndef VERTEX_HLSLI
#define VERTEX_HLSLI
#include "common.hlsli"

Buffer<float4> instBuf : register(t7);   // 2 x float4 per instance: (pos.xyz, scale), (yaw, tint, variant, sway)

struct VSIn { float3 p : POSITION; float3 n : NORMAL; float3 uva : TEXCOORD0; float4 col : COLOR; };

// Which view this instance copy goes to (multi-view instancing: instance = object instance * viewCount + slot).
uint ViewIndex(uint iid, out uint inst) {
    uint cnt = max(drawInfo.y, 1u);
    uint slot = iid % cnt;
    inst = iid / cnt;
    return (drawInfo.x >> (slot * 4)) & 15;
}

// wp/n in world space. inst: x tint, y variant, z fade (grass), w sway
void TransformVertex(VSIn i, uint inst, uint vi, out float3 wp, out float3 n, out float4 instOut) {
    instOut = float4(1, 0, 1, 0);
    int mode = (int)(params2.y + 0.5);
    if (mode == 0) {
        wp = mul(float4(i.p, 1), world).xyz;
        n = mul(float4(i.n, 0), world).xyz;
        return;
    }
    uint k = (drawInfo.z + inst) * 2;
    float4 a = instBuf[k], b = instBuf[k + 1];
    float s = a.w;
    instOut = float4(b.y, b.z, 1, 1);
    // Per-instance LOD range (matP: x near edge, y far edge, z / w crossfade width at the near / far edge; w = 0: no LOD logic). Instances
    // outside the range collapse to a point (degenerate triangles); inside the crossfade band the pixel shader
    // dithers complementary coverage (instOut.z = fade-out toward the far edge, w = fade-in from the near edge).
    // Shadow views switch hard at the edges (one caster per tree).
    if (matP.w > 0) {
        float d = length(a.xz - eyeMain.xz);
        bool keep;
        if (views[vi].info.x > 0.5) keep = d >= matP.x && d < matP.y;
        else {
            float vFar = saturate((matP.y + matP.w * 0.5 - d) / matP.w);
            float vNear = matP.z > 0 ? saturate((d - (matP.x - matP.z * 0.5)) / matP.z) : 1;
            instOut.z = vFar; instOut.w = vNear;
            keep = vFar > 0 && vNear > 0;
        }
        if (!keep) { wp = a.xyz; n = float3(0, 1, 0); return; }
    }
    if (mode == 2) {
        // cylindrical billboard: faces the eye (consistent across all screens), or the light in shadow views
        float3 rgt = views[vi].info.x > 0.5 ? views[vi].right.xyz : cross(float3(0, 1, 0), a.xyz - views[vi].eye.xyz);
        rgt = normalize(float3(rgt.x, 0, rgt.z) + 1e-5);
        float3 toEye = cross(rgt, float3(0, 1, 0)) * -1;   // LH: cross(X, Y) = Z (away from the eye)
        wp = a.xyz + rgt * (i.p.x * s) + float3(0, i.p.y * s, 0) + toEye * (i.p.z * s);
        n = rgt * i.n.x + float3(0, i.n.y, 0) + toEye * i.n.z;
        return;
    }
    float sy, cy; sincos(b.x, sy, cy);
    float3 p = i.p * s;
    // grass: grow from the ground near the draw distance instead of popping
    if ((int)(params.w + 0.5) == MAT_GRASSBLADE) {
        float d = length(a.xz - eyeMain.xz);
        float fade = saturate((eyeMain.w - d) / max(eyeMain.w * 0.35, 1));
        p.y *= fade; instOut.z = fade;
    }
    // wind sway, growing with height^2 (b.w: per-instance stiffness)
    float t = fog.w;
    float ph = dot(a.xz, float2(0.131, 0.071));
    float gust = 0.6 + 0.4 * noiseTex.SampleLevel(sWrap, (a.xz + wind.xy * t * 4) / 400.0, 0).r;
    float h = max(i.p.y, 0);
    float2 sw = wind.xy * (sin(t * 1.1 + ph) * 0.6 + sin(t * 2.3 + ph * 1.7) * 0.25 + 0.5) * (0.0012 * h * h) * b.w * wind.z * gust;
    float3 rp = float3(p.x * cy + p.z * sy, p.y, -p.x * sy + p.z * cy);
    rp.xz += sw * s;
    wp = a.xyz + rp;
    n = float3(i.n.x * cy + i.n.z * sy, i.n.y, -i.n.x * sy + i.n.z * cy);
}
#endif
