// Particles (src/render/particles.cpp): wheel dust, tyre smoke, edge dust and floating particulates.
// Instanced camera-facing quads (6 vertices each, instance = particle * views + view slot), stretched along their
// motion relative to the eye (streaks), premultiplied, depth-tested without writes, no sorting (low opacity).
// Soft: faded where the quad meets the ground and near the eye. Lit per vertex (a particle is small next to the
// lighting detail): the shadowed sun with a forward-scattering phase (dust and pollen glow against the sun, in
// the light shafts between the trees), sky ambient and aerial perspective. The pixel shader only shapes the blob.
#include "lighting.hlsli"

Buffer<float4> partBuf : register(t9);   // 3 x float4: (pos, radius) (opacity, type, tint, ground y) (streak xyz, -)

struct PVOut {
    float4 pos : SV_Position;
    float2 q : QUAD;                       // -1..1 across the particle (x along the streak)
    nointerpolation float4 col : PCOL;     // lit colour (fogged), opacity
    nointerpolation float3 shp : PSHP;     // x radius / (radius + half streak), y type, z -
    float soft : PSOFT;                    // ground / near-eye fade (interpolated)
#if MULTIVIEW
    uint vpi : SV_ViewportArrayIndex;
#endif
};

PVOut VSParticle(uint vid : SV_VertexID, uint iid : SV_InstanceID) {
    PVOut o;
    uint cnt = max(drawInfo.y, 1u);
    uint slot = iid % cnt, k = iid / cnt;
    uint vi = (drawInfo.x >> (slot * 4)) & 15;
    float4 a = partBuf[k * 3], b = partBuf[k * 3 + 1], c = partBuf[k * 3 + 2];
    static const float2 corner[6] = {float2(-1, -1), float2(-1, 1), float2(1, 1), float2(-1, -1), float2(1, 1), float2(1, -1)};
    float2 q = corner[vid];
    float3 eye = views[vi].eye.xyz;
    float3 toP = a.xyz - eye;
    float dist = max(length(toP), 1e-3);
    float3 fwd = toP / dist;
    float r = a.w, op = b.x;
    int type = (int)(b.y + 0.5);
    // never thinner than ~1.3 px (keeps the specks stable instead of sparkling); the opacity carries the coverage
    float rMin = matP.x * dist;
    if (r < rMin) { op *= (r * r) / (rMin * rMin); r = rMin; }
    // streak: the motion relative to the eye over the shutter time, projected into the view plane
    float3 s = c.xyz - fwd * dot(c.xyz, fwd);
    float sl = length(s);
    float3 A = sl > r * 0.05 ? s / sl : views[vi].right.xyz;
    float3 B = normalize(cross(fwd, A));
    float hs = 0.5 * sl;
    float3 wp = a.xyz + A * (q.x * (r + hs)) + B * (q.y * r);
    o.q = q;
    o.pos = mul(float4(wp, 1), views[vi].viewProj);
    float k2 = r / (r + hs);
    o.shp = float3(k2, b.y, 0);
    o.soft = saturate((wp.y - b.w) / max(0.35 * r, 0.05) + 0.15) * saturate((dist - 0.6) / 1.5);
    // lighting at the particle centre (same for all six vertices)
    float3 L = sunDir.xyz;
    float sh = SunShadow(a.xyz, L, 0.5, true) * CloudShadow(a.xyz);
    float cosT = dot(fwd, L);
    float3 alb; float g, amb;
    if (type == 0) {        // dust: grass verge (tint 0) .. gravel .. red-brown dirt (1)
        alb = lerp(float3(0.36, 0.33, 0.24), float3(0.52, 0.38, 0.26), b.z); g = 0.55; amb = 1.0;
    } else if (type == 1) { // tyre smoke: light grey-white
        alb = lerp(float3(0.70, 0.71, 0.74), float3(0.82, 0.82, 0.84), b.z); g = 0.35; amb = 1.0;
    } else {                // floating particulates / pollen: seen almost only in sunlight, glinting toward the sun
        alb = float3(0.9, 0.85, 0.7); g = 0.75; amb = 0.08;
        op *= 0.25 + 0.75 * sh;
    }
    float phase = (1 - g * g) / (4 * PI * pow(abs(1 + g * g - 2 * g * cosT), 1.5));
    float3 col = alb * (sunColor.rgb * sh * phase * 4.0 + Irradiance(float3(0, 1, 0)) / PI * amb);
    float3 T, ins; FogTerms(a.xyz, eye, T, ins);
    o.col = float4(col * T + ins, op * k2);
#if MULTIVIEW
    o.vpi = vi;
#endif
    return o;
}

float4 PSParticle(PVOut i) : SV_Target {
    // round blob, stretched into a capsule along the streak (x): distance to the core segment
    float k = i.shp.x;
    float x = max(abs(i.q.x) - (1 - k), 0) / max(k, 1e-3);
    float r2 = x * x + i.q.y * i.q.y;
    if (r2 >= 1) discard;
    float a = (i.shp.y > 1.5 ? (1 - r2) * (1 - r2) : exp(-3.5 * r2) * (1 - r2)) * i.col.a * i.soft;
    return float4(i.col.rgb * a, a);
}
