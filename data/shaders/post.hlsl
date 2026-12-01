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

float4 PSSky(FSOut i) : SV_Target {
    float4 h = mul(float4(i.ndc, 0.5, 1), invViewProj);
    float3 dir = normalize(h.xyz / h.w - eye.xyz);
    return float4(SkyColor(dir, true), 1);
}

Texture2D hdrTex : register(t0);
SamplerState samp : register(s0);

float3 ACES(float3 x) { return saturate((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14)); }

float4 PSTone(FSOut i) : SV_Target {
    float3 c = hdrTex.Sample(samp, i.uv).rgb * misc.z * 0.48;
    c = ACES(c);
    return float4(c, 1);
}
