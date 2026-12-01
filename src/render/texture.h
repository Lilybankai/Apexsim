#pragma once
// DDS texture loading (BC1-BC7, RGBA8; DX10 header or legacy FourCC), and small procedural textures.
#include <d3d11.h>
#include <string>

// Returns nullptr if the file is missing or unsupported. w/h optional outputs.
ID3D11ShaderResourceView* LoadDDS(ID3D11Device* dev, const std::string& path, int* w = nullptr, int* h = nullptr, std::string* err = nullptr);
// 1x1 constant texture (RGBA8, linear) for missing assets.
ID3D11ShaderResourceView* MakeSolidTexture(ID3D11Device* dev, uint32_t rgba);
// Tileable value-noise fbm, RGBA8 with a full mip chain: R low frequency, G mid, B high, A ridged (cracks/variation).
ID3D11ShaderResourceView* MakeNoiseTexture(ID3D11Device* dev, ID3D11DeviceContext* ctx, int size);
