#pragma once
#include "../render/renderer.h"
#include "../sim/sim.h"
#include "../physics/car_params.h"

// Draws the live car screens into the renderer's display atlas with ImGui draw lists.
// Atlas layout (1024x512, see Cockpit::kDash* / kWheel* / kPanel*):
//   dash display (Bosch-style colour DDU)   (0,0)-(512,320)
//   steering wheel screen                   (512,0)-(768,128)
//   switch panel cap legends, 4x5 x 64 px   (768,0)-(1024,320)
// Call between ImGui::NewFrame() and Renderer::End().
void RenderCarDisplays(Renderer& r, const SimStatus& st, const CarParams& cp);
