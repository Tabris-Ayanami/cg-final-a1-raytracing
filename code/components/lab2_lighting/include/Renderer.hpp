#pragma once
#include "scene/Scene.hpp"
namespace Lab2 {
enum class Mode { Gouraud, Phong, CookTorrance };
void render(NRenderer::SharedScene source,Mode mode);
}
