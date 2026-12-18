#include "component/RenderComponent.hpp"
#include "Renderer.hpp"

namespace Lab2GouraudEntry {
class Adapter:public NRenderer::RenderComponent { void render(NRenderer::SharedScene s) override { Lab2::render(s,Lab2::Mode::Gouraud); } };
REGISTER_RENDERER(Lab2Gouraud,"Lab 2: vertex Phong lighting, barycentric color interpolation, triangle meshes",Adapter);
}
namespace Lab2PhongEntry {
class Adapter:public NRenderer::RenderComponent { void render(NRenderer::SharedScene s) override { Lab2::render(s,Lab2::Mode::Phong); } };
REGISTER_RENDERER(Lab2Phong,"Lab 2: interpolated unit normals, per-pixel Phong lighting, triangle meshes",Adapter);
}
namespace Lab2CookTorranceEntry {
class Adapter:public NRenderer::RenderComponent { void render(NRenderer::SharedScene s) override { Lab2::render(s,Lab2::Mode::CookTorrance); } };
REGISTER_RENDERER(Lab2CookTorrance,"Lab 2: GGX D, Schlick F from eta/kappa, Smith G; CPU BVH",Adapter);
}
