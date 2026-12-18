#include "component/RenderComponent.hpp"
#include "Renderer.hpp"
namespace Lab3BruteEntry {
class Adapter:public NRenderer::RenderComponent {void render(NRenderer::SharedScene s) override {Lab3::render(s,false);}};
REGISTER_RENDERER(Lab3BruteForce,"Lab 3 Whitted ray tracer, linear primitive search",Adapter);
}
namespace Lab3KDEntry {
class Adapter:public NRenderer::RenderComponent {void render(NRenderer::SharedScene s) override {Lab3::render(s,true);}};
REGISTER_RENDERER(Lab3KDTree,"Lab 3 Whitted ray tracer, spatial KD-Tree, reflection/refraction/shadows",Adapter);
}
