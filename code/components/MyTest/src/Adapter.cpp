// Experiment 1: cosine-sampled path tracing with explicit light sampling.
#include "component/RenderComponent.hpp"
#include "server/Server.hpp"
#include "VertexTransformer.hpp"
#include "intersections/intersections.hpp"
#include <algorithm>
#include <cmath>
#include <random>
#include <thread>
#include <stdexcept>

namespace MyTest {
using namespace NRenderer;
using namespace SimplePathTracer;
constexpr float pi = 3.14159265358979323846f;
constexpr float epsilon = 0.001f;

struct Rng {
    std::mt19937 engine;
    std::uniform_real_distribution<float> uniform{0.f, 1.f};
    explicit Rng(unsigned seed) : engine(seed) {}
    float next() { return uniform(engine); }
};

Vec3 rgb(Material& m, const char* name, Vec3 fallback) {
    auto v = m.getProperty<Property::Wrapper::RGBType>(name);
    return v ? v->value : fallback;
}
float scalar(Material& m, const char* name, float fallback) {
    auto v = m.getProperty<Property::Wrapper::FloatType>(name);
    return v ? v->value : fallback;
}

class Integrator {
    SharedScene ownedScene;
    Scene& scene; // Each render owns a copy; transforms never accumulate.
    HitRecord hit(const Ray& r, float limit = FLOAT_INF) const {
        HitRecord closest;
        auto keep = [&](HitRecord h) { if (h) { limit = h->t; closest = h; } };
        for (const auto& s : scene.sphereBuffer) keep(Intersection::xSphere(r, s, epsilon, limit));
        for (const auto& t : scene.triangleBuffer) keep(Intersection::xTriangle(r, t, epsilon, limit));
        for (const auto& p : scene.planeBuffer) keep(Intersection::xPlane(r, p, epsilon, limit));
        return closest;
    }
    Vec3 direct(const Vec3& p, const Vec3& n, const Vec3& albedo, Rng& rng) const {
        Vec3 result{0};
        for (const auto& light : scene.areaLightBuffer) {
            const Vec3 q = light.position + rng.next()*light.u + rng.next()*light.v;
            const Vec3 delta = q-p;
            const float d2 = glm::dot(delta, delta);
            const Vec3 wi = glm::normalize(delta);
            const Vec3 cross = glm::cross(light.u, light.v);
            const float area = glm::length(cross);
            if (area <= 0 || d2 <= epsilon*epsilon) continue;
            const float surfaceCos = std::max(0.f, glm::dot(n, wi));
            // Supplied area-light intersection emits on both sides.
            const float lightCos = std::abs(glm::dot(cross/area, -wi));
            if (surfaceCos > 0 && !hit({p+n*epsilon, wi}, std::sqrt(d2)-2*epsilon))
                result += albedo/pi * light.radiance * (surfaceCos*lightCos*area/d2);
        }
        for (const auto& light : scene.pointLightBuffer) {
            const Vec3 delta = light.position-p;
            const float distance = glm::length(delta);
            if (distance <= epsilon) continue;
            const Vec3 wi = delta/distance;
            if (!hit({p+n*epsilon, wi}, distance-2*epsilon))
                result += albedo * light.intensity * std::max(0.f, glm::dot(n, wi));
        }
        return result;
    }
    Vec3 trace(Ray ray, Rng& rng) {
        Vec3 radiance{0}, throughput{1};
        bool previousDelta = true;
        const unsigned maxDepth = std::max(1u, scene.renderOption.depth);
        for (unsigned bounce=0; bounce<maxDepth; ++bounce) {
            auto object = hit(ray);
            float lightDistance = object ? object->t : FLOAT_INF;
            Vec3 emission{0};
            bool lightHit = false;
            for (const auto& light : scene.areaLightBuffer) {
                auto h = Intersection::xAreaLight(ray, light, epsilon, lightDistance);
                if (h) { lightDistance=h->t; emission=light.radiance; lightHit=true; }
            }
            if (lightHit) {
                // Diffuse paths already count direct lighting through next-event estimation.
                if (previousDelta) radiance += throughput*emission;
                break;
            }
            if (!object) { radiance += throughput*scene.ambient.constant; break; }
            auto& h = *object;
            Vec3 n = glm::normalize(h.normal);
            const bool front = glm::dot(ray.direction,n)<0;
            if (!front) n=-n;
            auto& material = scene.materials.at(h.material.index());
            Vec3 wi;
            if (material.type == 2) {
                // Dielectric: Snell refraction, Schlick reflection and total internal reflection.
                const float ior = std::max(1.001f, scalar(material,"ior",1.5f));
                const float eta = front ? 1.f/ior : ior;
                const float cosTheta = std::min(1.f, glm::dot(-ray.direction,n));
                const float sin2 = std::max(0.f,1.f-cosTheta*cosTheta);
                const float r0 = (1.f-ior)/(1.f+ior);
                const float fresnel = r0*r0+(1.f-r0*r0)*std::pow(1.f-cosTheta,5.f);
                if (eta*eta*sin2>1.f || rng.next()<fresnel) wi=glm::reflect(ray.direction,n);
                else { wi=glm::refract(ray.direction,n,eta); throughput*=eta*eta; }
                throughput*=rgb(material,"absorbed",Vec3{1});
                previousDelta=true;
            } else if (material.type == 3) {
                // Ideal conductor: RGB F0 Schlick approximation.
                const Vec3 f0=glm::clamp(rgb(material,"reflect",Vec3{0.9f}),Vec3{0},Vec3{1});
                const float c=std::min(1.f,glm::dot(-ray.direction,n));
                throughput*=f0+(Vec3{1}-f0)*std::pow(1.f-c,5.f);
                wi=glm::reflect(ray.direction,n);
                previousDelta=true;
            } else {
                // Type 0 Lambertian; type 1 uses its diffuse component in this integrator.
                const Vec3 albedo=glm::clamp(rgb(material,"diffuseColor",Vec3{0.73f}),Vec3{0},Vec3{1});
                radiance+=throughput*direct(h.hitPoint,n,albedo,rng);
                const float r=std::sqrt(rng.next()), phi=2*pi*rng.next();
                const Vec3 helper=std::abs(n.x)>0.9f ? Vec3{0,1,0} : Vec3{1,0,0};
                const Vec3 u=glm::normalize(glm::cross(helper,n)), v=glm::cross(n,u);
                wi=u*(r*std::cos(phi))+v*(r*std::sin(phi))+n*std::sqrt(std::max(0.f,1-r*r));
                // f*cos(theta)/pdf = (albedo/pi)*cos(theta)/(cos(theta)/pi).
                throughput*=albedo;
                previousDelta=false;
            }
            wi=glm::normalize(wi);
            ray={h.hitPoint+n*(glm::dot(wi,n)>0 ? epsilon : -epsilon),wi};
            if (bounce>=4) {
                const float p=std::clamp(std::max({throughput.x,throughput.y,throughput.z}),0.05f,0.95f);
                if (rng.next()>p) break;
                throughput/=p;
            }
        }
        return radiance;
    }
public:
    explicit Integrator(SharedScene source) : ownedScene(std::make_shared<Scene>(*source)), scene(*ownedScene) {
        if (!scene.meshBuffer.empty()) throw std::runtime_error("MyTest supports spheres, triangles and planes; convert OBJ meshes first.");
        VertexTransformer{}.exec(ownedScene);
    }
    std::vector<RGBA> render() {
        const unsigned w=scene.renderOption.width, h=scene.renderOption.height;
        if (!w || !h || scene.renderOption.samplesPerPixel==0) throw std::runtime_error("Invalid render dimensions or samples.");
        const unsigned samples=scene.renderOption.samplesPerPixel;
        std::vector<RGBA> pixels(size_t(w)*h);
        const auto& c=scene.camera;
        const Vec3 back=glm::normalize(c.position-c.lookAt);
        const Vec3 right=glm::normalize(glm::cross(c.up,back)), up=glm::cross(back,right);
        const float halfHeight=std::tan(glm::radians(std::clamp(c.fov,1.f,179.f))*0.5f);
        const float focus=std::max(c.focusDistance,0.001f);
        const unsigned count=std::min(8u,std::max(1u,std::thread::hardware_concurrency()));
        std::vector<std::thread> threads;
        for(unsigned worker=0;worker<count;++worker) threads.emplace_back([&,worker] {
            for(unsigned y=worker;y<h;y+=count) for(unsigned x=0;x<w;++x) {
                // Per-pixel fixed seed makes results independent of thread scheduling.
                Rng rng(20261018u ^ ((y*w+x)*747796405u));
                Vec3 sum{0};
                for(unsigned s=0;s<samples;++s) {
                    const float sx=(x+rng.next())/w, sy=(y+rng.next())/h;
                    const float radius=std::sqrt(rng.next())*c.aperture*0.5f, angle=2*pi*rng.next();
                    const Vec3 offset=right*(radius*std::cos(angle))+up*(radius*std::sin(angle));
                    const Vec3 direction=-back+right*((2*sx-1)*halfHeight*c.aspect)+up*((2*sy-1)*halfHeight);
                    sum+=trace({c.position+offset,glm::normalize(direction*focus-offset)},rng);
                }
                Vec3 color=glm::sqrt(glm::max(sum/float(samples),Vec3{0}));
                pixels[size_t(h-1-y)*w+x]={glm::clamp(color,Vec3{0},Vec3{1}),1};
            }
        });
        for(auto& t:threads) t.join();
        return pixels;
    }
};

class Adapter : public RenderComponent {
    void render(SharedScene scene) override {
        Integrator renderer(scene);
        auto pixels=renderer.render();
        getServer().screen.set(pixels.data(),scene->renderOption.width,scene->renderOption.height);
        getServer().logger.success("MyTest completed: diffuse, dielectric and conductor.");
    }
};
}
REGISTER_RENDERER(MyTest,"Path tracing: cosine sampling, direct lighting, glass and ideal metal",MyTest::Adapter);
