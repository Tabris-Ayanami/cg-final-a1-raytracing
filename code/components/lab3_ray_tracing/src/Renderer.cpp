#include "Renderer.hpp"
#include "Geometry.hpp"
#include "../../lab2_lighting/include/Lighting.hpp"
#include "server/Server.hpp"
#include <atomic>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <thread>

namespace Lab3 {
using namespace NRenderer;
using Clock=std::chrono::steady_clock;
static double seconds(Clock::time_point t){return std::chrono::duration<double>(Clock::now()-t).count();}
struct MaterialData {
    Vec3 diffuse{0.7f},specular{0.15f},tint{1};
    float exponent=48,mirror=0,transmission=0,ior=1.5f;
    bool shadows=true;
};
static MaterialData material(const Material& m) {
    MaterialData p;
    p.diffuse=Lab2::property(m,"diffuseColor",p.diffuse);
    p.specular=Lab2::property(m,"specularColor",p.specular);
    p.tint=Lab2::property(m,"transmissionTint",p.tint);
    p.exponent=Lab2::property(m,"specularEx",p.exponent);
    p.mirror=Lab2::property(m,"mirror",p.mirror);
    p.transmission=Lab2::property(m,"transmission",p.transmission);
    p.ior=Lab2::property(m,"ior",p.ior);
    p.shadows=Lab2::property(m,"shadows",1.f)>0.5f;
    for(auto value:{p.diffuse,p.specular,p.tint}) for(int i=0;i<3;++i)
        if(!std::isfinite(value[i])||value[i]<0||value[i]>1) throw std::runtime_error("Material RGB must be in [0,1]");
    if(!std::isfinite(p.mirror)||!std::isfinite(p.transmission)||!std::isfinite(p.ior)||!std::isfinite(p.exponent)
       ||p.mirror<0||p.transmission<0||p.mirror+p.transmission>1||p.ior<1||p.exponent<=0)
        throw std::runtime_error("Invalid mirror/transmission/IOR/exponent");
    return p;
}
static std::vector<Primitive> geometry(const Scene& s) {
    std::vector<Primitive> result;
    for(const auto& node:s.nodes) {
        const auto& model=s.models.at(node.model);const Vec3 scale=model.scale,move=model.translation;
        if(std::abs(scale.x*scale.y*scale.z)<1e-12f) throw std::runtime_error("Zero model scale");
        auto add=[&](Primitive p,Handle m) {
            if(!m.valid()||m.index()>=s.materials.size()) throw std::runtime_error("Invalid primitive material");
            p.material=m.index();result.push_back(p);
        };
        if(node.type==Node::Type::SPHERE) {
            const auto& b=s.sphereBuffer.at(node.entity);if(b.radius<=0) throw std::runtime_error("Invalid sphere radius");
            Primitive p;p.kind=Kind::Sphere;p.p[0]=b.position*scale+move;p.radius=glm::abs(scale)*b.radius;add(p,b.material);
        } else if(node.type==Node::Type::PLANE) {
            const auto& b=s.planeBuffer.at(node.entity);Primitive p;p.kind=Kind::Plane;
            p.p[0]=b.position*scale+move;p.p[1]=b.u*scale;p.p[2]=b.v*scale;
            unit(glm::cross(p.p[1],p.p[2]));add(p,b.material);
        } else if(node.type==Node::Type::TRIANGLE) {
            const auto& b=s.triangleBuffer.at(node.entity);Primitive p;
            for(int k=0;k<3;++k) {p.p[k]=b.v[k]*scale+move;p.normals[k]=unit(b.normal/scale);}
            if(glm::length(glm::cross(p.p[1]-p.p[0],p.p[2]-p.p[0]))>1e-10f) add(p,b.material);
        } else if(node.type==Node::Type::MESH) {
            const auto& b=s.meshBuffer.at(node.entity);
            if(b.positionIndices.size()%3||(!b.normalIndices.empty()&&b.normalIndices.size()!=b.positionIndices.size()))
                throw std::runtime_error("Mesh must be triangulated with complete or absent normals");
            for(size_t j=0;j<b.positionIndices.size();j+=3) {
                Primitive p;
                for(int k=0;k<3;++k) {
                    p.p[k]=b.positions.at(b.positionIndices[j+k])*scale+move;
                    if(!b.normalIndices.empty()) p.normals[k]=unit(b.normals.at(b.normalIndices[j+k])/scale);
                }
                if(glm::length(glm::cross(p.p[1]-p.p[0],p.p[2]-p.p[0]))>1e-10f) add(p,b.material);
            }
        }
    }
    if(result.empty()) throw std::runtime_error("No renderable geometry");return result;
}

class Tracer {
    const Scene& scene;const std::vector<Primitive>& geometry;const std::vector<MaterialData>& mats;const KDTree& tree;bool accelerated;
public:
    Tracer(const Scene& s,const std::vector<Primitive>& g,const std::vector<MaterialData>& m,const KDTree& t,bool a):scene(s),geometry(g),mats(m),tree(t),accelerated(a){}
    Vec3 trace(const Ray& ray,unsigned depth,Stats& stats) const {
        ++stats.rays;Hit hit;
        if(!tree.query(ray,hit,stats,accelerated)) return Vec3(0.012f,0.016f,0.024f);
        const auto& m=mats[geometry[hit.id].material];const Vec3 point=ray.origin+hit.t*ray.direction;
        bool front=glm::dot(ray.direction,hit.geometric)<0;
        const Vec3 gn=front?hit.geometric:-hit.geometric;
        Vec3 n=front?hit.normal:-hit.normal;
        if(glm::dot(n,-ray.direction)<0) n=gn;
        Vec3 local=scene.ambient.constant*m.diffuse;
        auto light=[&](Vec3 direction,Vec3 energy,float distance) {
            float nl=std::max(0.f,glm::dot(n,direction));if(nl<=0) return;
            if(m.shadows) {
                ++stats.shadowRays;Ray shadow=spawn(point,hit.geometric,direction);Hit blocker;
                blocker.t=distance==infinity?infinity:std::max(0.f,distance-glm::dot(shadow.origin-point,direction)-1e-5f);
                if(tree.query(shadow,blocker,stats,accelerated,true)) return;
            }
            float highlight=std::pow(std::max(0.f,glm::dot(glm::reflect(-direction,n),-ray.direction)),m.exponent);
            local+=energy*(m.diffuse*(nl/3.14159265358979323846f)+m.specular*highlight);
        };
        for(const auto& l:scene.pointLightBuffer) {
            const Vec3 delta=l.position-point;float d2=glm::dot(delta,delta);
            if(d2>1e-12f) light(delta/std::sqrt(d2),l.intensity/d2,std::sqrt(d2));
        }
        for(const auto& l:scene.directionalLightBuffer) light(unit(-l.direction),l.irradiance,infinity);
        Vec3 color=(1-m.mirror-m.transmission)*local;
        if(depth+1>=scene.renderOption.depth) return color;
        float reflection=m.mirror,transmission=0;Refraction ref{false,Vec3(0),1};
        if(m.transmission>0) {
            // Closed, nonnested dielectrics surrounded by air; geometric normal defines the interface.
            ref=refract(ray.direction,gn,front?1.f:m.ior,front?m.ior:1.f);
            reflection+=m.transmission*ref.fresnel;transmission=m.transmission*(1-ref.fresnel);
            if(!ref.transmitted) ++stats.tir;
        }
        if(reflection>0) {
            ++stats.reflectionRays;
            color+=reflection*trace(spawn(point,hit.geometric,unit(glm::reflect(ray.direction,gn))),depth+1,stats);
        }
        if(transmission>0&&ref.transmitted) {
            ++stats.refractionRays;
            color+=transmission*m.tint*trace(spawn(point,hit.geometric,ref.direction),depth+1,stats);
        }
        return color;
    }
};

void render(SharedScene source,bool accelerated) {
    if(!source) throw std::runtime_error("Missing scene");const Scene& s=*source;
    if(s.ambient.type!=Ambient::Type::CONSTANT||!s.areaLightBuffer.empty()||!s.spotLightBuffer.empty())
        throw std::runtime_error("Lab3 supports constant ambient, point and directional lights");
    const auto start=Clock::now();
    unsigned w=s.renderOption.width,h=s.renderOption.height,samples=s.renderOption.samplesPerPixel,depth=s.renderOption.depth;
    unsigned grid=unsigned(std::sqrt(float(samples)));
    if(!w||!h||w>8192||h>8192||samples<1||samples>64||grid*grid!=samples||depth<1||depth>16)
        throw std::runtime_error("Use size 1..8192, square sample count 1..64, depth 1..16");
    std::vector<MaterialData> mats;for(const auto& m:s.materials) mats.push_back(material(m));
    auto primitives=geometry(s);const double geometrySeconds=seconds(start);
    auto buildStart=Clock::now();KDTree tree(primitives,accelerated);const double buildSeconds=seconds(buildStart);
    Tracer tracer(s,primitives,mats,tree,accelerated);
    const auto& cam=s.camera;const Vec3 forward=unit(cam.lookAt-cam.position),right=unit(glm::cross(forward,cam.up)),up=unit(glm::cross(right,forward));
    float tanFov=std::tan(glm::radians(std::clamp(cam.fov,5.f,160.f))*0.5f),aspect=float(w)/h;
    std::vector<Vec3> linear(size_t(w)*h);std::vector<RGBA> pixels(size_t(w)*h);
    unsigned threads=std::min(8u,std::max(1u,std::thread::hardware_concurrency()));
    std::vector<Stats> perThread(threads);std::atomic<unsigned> nextRow{0};std::exception_ptr failure;std::mutex mutex;
    const auto renderStart=Clock::now();std::vector<std::thread> workers;
    for(unsigned thread=0;thread<threads;++thread) workers.emplace_back([&,thread]{try {
        auto& stats=perThread[thread];
        for(unsigned y;(y=nextRow.fetch_add(1))<h;) for(unsigned x=0;x<w;++x) {
            Vec3 color(0);
            for(unsigned sample=0;sample<samples;++sample) {
                float px=(x+(float(sample%grid)+0.5f)/grid)/w,py=(y+(float(sample/grid)+0.5f)/grid)/h;
                color+=tracer.trace({cam.position,unit(forward+(2*px-1)*aspect*tanFov*right+(1-2*py)*tanFov*up)},0,stats);
            }
            color/=float(samples);
            for(int c=0;c<3;++c) if(!std::isfinite(color[c])||color[c]<0) throw std::runtime_error("Invalid radiance");
            linear[size_t(y)*w+x]=color;pixels[size_t(y)*w+x]=RGBA(Lab2::display(color),1);
        }
    } catch(...) {std::lock_guard<std::mutex> lock(mutex);if(!failure) failure=std::current_exception();nextRow=h;}});
    for(auto& thread:workers) thread.join();if(failure) std::rethrow_exception(failure);
    const double renderSeconds=seconds(renderStart);Stats stats;for(auto t:perThread) stats+=t;
    if(!s.renderOption.linearOutputPath.empty()) {
        std::ofstream file(s.renderOption.linearOutputPath,std::ios::binary);if(!file) throw std::runtime_error("Cannot write PFM");
        file<<"PF\n"<<w<<" "<<h<<"\n-1.0\n";
        for(int y=int(h)-1;y>=0;--y) for(unsigned x=0;x<w;++x) {
            auto c=linear[size_t(y)*w+x];float rgb[3]={c.r,c.g,c.b};file.write(reinterpret_cast<char*>(rgb),sizeof(rgb));
        }
        if(!file) throw std::runtime_error("PFM write failed");
    }
    getServer().screen.set(pixels.data(),w,h);
    std::cout<<std::setprecision(9)<<"LAB3 mode="<<(accelerated?"kd":"brute")<<" primitives="<<primitives.size()
        <<" width="<<w<<" samples="<<samples<<" depth="<<depth<<" threads="<<threads
        <<" geometry_seconds="<<geometrySeconds<<" build_seconds="<<buildSeconds<<" render_seconds="<<renderSeconds
        <<" total_seconds="<<seconds(start)<<" nodes="<<tree.nodeCount()<<" leaf_references="<<tree.referenceCount()<<" tree_depth="<<tree.maxDepth()
        <<" rays="<<stats.rays<<" shadow_rays="<<stats.shadowRays<<" primitive_tests="<<stats.primitiveTests<<" box_tests="<<stats.boxTests
        <<" reflection_rays="<<stats.reflectionRays<<" refraction_rays="<<stats.refractionRays<<" tir="<<stats.tir<<"\n";
}
}
