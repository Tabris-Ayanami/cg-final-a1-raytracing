#include "Renderer.hpp"
#include "Geometry.hpp"
#include "server/Server.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>
#include <atomic>
#include <mutex>

namespace Lab2 {
using Clock=std::chrono::steady_clock;
static double elapsed(Clock::time_point t) { return std::chrono::duration<double>(Clock::now()-t).count(); }

static std::vector<Triangle> geometry(const Scene& s) {
    std::vector<Triangle> result;
    for(const auto& node:s.nodes) {
        const auto& model=s.models.at(node.model);
        const Vec3 scale=model.scale, translation=model.translation;
        if(std::abs(scale.x*scale.y*scale.z)<1e-12f) throw std::runtime_error("Zero model scale");
        auto add=[&](const Vec3 (&p)[3],const Vec3 (&n)[3],Handle material) {
            if(!material.valid() || material.index()>=s.materials.size()) throw std::runtime_error("Triangle has no valid material");
            Triangle tri; tri.material=material.index();
            for(int k=0;k<3;++k) { tri.p[k]=p[k]*scale+translation; tri.n[k]=unit(n[k]/scale); }
            Vec3 cross=glm::cross(tri.p[1]-tri.p[0],tri.p[2]-tri.p[0]);
            if(glm::dot(cross,cross)<1e-18f) return;
            tri.geometric=unit(cross); result.push_back(tri);
        };
        if(node.type==Node::Type::MESH) {
            const auto& m=s.meshBuffer.at(node.entity);
            if(m.positionIndices.size()%3) throw std::runtime_error("Only triangulated meshes are supported");
            std::vector<Vec3> fallback(m.positions.size(),Vec3(0));
            if(m.normalIndices.empty()) {
                for(size_t i=0;i<m.positionIndices.size();i+=3) {
                    auto a=m.positionIndices[i], b=m.positionIndices[i+1], c=m.positionIndices[i+2];
                    Vec3 n=glm::cross(m.positions.at(b)-m.positions.at(a),m.positions.at(c)-m.positions.at(a));
                    fallback.at(a)+=n; fallback.at(b)+=n; fallback.at(c)+=n;
                }
            } else if(m.normalIndices.size()!=m.positionIndices.size()) throw std::runtime_error("Incomplete mesh normal indices");
            for(size_t i=0;i<m.positionIndices.size();i+=3) {
                Vec3 p[3],n[3];
                for(int k=0;k<3;++k) {
                    auto vi=m.positionIndices[i+k]; p[k]=m.positions.at(vi);
                    n[k]=m.normalIndices.empty()?fallback.at(vi):m.normals.at(m.normalIndices[i+k]);
                }
                if(glm::dot(glm::cross(p[1]-p[0],p[2]-p[0]),glm::cross(p[1]-p[0],p[2]-p[0]))>1e-18f) add(p,n,m.material);
            }
        } else if(node.type==Node::Type::TRIANGLE) {
            const auto& t=s.triangleBuffer.at(node.entity);
            Vec3 n[3]={t.normal,t.normal,t.normal}; add(t.v,n,t.material);
        } else if(node.type==Node::Type::PLANE) {
            const auto& p=s.planeBuffer.at(node.entity);
            Vec3 n[3]={p.normal,p.normal,p.normal};
            Vec3 a[3]={p.position,p.position+p.u,p.position+p.u+p.v};
            Vec3 b[3]={p.position,p.position+p.u+p.v,p.position+p.v};
            add(a,n,p.material); add(b,n,p.material);
        } else if(node.type==Node::Type::SPHERE) {
            // Mesh the analytic sphere so Gouraud never silently uses exact sphere normals.
            const auto& ball=s.sphereBuffer.at(node.entity);
            auto v=[&](int y,int x) { float t=pi*float(y)/16,ph=2*pi*float(x)/32; return Vec3(std::sin(t)*std::cos(ph),std::cos(t),std::sin(t)*std::sin(ph)); };
            for(int y=0;y<16;++y) for(int x=0;x<32;++x) {
                Vec3 n[4]={v(y,x),v(y,x+1),v(y+1,x+1),v(y+1,x)};
                for(auto ids:{std::array<int,3>{0,2,1},std::array<int,3>{0,3,2}}) {
                    Vec3 pp[3],nn[3]; for(int k=0;k<3;++k) {nn[k]=n[ids[k]];pp[k]=ball.position+ball.radius*nn[k];}
                    if(glm::length(glm::cross(pp[1]-pp[0],pp[2]-pp[0]))>1e-8f) add(pp,nn,ball.material);
                }
            }
        }
    }
    if(result.empty()) throw std::runtime_error("No renderable triangles");
    return result;
}

void render(SharedScene source,Mode mode) {
    if(!source) throw std::runtime_error("No valid scene was built");
    const auto start=Clock::now(); const Scene& scene=*source;
    if(scene.ambient.type==Ambient::Type::ENVIROMENT_MAP || !scene.areaLightBuffer.empty() || !scene.spotLightBuffer.empty())
        throw std::runtime_error("Lab2 supports constant ambient, point and directional lights. Use an experiment2 scene.");
    const unsigned w=scene.renderOption.width,h=scene.renderOption.height;
    if(!w||!h||w>8192||h>8192) throw std::runtime_error("Invalid render dimensions");
    std::vector<Parameters> mats; for(const auto& m:scene.materials) mats.push_back(parameters(m));
    auto triangles=geometry(scene); Bvh bvh(triangles);
    const auto& cam=scene.camera;
    const Vec3 forward=unit(cam.lookAt-cam.position),right=unit(glm::cross(forward,cam.up)),up=unit(glm::cross(right,forward));
    for(const auto& l:scene.directionalLightBuffer) unit(l.direction);
    const float tanFov=std::tan(glm::radians(std::clamp(cam.fov,5.f,160.f))/2),aspect=float(w)/h;
    auto lighting=[&](Vec3 point,Vec3 n,size_t material,size_t self,Vec3 geometric) {
        const auto& p=mats[material]; const Vec3 view=unit(cam.position-point);
        Vec3 c=mode==Mode::CookTorrance?Vec3(0):scene.ambient.constant*p.ambient;
        auto light=[&](Vec3 l,Vec3 li,float distance) {
            const float nl=positive(glm::dot(n,l)); if(nl<=0) return;
            if(p.shadows) {
                const float eps=1e-4f*std::max(1.f,glm::length(point));
                Hit shadow; shadow.t=distance-eps;
                const Vec3 offset=geometric*(glm::dot(l,geometric)>=0?eps:-eps);
                if(bvh.intersect({point+offset,l},shadow,self)) return;
            }
            c+=li*(mode==Mode::CookTorrance?cookTorrance(p,n,l,view)*nl:phong(p,n,l,view));
        };
        for(const auto& l:scene.pointLightBuffer) {
            Vec3 delta=l.position-point; float d2=glm::dot(delta,delta);
            if(d2>1e-10f) light(delta/std::sqrt(d2),l.intensity/d2,std::sqrt(d2));
        }
        for(const auto& l:scene.directionalLightBuffer) light(unit(-l.direction),l.irradiance,std::numeric_limits<float>::infinity());
        return c;
    };
    size_t vertexEvaluations=0;
    if(mode==Mode::Gouraud) for(size_t i=0;i<triangles.size();++i) for(int j=0;j<3;++j) {
        auto& t=triangles[i]; t.color[j]=lighting(t.p[j],t.n[j],t.material,i,t.geometric); ++vertexEvaluations;
    }
    const double preprocess=elapsed(start); const auto renderStart=Clock::now();
    const unsigned samples=std::clamp(scene.renderOption.samplesPerPixel,1u,64u);
    const unsigned grid=unsigned(std::ceil(std::sqrt(float(samples))));
    if(grid*grid!=samples) throw std::runtime_error("Lab2 samples must be a square: 1, 4, 9, 16, 25, 36, 49 or 64");
    std::vector<Vec3> linear(size_t(w)*h); std::vector<RGBA> pixels(size_t(w)*h);
    std::atomic<unsigned> nextRow{0}; std::atomic<size_t> hitSamples{0};
    std::atomic<bool> invalid{false};
    std::exception_ptr workerFailure; std::mutex failureMutex;
    const unsigned threads=std::min(8u,std::max(1u,std::thread::hardware_concurrency()));
    auto worker=[&] {
        try {
        size_t hits=0;
        for(unsigned y;(y=nextRow.fetch_add(1))<h;) for(unsigned x=0;x<w;++x) {
            Vec3 c(0);
            for(unsigned sample=0;sample<samples;++sample) {
                const float px=(float(x)+(float(sample%grid)+0.5f)/grid)/w;
                const float py=(float(y)+(float(sample/grid)+0.5f)/grid)/h;
                Ray ray{cam.position,unit(forward+(2*px-1)*aspect*tanFov*right+(1-2*py)*tanFov*up)};
                Hit hit;
                if(bvh.intersect(ray,hit)) {
                    const auto& tri=triangles[hit.triangle];
                    Vec3 value;
                    if(mode==Mode::Gouraud) value=interpolate(tri.color,hit.weights);
                    else value=lighting(ray.origin+ray.direction*hit.t,unit(interpolate(tri.n,hit.weights)),tri.material,hit.triangle,tri.geometric);
                    c+=value*mats[tri.material].exposure; ++hits;
                }
                else c+=Vec3(0.012f,0.016f,0.024f);
            }
            c/=float(samples);
            if(!std::isfinite(c.r)||!std::isfinite(c.g)||!std::isfinite(c.b)||c.r<0||c.g<0||c.b<0) invalid=true;
            linear[size_t(y)*w+x]=c; pixels[size_t(y)*w+x]=RGBA(display(c),1);
        }
        hitSamples+=hits;
        } catch(...) {
            std::lock_guard<std::mutex> lock(failureMutex);
            if(!workerFailure) workerFailure=std::current_exception();
            nextRow=h;
        }
    };
    std::vector<std::thread> workers; for(unsigned i=0;i<threads;++i) workers.emplace_back(worker);
    for(auto& t:workers) t.join();
    if(workerFailure) std::rethrow_exception(workerFailure);
    if(invalid) throw std::runtime_error("Lab2 produced invalid linear radiance");
    const double renderSeconds=elapsed(renderStart);
    // PFM stores linear RGB after the explicit exposure, before Reinhard/sRGB, bottom row first.
    if(!scene.renderOption.linearOutputPath.empty()) {
        std::ofstream out(scene.renderOption.linearOutputPath,std::ios::binary);
        if(!out) throw std::runtime_error("Cannot create linear PFM output");
        out<<"PF\n"<<w<<" "<<h<<"\n-1.0\n";
        for(int y=int(h)-1;y>=0;--y) for(unsigned x=0;x<w;++x) {
            const auto& c=linear[size_t(y)*w+x]; const float rgb[3]={c.r,c.g,c.b};
            out.write(reinterpret_cast<const char*>(rgb),sizeof(rgb));
        }
        if(!out) throw std::runtime_error("Failed writing PFM");
    }
    getServer().screen.set(pixels.data(),w,h);
    std::cout<<"LAB2 triangles="<<triangles.size()<<" samples="<<samples<<" threads="<<threads
             <<" preprocess_seconds="<<preprocess<<" render_seconds="<<renderSeconds
             <<" total_seconds="<<elapsed(start)<<" vertex_evaluations="<<vertexEvaluations
             <<" hit_samples="<<hitSamples.load()<<"\n";
}
}
