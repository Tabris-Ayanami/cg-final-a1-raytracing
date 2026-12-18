#pragma once
#include "geometry/vec.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace Lab3 {
using NRenderer::Vec3;
constexpr float infinity=std::numeric_limits<float>::infinity();
inline Vec3 unit(Vec3 v) {
    float d=glm::dot(v,v);
    if(!(d>1e-20f) || !std::isfinite(d)) throw std::runtime_error("Invalid direction or normal");
    return v/std::sqrt(d);
}
struct Ray { Vec3 origin,direction; };
struct Stats {
    uint64_t rays=0,shadowRays=0,primitiveTests=0,boxTests=0,reflectionRays=0,refractionRays=0,tir=0;
    Stats& operator+=(const Stats& b) {
        rays+=b.rays;shadowRays+=b.shadowRays;primitiveTests+=b.primitiveTests;boxTests+=b.boxTests;
        reflectionRays+=b.reflectionRays;refractionRays+=b.refractionRays;tir+=b.tir;return *this;
    }
};
struct Bounds {
    Vec3 lo{infinity},hi{-infinity};
    void add(Vec3 v) {lo=glm::min(lo,v);hi=glm::max(hi,v);}
    bool intersect(const Ray& r,float minimum,float maximum,float& entry) const {
        // Inclusive slabs handle rays on a split plane, tangencies and zero directions.
        double near=minimum,far=maximum;
        for(int a=0;a<3;++a) {
            if(r.direction[a]==0) { if(r.origin[a]<lo[a]||r.origin[a]>hi[a]) return false; }
            else {
                double t0=(double(lo[a])-r.origin[a])/r.direction[a];
                double t1=(double(hi[a])-r.origin[a])/r.direction[a];
                if(t0>t1) std::swap(t0,t1);
                near=std::max(near,t0);far=std::min(far,t1);
                if(near>far) return false;
            }
        }
        entry=float(near);return true;
    }
};
enum class Kind {Sphere,Plane,Triangle};
struct Primitive {
    Kind kind=Kind::Triangle;
    Vec3 p[3]{}; // Sphere: center; plane: corner, U, V; triangle: three vertices.
    Vec3 normals[3]{};
    Vec3 radius{1}; // Axis scales support analytic ellipsoids as well as spheres.
    size_t material=0;
    Bounds bounds() const {
        Bounds b;
        if(kind==Kind::Sphere) {b.add(p[0]-radius);b.add(p[0]+radius);}
        else if(kind==Kind::Plane) {b.add(p[0]);b.add(p[0]+p[1]);b.add(p[0]+p[2]);b.add(p[0]+p[1]+p[2]);}
        else for(auto v:p) b.add(v);
        // Conservative bounds absorb float rounding at shared edges.
        const Vec3 pad=Vec3(2e-5f)+glm::max(glm::abs(b.lo),glm::abs(b.hi))*2e-6f;
        b.lo-=pad;b.hi+=pad;return b;
    }
};
struct Hit {float t=infinity;size_t id=size_t(-1);Vec3 normal{},geometric{};};
inline bool intersect(const Primitive& p,size_t id,const Ray& r,float minimum,Hit& h) {
    float t;Vec3 n,g;
    if(p.kind==Kind::Sphere) {
        const auto o=glm::dvec3((r.origin-p.p[0])/p.radius),d=glm::dvec3(r.direction/p.radius);
        double a=glm::dot(d,d),b=glm::dot(o,d),c=glm::dot(o,o)-1,disc=b*b-a*c;
        if(disc<0) return false;
        const double root=std::sqrt(disc);
        // Stable quadratic roots also work when a ray starts inside the sphere.
        const double q=-b-std::copysign(root,b);
        double t0=q==0?-b/a:q/a,t1=q==0?t0:c/q;
        if(t0>t1) std::swap(t0,t1);
        t=float(t0);if(t<=minimum) t=float(t1);
        if(t<=minimum||t>h.t||(t==h.t&&id>=h.id)) return false;
        n=g=unit((r.origin+t*r.direction-p.p[0])/(p.radius*p.radius));
    } else if(p.kind==Kind::Plane) {
        const Vec3 normal=glm::cross(p.p[1],p.p[2]);
        const float den=glm::dot(normal,r.direction);
        if(std::abs(den)<1e-12f) return false;
        t=glm::dot(normal,p.p[0]-r.origin)/den;
        if(t<=minimum||t>h.t||(t==h.t&&id>=h.id)) return false;
        const auto u=glm::dvec3(p.p[1]),v=glm::dvec3(p.p[2]);
        const auto q=glm::dvec3(r.origin+t*r.direction-p.p[0]);
        const double uu=glm::dot(u,u),vv=glm::dot(v,v),uv=glm::dot(u,v),qu=glm::dot(q,u),qv=glm::dot(q,v);
        const double det=uu*vv-uv*uv;if(det<=1e-20) return false;
        const double s=(qu*vv-qv*uv)/det,w=(qv*uu-qu*uv)/det;
        if(s<0||s>1||w<0||w>1) return false;
        n=g=unit(normal);
    } else {
        const Vec3 e1=p.p[1]-p.p[0],e2=p.p[2]-p.p[0],pv=glm::cross(r.direction,e2);
        const float det=glm::dot(e1,pv);if(std::abs(det)<1e-12f) return false;
        const Vec3 tv=r.origin-p.p[0];const float inv=1/det,u=glm::dot(tv,pv)*inv;
        if(u<0||u>1) return false;
        const Vec3 qv=glm::cross(tv,e1);const float v=glm::dot(r.direction,qv)*inv;
        if(v<0||u+v>1) return false;
        t=glm::dot(e2,qv)*inv;
        if(t<=minimum||t>h.t||(t==h.t&&id>=h.id)) return false;
        g=unit(glm::cross(e1,e2));
        const Vec3 smooth=(1-u-v)*p.normals[0]+u*p.normals[1]+v*p.normals[2];
        n=glm::dot(smooth,smooth)>1e-20f?unit(smooth):g;
        if(glm::dot(n,g)<0) n=-n;
    }
    h={t,id,n,g};return true;
}

class KDTree {
    struct Node {Bounds cell;int axis=-1,left=-1,right=-1;float split=0;std::vector<size_t> ids;};
    const std::vector<Primitive>& primitives;
    std::vector<Bounds> boxes;
    std::vector<Node> nodes;
    size_t refs=0;unsigned deepest=0;
    int build(const Bounds& cell,const std::vector<size_t>& ids,unsigned depth) {
        const int at=int(nodes.size());nodes.emplace_back();nodes[at].cell=cell;
        deepest=std::max(deepest,depth);
        auto leaf=[&]{nodes[at].ids=ids;refs+=ids.size();return at;};
        if(ids.size()<=8||depth>=24||nodes.size()>=primitives.size()*16+1) return leaf();
        int chosen=-1;float position=0;std::vector<size_t> left,right;
        // Cycle X/Y/Z, trying the other axes when the median cannot reduce work.
        for(int attempt=0;attempt<3;++attempt) {
            int axis=(depth+attempt)%3;std::vector<float> centers;centers.reserve(ids.size());
            for(auto id:ids) centers.push_back((boxes[id].lo[axis]+boxes[id].hi[axis])*0.5f);
            auto mid=centers.begin()+centers.size()/2;std::nth_element(centers.begin(),mid,centers.end());
            float split=*mid;
            const float span=cell.hi[axis]-cell.lo[axis];
            if(split<=cell.lo[axis]+span*1e-4f||split>=cell.hi[axis]-span*1e-4f) continue;
            left.clear();right.clear();
            for(auto id:ids) {
                // A straddling primitive belongs to BOTH spatial regions.
                if(boxes[id].lo[axis]<=split) left.push_back(id);
                if(boxes[id].hi[axis]>=split) right.push_back(id);
            }
            if(left.empty()||right.empty()||left.size()==ids.size()||right.size()==ids.size()) continue;
            if(left.size()+right.size()>ids.size()*1.8) continue;
            chosen=axis;position=split;break;
        }
        if(chosen<0) return leaf();
        Bounds lc=cell,rc=cell;lc.hi[chosen]=position;rc.lo[chosen]=position;
        int l=build(lc,left,depth+1),r=build(rc,right,depth+1);
        nodes[at].axis=chosen;nodes[at].split=position;nodes[at].left=l;nodes[at].right=r;return at;
    }
    bool visit(int at,const Ray& r,float minimum,Hit& hit,Stats& stats,bool any) const {
        const auto& n=nodes[at];
        if(n.axis<0) {
            bool found=false;
            for(auto id:n.ids) {++stats.primitiveTests;if(intersect(primitives[id],id,r,minimum,hit)) {found=true;if(any) return true;}}
            return found;
        }
        int first=n.left,second=n.right;float a=0,b=0;stats.boxTests+=2;
        bool hasA=nodes[first].cell.intersect(r,minimum,hit.t,a),hasB=nodes[second].cell.intersect(r,minimum,hit.t,b);
        if(!hasA&&!hasB) return false;
        if(!hasA||(hasB&&b<a)) {std::swap(first,second);std::swap(a,b);std::swap(hasA,hasB);}
        bool found=hasA&&visit(first,r,minimum,hit,stats,any);
        if(found&&any) return true;
        // A near-child hit only prunes the far child when its ENTRY exceeds hit.t.
        if(hasB&&b<=hit.t) found=visit(second,r,minimum,hit,stats,any)||found;
        return found;
    }
public:
    explicit KDTree(const std::vector<Primitive>& p,bool enabled=true):primitives(p) {
        if(!enabled||p.empty()) return;
        Bounds root;for(const auto& primitive:p) {boxes.push_back(primitive.bounds());root.add(boxes.back().lo);root.add(boxes.back().hi);}
        std::vector<size_t> ids(p.size());std::iota(ids.begin(),ids.end(),size_t(0));build(root,ids,0);
    }
    bool query(const Ray& ray,Hit& h,Stats& stats,bool accelerated,bool any=false,float minimum=1e-5f) const {
        if(!accelerated) {
            bool found=false;for(size_t id=0;id<primitives.size();++id) {
                ++stats.primitiveTests;if(intersect(primitives[id],id,ray,minimum,h)) {found=true;if(any) return true;}
            }return found;
        }
        if(nodes.empty()) return false;
        float entry;++stats.boxTests;if(!nodes[0].cell.intersect(ray,minimum,h.t,entry)) return false;
        return visit(0,ray,minimum,h,stats,any);
    }
    size_t nodeCount() const{return nodes.size();}
    size_t referenceCount() const{return refs;}
    unsigned maxDepth() const{return deepest;}
};

struct Refraction {bool transmitted;Vec3 direction;float fresnel;};
inline Refraction refract(Vec3 incident,Vec3 facingNormal,float etaI,float etaT) {
    const float cosI=std::clamp(-glm::dot(incident,facingNormal),0.f,1.f),eta=etaI/etaT;
    const float sin2T=eta*eta*std::max(0.f,1-cosI*cosI);
    if(sin2T>=1) return {false,Vec3(0),1};
    const float cosT=std::sqrt(1-sin2T);
    const float rs=(etaI*cosI-etaT*cosT)/(etaI*cosI+etaT*cosT);
    const float rp=(etaT*cosI-etaI*cosT)/(etaT*cosI+etaI*cosT);
    return {true,unit(eta*incident+(eta*cosI-cosT)*facingNormal),(rs*rs+rp*rp)*0.5f};
}
inline Ray spawn(Vec3 point,Vec3 geometric,Vec3 direction) {
    float eps=1e-4f*std::max(1.f,std::max({std::abs(point.x),std::abs(point.y),std::abs(point.z)}));
    return {point+(glm::dot(direction,geometric)>=0?eps:-eps)*geometric,direction};
}
}
