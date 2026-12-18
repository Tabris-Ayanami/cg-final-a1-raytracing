#pragma once
#include "Lighting.hpp"
#include <array>
#include <limits>
#include <numeric>
#include <vector>

namespace Lab2 {
struct Ray { Vec3 origin, direction; };
struct Triangle {
    Vec3 p[3], n[3], color[3];
    Vec3 geometric;
    size_t material=0;
};
struct Hit { float t=std::numeric_limits<float>::infinity(); Vec3 weights{0}; size_t triangle=0; };
inline bool intersectTriangle(const Triangle& tri, const Ray& ray, float minimum, Hit& h) {
    const Vec3 e1=tri.p[1]-tri.p[0], e2=tri.p[2]-tri.p[0];
    const Vec3 pv=glm::cross(ray.direction,e2);
    const float det=glm::dot(e1,pv);
    if(std::abs(det)<1e-8f) return false;
    const float inv=1.f/det;
    const Vec3 tv=ray.origin-tri.p[0];
    const float u=glm::dot(tv,pv)*inv;
    if(u<0 || u>1) return false;
    const Vec3 qv=glm::cross(tv,e1);
    const float v=glm::dot(ray.direction,qv)*inv;
    if(v<0 || u+v>1) return false;
    const float t=glm::dot(e2,qv)*inv;
    if(t<=minimum || t>=h.t) return false;
    h.t=t; h.weights={1.f-u-v,u,v}; return true;
}
struct Bounds {
    Vec3 low{std::numeric_limits<float>::infinity()}, high{-std::numeric_limits<float>::infinity()};
    void include(Vec3 p) { low=glm::min(low,p); high=glm::max(high,p); }
    bool intersects(const Ray& r,float limit) const {
        float near=0.f, far=limit;
        for(int a=0;a<3;++a) {
            if(std::abs(r.direction[a])<1e-15f) { if(r.origin[a]<low[a] || r.origin[a]>high[a]) return false; }
            else {
                float t0=(low[a]-r.origin[a])/r.direction[a], t1=(high[a]-r.origin[a])/r.direction[a];
                if(t0>t1) std::swap(t0,t1);
                near=std::max(near,t0); far=std::min(far,t1);
                if(far<near) return false;
            }
        }
        return true;
    }
};
// Median BVH makes high subdivision comparisons practical on the CPU.
class Bvh {
    struct Node { Bounds box; size_t begin=0,end=0; int left=-1,right=-1; };
    const std::vector<Triangle>& tris;
    std::vector<size_t> order;
    std::vector<Node> nodes;
    int build(size_t begin,size_t end) {
        const int index=int(nodes.size()); nodes.emplace_back();
        Bounds box, centers;
        for(size_t j=begin;j<end;++j) {
            const auto& t=tris[order[j]];
            for(auto p:t.p) box.include(p);
            centers.include((t.p[0]+t.p[1]+t.p[2])/3.f);
        }
        nodes[index].box=box; nodes[index].begin=begin; nodes[index].end=end;
        if(end-begin>4) {
            const Vec3 extent=centers.high-centers.low;
            const int a=extent.x>extent.y?(extent.x>extent.z?0:2):(extent.y>extent.z?1:2);
            const size_t mid=(begin+end)/2;
            std::nth_element(order.begin()+begin,order.begin()+mid,order.begin()+end,[&](size_t i,size_t j){
                return tris[i].p[0][a]+tris[i].p[1][a]+tris[i].p[2][a]
                     < tris[j].p[0][a]+tris[j].p[1][a]+tris[j].p[2][a];
            });
            const int l=build(begin,mid),r=build(mid,end);
            nodes[index].left=l; nodes[index].right=r;
        }
        return index;
    }
    bool visit(int i,const Ray& r,float minimum,Hit& h,size_t skip) const {
        const auto& node=nodes[i]; if(!node.box.intersects(r,h.t)) return false;
        bool found=false;
        if(node.left<0) {
            for(size_t j=node.begin;j<node.end;++j) {
                const size_t ti=order[j]; if(ti==skip) continue;
                if(intersectTriangle(tris[ti],r,minimum,h)) { h.triangle=ti; found=true; }
            }
        } else { const bool l=visit(node.left,r,minimum,h,skip); const bool rr=visit(node.right,r,minimum,h,skip); found=l||rr; }
        return found;
    }
public:
    explicit Bvh(const std::vector<Triangle>& triangles):tris(triangles),order(triangles.size()) {
        std::iota(order.begin(),order.end(),size_t(0));
        if(!order.empty()) build(0,order.size());
    }
    bool intersect(const Ray& r,Hit& h,size_t skip=size_t(-1),float minimum=1e-5f) const {
        return !nodes.empty() && visit(0,r,minimum,h,skip);
    }
};
}
