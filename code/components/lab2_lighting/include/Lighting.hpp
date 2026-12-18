#pragma once
#include "scene/Material.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <type_traits>

namespace Lab2 {
using namespace NRenderer;
constexpr float pi = 3.14159265358979323846f;
inline float positive(float x) { return std::max(0.f, x); }
inline Vec3 unit(Vec3 v) {
    const float s = glm::dot(v,v);
    if (!(s > 1e-20f) || !std::isfinite(s)) throw std::runtime_error("Invalid zero/nonfinite vector");
    return v / std::sqrt(s);
}
inline Vec3 interpolate(const Vec3 (&v)[3], Vec3 b) { return b.x*v[0]+b.y*v[1]+b.z*v[2]; }
inline Vec3 fresnel0(Vec3 eta, Vec3 kappa) {
    return ((eta-Vec3(1))*(eta-Vec3(1))+kappa*kappa)
         / ((eta+Vec3(1))*(eta+Vec3(1))+kappa*kappa);
}
inline Vec3 schlick(Vec3 f0, float vh) {
    return f0+(Vec3(1)-f0)*std::pow(1.f-std::clamp(vh,0.f,1.f),5.f);
}
struct Parameters {
    Vec3 ambient{0.03f}, diffuse{0.24f,0.08f,0.04f}, specular{0.7f};
    Vec3 eta{0.2f,0.9f,1.1f}, kappa{3.9f,2.6f,2.3f};
    float shininess=64, roughness=0.3f, exposure=1;
    bool conductor=true, shadows=false;
};
template<class T> inline T property(const Material& m, const char* key, T fallback) {
    for (const auto& p:m.properties) if(p.key==key) {
        using W=Property::Wrapper;
        if constexpr (std::is_same_v<T,Vec3>) {
            if(auto v=std::get_if<W::RGBType>(&p.valueWrapper)) return v->value;
        } else {
            if(auto v=std::get_if<W::FloatType>(&p.valueWrapper)) return v->value;
        }
        throw std::runtime_error(std::string("Incorrect material property type: ")+key);
    }
    return fallback;
}
inline Parameters parameters(const Material& m) {
    Parameters p;
    p.ambient=property(m,"ambientColor",p.ambient);
    p.diffuse=property(m,"diffuseColor",p.diffuse);
    p.specular=property(m,"specularColor",p.specular);
    p.eta=property(m,"eta",p.eta); p.kappa=property(m,"kappa",p.kappa);
    p.shininess=property(m,"specularEx",p.shininess);
    p.roughness=property(m,"roughness",p.roughness);
    p.exposure=property(m,"exposure",p.exposure);
    p.conductor=property(m,"conductor",1.f)>0.5f;
    p.shadows=property(m,"shadows",0.f)>0.5f;
    for(int i=0;i<3;++i) {
        if(!std::isfinite(p.eta[i]) || !std::isfinite(p.kappa[i]) || p.eta[i]<0 || p.kappa[i]<0
           || !std::isfinite(p.diffuse[i]) || !std::isfinite(p.specular[i]) || !std::isfinite(p.ambient[i])
           || p.diffuse[i]<0 || p.specular[i]<0 || p.ambient[i]<0)
            throw std::runtime_error("Invalid material color/optical constants");
    }
    if(!std::isfinite(p.roughness)||!std::isfinite(p.shininess)||!std::isfinite(p.exposure)
       ||p.roughness<0||p.roughness>1||p.shininess<=0||p.exposure<=0)
        throw std::runtime_error("Invalid roughness/shininess/exposure");
    p.roughness=std::max(0.05f,p.roughness);
    return p;
}
// L and V both point away from the surface. This is classic Phong, not Blinn-Phong.
inline Vec3 phong(const Parameters& p, Vec3 n, Vec3 l, Vec3 v) {
    const float nl=positive(glm::dot(n,l));
    if(nl<=0 || glm::dot(n,v)<=0) return Vec3(0);
    const Vec3 r=glm::reflect(-l,n);
    return p.diffuse*nl+p.specular*std::pow(positive(glm::dot(r,v)),p.shininess);
}
// BRDF only: the caller supplies incident radiance and N.L exactly once.
inline Vec3 cookTorrance(const Parameters& p, Vec3 n, Vec3 l, Vec3 v) {
    const float nl=positive(glm::dot(n,l)), nv=positive(glm::dot(n,v));
    const Vec3 sum=l+v;
    if(nl<=0 || nv<=0 || glm::dot(sum,sum)<1e-12f) return Vec3(0);
    const Vec3 h=unit(sum);
    const float nh=positive(glm::dot(n,h));
    const float alpha=p.roughness*p.roughness, a2=alpha*alpha;
    const float d=nh*nh*(a2-1.f)+1.f;
    const float D=a2/(pi*d*d);
    // Course slide 30: alpha=r^2, kG=(alpha+1)^2/8.
    const float kG=(alpha+1.f)*(alpha+1.f)/8.f;
    auto g1=[&](float x){return x/(x*(1-kG)+kG);};
    const Vec3 F=schlick(fresnel0(p.eta,p.kappa),positive(glm::dot(v,h)));
    const Vec3 fs=D*F*(g1(nl)*g1(nv)/(4.f*nl*nv));
    const Vec3 fd=p.conductor?Vec3(0):(Vec3(1)-F)*p.diffuse/pi;
    return fd+fs;
}
inline float displayChannel(float x) {
    x=positive(x); x=x/(1.f+x); // Fixed Reinhard exposure, then exact sRGB transfer.
    return x<=0.0031308f?12.92f*x:1.055f*std::pow(x,1.f/2.4f)-0.055f;
}
inline Vec3 display(Vec3 x) { return {displayChannel(x.r),displayChannel(x.g),displayChannel(x.b)}; }
}
