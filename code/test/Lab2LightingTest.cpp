#include "gtest/gtest.h"
#include "../components/lab2_lighting/include/Geometry.hpp"
#include <random>
using namespace Lab2;

TEST(Lab2Lighting, PhongDirectionBacklightAndFractionalExponent) {
    Parameters p; p.diffuse=Vec3(0); p.specular=Vec3(1); p.shininess=7.5f;
    EXPECT_NEAR(phong(p,{0,0,1},{0,0,1},{0,0,1}).x,1.f,1e-6f);
    EXPECT_EQ(phong(p,{0,0,1},{0,0,-1},{0,0,1}).x,0.f);
    const auto grazing=phong(p,{0,0,1},unit({0.8f,0,0.1f}),unit({0.8f,0,0.1f}));
    EXPECT_EQ(grazing.x,0.f); EXPECT_TRUE(std::isfinite(grazing.x));
}
TEST(Lab2Lighting, BarycentricHitVertexAndUnitNormal) {
    Lab2::Triangle t; t.p[0]={0,0,0};t.p[1]={1,0,0};t.p[2]={0,1,0};
    t.n[0]={0,0,1};t.n[1]=unit({1,0,1});t.n[2]=unit({0,1,1});
    Hit h;
    ASSERT_TRUE(intersectTriangle(t,{{0.25f,0.25f,1},{0,0,-1}},1e-5f,h));
    EXPECT_NEAR(h.weights.x,0.5f,1e-6f); EXPECT_NEAR(h.weights.y,0.25f,1e-6f);
    EXPECT_NEAR(h.weights.x+h.weights.y+h.weights.z,1.f,1e-6f);
    EXPECT_NEAR(glm::length(unit(interpolate(t.n,h.weights))),1.f,1e-6f);
    EXPECT_EQ(interpolate(t.n,{1,0,0}),t.n[0]);
    Hit behind; EXPECT_FALSE(intersectTriangle(t,{{0.25f,0.25f,1},{0,0,1}},1e-5f,behind));
}
TEST(Lab2Lighting, FresnelNormalIncidenceAndGrazing) {
    const Vec3 f0=fresnel0(Vec3(1.5f),Vec3(0));
    EXPECT_NEAR(f0.x,0.04f,1e-6f);
    EXPECT_EQ(schlick(f0,1).x,f0.x); EXPECT_EQ(schlick(f0,0).x,1.f);
}
TEST(Lab2Lighting, CookTorranceReciprocalFiniteAndHemisphericalEnergy) {
    Parameters p; p.eta=Vec3(0.6f,1.2f,1.7f);p.kappa=Vec3(3.4f,2.5f,1.9f);
    const Vec3 n{0,0,1},l=unit({0.3f,0.1f,1}),v=unit({-0.4f,0.2f,1});
    const auto a=cookTorrance(p,n,l,v), b=cookTorrance(p,n,v,l);
    EXPECT_NEAR(a.x,b.x,1e-5f); EXPECT_NEAR(a.y,b.y,1e-5f);
    EXPECT_EQ(cookTorrance(p,n,{0,0,-1},v).x,0.f);
    for(float roughness:{0.05f,0.1f,0.3f,0.6f,1.f}) {
        p.roughness=roughness;
        for(float z:{1.f,0.01f,1e-7f}) {
            const auto f=cookTorrance(p,n,unit({1,0,z}),unit({-1,0,z}));
            EXPECT_TRUE(std::isfinite(f.x)); EXPECT_GE(f.x,0.f);
        }
    }
    // Deterministic midpoint quadrature: integrate BRDF*cos(theta) over the hemisphere.
    for(float roughness:{0.2f,0.4f,0.8f}) for(float viewZ:{1.f,0.5f,0.1f}) {
        p.roughness=roughness; Vec3 integral(0), view=unit({std::sqrt(1-viewZ*viewZ),0,viewZ});
        const int nz=400,np=256;
        for(int iz=0;iz<nz;++iz) for(int ip=0;ip<np;++ip) {
            const float z=(iz+0.5f)/nz,phi=2*pi*(ip+0.5f)/np,r=std::sqrt(1-z*z);
            integral+=cookTorrance(p,n,{r*std::cos(phi),r*std::sin(phi),z},view)*z*(2*pi/(nz*np));
        }
        for(int c=0;c<3;++c) {EXPECT_GE(integral[c],0.f);EXPECT_LE(integral[c],1.01f);}
    }
}
TEST(Lab2Lighting, BvhMatchesBruteForceAndRespectsShadowLimit) {
    std::vector<Lab2::Triangle> triangles;
    for(int i=0;i<25;++i) {
        Lab2::Triangle t;float x=float(i%5)-2,y=float(i/5)-2;
        t.p[0]={x,y,0}; t.p[1]={x+0.9f,y,0};t.p[2]={x,y+0.9f,0}; triangles.push_back(t);
    }
    Bvh bvh(triangles);std::mt19937 rng(42);std::uniform_real_distribution<float> d(-3,3);
    for(int i=0;i<1000;++i) {
        Ray r{{d(rng),d(rng),2},{0,0,-1}};Hit a,b;bool brute=false;
        for(const auto& t:triangles) brute=intersectTriangle(t,r,1e-5f,a)||brute;
        const bool fast=bvh.intersect(r,b);EXPECT_EQ(fast,brute);
        if(fast) {EXPECT_NEAR(a.t,b.t,1e-6f);Hit limit;limit.t=1.f;EXPECT_FALSE(bvh.intersect(r,limit));}
    }
}
