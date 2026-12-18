#include "gtest/gtest.h"
#include "../components/lab3_ray_tracing/include/Geometry.hpp"
#include <random>
namespace {
using namespace Lab3;
Primitive sphere(Vec3 p,float radius=1){Primitive s;s.kind=Kind::Sphere;s.p[0]=p;s.radius=Vec3(radius);return s;}
Primitive triangle(Vec3 a,Vec3 b,Vec3 c){Primitive p;p.p[0]=a;p.p[1]=b;p.p[2]=c;return p;}
TEST(Lab3Geometry,SphereOutsideInsideTangentAndEllipsoid) {
    auto p=sphere(Vec3(0));Hit h;
    ASSERT_TRUE(intersect(p,0,{{0,0,-3},{0,0,1}},1e-5f,h));EXPECT_FLOAT_EQ(h.t,2);
    h=Hit{};ASSERT_TRUE(intersect(p,0,{{0,0,0},{1,0,0}},1e-5f,h));EXPECT_FLOAT_EQ(h.t,1);
    h=Hit{};ASSERT_TRUE(intersect(p,0,{{1,0,-3},{0,0,1}},1e-5f,h));EXPECT_FLOAT_EQ(h.t,3);
    p.radius={2,1,0.5f};h=Hit{};ASSERT_TRUE(intersect(p,0,{{0,0,-3},{0,0,1}},1e-5f,h));EXPECT_FLOAT_EQ(h.t,2.5f);
}
TEST(Lab3Geometry,FiniteSkewPlaneAndParallelRay) {
    Primitive p;p.kind=Kind::Plane;p.p[0]={0,0,0};p.p[1]={2,0,0};p.p[2]={1,2,0};Hit h;
    ASSERT_TRUE(intersect(p,0,{{1.5f,1,-2},{0,0,1}},1e-5f,h));EXPECT_FLOAT_EQ(h.t,2);
    h=Hit{};EXPECT_FALSE(intersect(p,0,{{0,2,-2},{0,0,1}},1e-5f,h));
    EXPECT_FALSE(intersect(p,0,{{1,1,1},{1,0,0}},1e-5f,h));
}
TEST(Lab3Geometry,TriangleEdgesDegenerateAndNearest) {
    auto p=triangle({0,0,0},{2,0,0},{0,2,0});Hit h;
    ASSERT_TRUE(intersect(p,2,{{0.5f,0.5f,-2},{0,0,1}},1e-5f,h));EXPECT_FLOAT_EQ(h.t,2);
    EXPECT_FALSE(intersect(p,3,{{0.5f,0.5f,-2},{0,0,1}},1e-5f,h));
    EXPECT_TRUE(intersect(p,1,{{0.5f,0.5f,-2},{0,0,1}},1e-5f,h));EXPECT_EQ(h.id,1);
    h=Hit{};EXPECT_TRUE(intersect(p,0,{{1,1,-2},{0,0,1}},1e-5f,h));
    h=Hit{};EXPECT_FALSE(intersect(triangle({0,0,0},{1,0,0},{2,0,0}),0,{{0,0,-2},{0,0,1}},1e-5f,h));
}
TEST(Lab3Optics,SnellFresnelAndTotalInternalReflection) {
    auto r=refract({0,-1,0},{0,1,0},1,1.5f);ASSERT_TRUE(r.transmitted);EXPECT_NEAR(r.fresnel,0.04,1e-6);EXPECT_FLOAT_EQ(r.direction.y,-1);
    r=refract(unit({0.5f,-0.8660254f,0}),{0,1,0},1,1.5f);ASSERT_TRUE(r.transmitted);EXPECT_NEAR(r.direction.x,1.f/3,1e-6);
    auto back=refract(-r.direction,{0,-1,0},1.5f,1);ASSERT_TRUE(back.transmitted);EXPECT_NEAR(back.direction.x,-0.5f,1e-6);
    r=refract(unit({0.8660254f,-0.5f,0}),{0,1,0},1.5f,1);EXPECT_FALSE(r.transmitted);EXPECT_EQ(r.fresnel,1);
    auto reflected=glm::reflect(unit(Vec3(1,-1,0)),Vec3(0,1,0));EXPECT_NEAR(reflected.y,0.70710678f,1e-6);
}
TEST(Lab3Optics,OriginOffsetsEnterAndExitClosedSphere) {
    auto p=sphere({0,0,0});Hit h;Ray r=spawn({0,0,-1},{0,0,-1},{0,0,1});
    ASSERT_TRUE(intersect(p,0,r,1e-5f,h));EXPECT_GT(h.t,1.99f);
    r=spawn({0,0,-1},{0,0,-1},{0,0,-1});h=Hit{};EXPECT_FALSE(intersect(p,0,r,1e-5f,h));
}
TEST(Lab3KDTree,RandomizedNearestAndFiniteShadowMatchBruteForce) {
    std::mt19937 rng(2414006);std::uniform_real_distribution<float> d(-5,5);
    std::vector<Primitive> p;
    for(int i=0;i<100;++i) p.push_back(sphere({d(rng),d(rng),d(rng)},0.15f+0.08f*std::abs(d(rng))));
    for(int i=0;i<100;++i) {Vec3 a{d(rng),d(rng),d(rng)};p.push_back(triangle(a,a+Vec3(0.6f,0.2f,0),a+Vec3(0,0.8f,0.3f)));}
    p.push_back(triangle({-6,-6,0},{6,-6,0},{0,6,0}));
    Primitive plane;plane.kind=Kind::Plane;plane.p[0]={-5,-5,4};plane.p[1]={10,0,0};plane.p[2]={0,10,0};p.push_back(plane);
    KDTree tree(p);ASSERT_GT(tree.nodeCount(),1);Stats brute,kd;
    for(int i=0;i<10000;++i) {
        Ray r{{d(rng)*2,d(rng)*2,d(rng)*2},unit({d(rng),d(rng),d(rng)})};Hit a,b;
        bool aa=tree.query(r,a,brute,false),bb=tree.query(r,b,kd,true);ASSERT_EQ(aa,bb)<<i;
        if(aa){EXPECT_EQ(a.id,b.id)<<i;EXPECT_FLOAT_EQ(a.t,b.t)<<i;}
        a=Hit{};b=Hit{};a.t=b.t=0.1f+std::abs(d(rng));
        EXPECT_EQ(tree.query(r,a,brute,false,true),tree.query(r,b,kd,true,true))<<i;
    }
    EXPECT_LT(kd.primitiveTests,brute.primitiveTests/3);
}
TEST(Lab3KDTree,BoundaryRaysOverlapsAndEmptyTree) {
    std::vector<Primitive> empty;KDTree e(empty);Hit h;Stats stats;EXPECT_FALSE(e.query({{0,0,0},{1,0,0}},h,stats,true));
    std::vector<Primitive> p;
    for(int x=-4;x<=4;++x) for(int z=0;z<5;++z) p.push_back(sphere({float(x),0,float(z)*2},0.6f));
    p.push_back(triangle({-10,-2,1},{10,-2,7},{0,2,4}));KDTree tree(p);ASSERT_GT(tree.nodeCount(),1);
    for(float x:{-4.f,-2.f,0.f,2.f,4.f}) for(Vec3 dir:{Vec3(0,0,1),Vec3(1,0,0),Vec3(0,1,0),unit(Vec3(1,0,1))}) {
        Hit a,b;Ray ray{{x,0,-2},dir};EXPECT_EQ(tree.query(ray,a,stats,false),tree.query(ray,b,stats,true));EXPECT_EQ(a.id,b.id);EXPECT_EQ(a.t,b.t);
    }
    h=Hit{};h.t=0.5f;EXPECT_FALSE(tree.query({{0,0,-2},{0,0,1}},h,stats,true,true));
    h=Hit{};h.t=2;EXPECT_TRUE(tree.query({{0,0,-2},{0,0,1}},h,stats,true,true));
}
}
