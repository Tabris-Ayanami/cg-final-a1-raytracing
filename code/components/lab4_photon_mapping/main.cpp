// Diffuse Cornell-box photon-map experiment. Geometry comes from Lab 3;
// photon transport, balanced point KD tree and visualization are implemented here.
#include "Geometry.hpp"
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
using V=glm::dvec3;
constexpr double pi=3.14159265358979323846;
struct RNG {
    std::mt19937 engine;
    explicit RNG(unsigned seed):engine(seed){}
    double uniform(){return (double(engine())+0.5)/4294967296.0;}
    V cosine(V n){
        double u=uniform(),a=2*pi*uniform(),r=std::sqrt(u);
        V t=glm::normalize(glm::cross(std::abs(n.y)<0.9?V(0,1,0):V(1,0,0),n));
        return t*(r*std::cos(a))+glm::cross(n,t)*(r*std::sin(a))+n*std::sqrt(1-u);
    }
};
struct Surface {Lab3::Primitive p;V rho;};
struct Hit {V p,n;size_t id;};
struct Scene {
    std::vector<Surface> surfaces;
    void quad(V o,V u,V v,V rho){Lab3::Primitive p;p.kind=Lab3::Kind::Plane;p.p[0]=o;p.p[1]=u;p.p[2]=v;surfaces.push_back({p,rho});}
    void box(V a,V b,V rho){
        double x=b.x-a.x,y=b.y-a.y,z=b.z-a.z;
        quad(a,V(x,0,0),V(0,y,0),rho);quad(V(a.x,a.y,b.z),V(0,y,0),V(x,0,0),rho);
        quad(a,V(0,y,0),V(0,0,z),rho);quad(V(b.x,a.y,a.z),V(0,0,z),V(0,y,0),rho);
        quad(V(a.x,b.y,a.z),V(x,0,0),V(0,0,z),rho);
    }
    Scene(){
        // Open front z=2; camera outside the aperture. Two diffuse opaque blocks.
        quad(V(-1,0,0),V(0,0,2),V(2,0,0),V(.75));
        quad(V(-1,2,0),V(2,0,0),V(0,0,2),V(.75));
        quad(V(-1,0,0),V(2,0,0),V(0,2,0),V(.75));
        quad(V(-1,0,0),V(0,2,0),V(0,0,2),V(.75,.15,.15));
        quad(V(1,0,0),V(0,0,2),V(0,2,0),V(.15,.75,.15));
        box(V(-.7,0,.65),V(-.1,.6,1.25),V(.75));
        box(V(.25,0,.25),V(.78,1.15,.85),V(.75));
    }
    bool hit(V o,V d,Hit& out)const{
        Lab3::Hit h;Lab3::Ray r{NRenderer::Vec3(o),NRenderer::Vec3(d)};
        for(size_t i=0;i<surfaces.size();++i)Lab3::intersect(surfaces[i].p,i,r,1e-5f,h);
        if(h.id==size_t(-1))return false;
        V n=h.geometric;if(glm::dot(n,d)>0)n=-n;
        out={o+double(h.t)*d,n,h.id};return true;
    }
};
struct Photon {V p,incoming,power;size_t surface;unsigned bounce;};
struct Budget {V emitted{0},absorbed{0},escaped{0},residual{0},first{0},stored{0};size_t firstCount=0;};
struct Map {
    std::vector<Photon> photons;
    Budget budget;
    void trace(const Scene& s,size_t count,unsigned seed,unsigned maxDepth=64){
        RNG rng(seed);const V packet=V(100.0/double(count));
        photons.reserve(count*3);
        for(size_t i=0;i<count;++i){
            V power=packet;budget.emitted+=power;
            V o(-.25+.5*rng.uniform(),1.999, .75+.5*rng.uniform()),d=rng.cosine(V(0,-1,0));
            unsigned depth=0;
            for(;depth<maxDepth;++depth){
                Hit h;
                if(!s.hit(o,d,h)){budget.escaped+=power;power=V(0);break;}
                photons.push_back({h.p,d,power,h.id,depth});budget.stored+=power;
                if(depth==0){budget.first+=power;++budget.firstCount;}
                // Correlated per-channel analog roulette: each channel survives
                // with probability rho_c and keeps its packet flux. E[next]=rho*power.
                // Lost channels are physical absorption, NOT numerical cutoff loss.
                double u=rng.uniform();V next=power;
                for(int c=0;c<3;++c)if(u>=s.surfaces[h.id].rho[c])next[c]=0;
                budget.absorbed+=power-next;power=next;
                if(glm::dot(power,power)==0)break;
                o=h.p+1e-4*h.n;d=rng.cosine(h.n);
            }
            if(depth==maxDepth)budget.residual+=power;
        }
    }
};
struct PhotonTree {
    const std::vector<Photon>& photons;
    struct Node{size_t id;int axis,left=-1,right=-1;};
    std::vector<Node> nodes;int root=-1;
    int build(std::vector<size_t>& ids,size_t a,size_t b,int depth){
        if(a==b)return -1;size_t mid=(a+b)/2;int axis=depth%3;
        std::nth_element(ids.begin()+a,ids.begin()+mid,ids.begin()+b,[&](size_t x,size_t y){return photons[x].p[axis]<photons[y].p[axis];});
        int i=int(nodes.size());nodes.push_back({ids[mid],axis});
        int l=build(ids,a,mid,depth+1),r=build(ids,mid+1,b,depth+1);nodes[i].left=l;nodes[i].right=r;return i;
    }
    explicit PhotonTree(const std::vector<Photon>& p):photons(p){
        nodes.reserve(p.size());std::vector<size_t> ids(p.size());std::iota(ids.begin(),ids.end(),size_t(0));root=build(ids,0,ids.size(),0);
    }
    void visit(int i,V x,size_t surface,double r2,V& sum,size_t& count)const{
        if(i<0)return;const auto& n=nodes[i];const auto& p=photons[n.id];V diff=p.p-x;
        if(p.surface==surface&&glm::dot(diff,diff)<=r2){sum+=p.power;++count;}
        double a=x[n.axis]-p.p[n.axis];
        visit(a<0?n.left:n.right,x,surface,r2,sum,count);
        if(a*a<=r2)visit(a<0?n.right:n.left,x,surface,r2,sum,count);
    }
    V query(V x,size_t surface,double radius,size_t& count)const{V sum(0);count=0;visit(root,x,surface,radius*radius,sum,count);return sum;}
};
V display(V c){for(int k=0;k<3;++k)c[k]=std::pow(std::max(0.0,c[k])/(1+std::max(0.0,c[k])),1/2.2);return c;}
void ppm(const std::filesystem::path& path,const std::vector<V>& pixels,int w){
    std::ofstream f(path,std::ios::binary);f<<"P6\n"<<w<<" "<<w<<"\n255\n";
    for(V c:pixels)for(int k=0;k<3;++k){unsigned char b=static_cast<unsigned char>(255*std::clamp(c[k],0.,1.)+.5);f.write(reinterpret_cast<char*>(&b),1);}if(!f)throw std::runtime_error("Image write failed");
}
struct Camera{
    V o{0,1,4.4},f=glm::normalize(V(0,-.04,-1)),r=glm::normalize(glm::cross(f,V(0,1,0))),u=glm::cross(r,f);double half=.44;
    V ray(double x,double y,int w)const{return glm::normalize(f+half*((2*x/w-1)*r+(1-2*y/w)*u));}
};
void visualize(const Scene& scene,const Map& map,const PhotonTree& tree,const std::filesystem::path& dir,size_t n){
    const int w=480;Camera camera;std::vector<V> density(w*w),points(w*w,V(.025));
    for(int y=0;y<w;++y)for(int x=0;x<w;++x){
        Hit h;if(!scene.hit(camera.o,camera.ray(x+.5,y+.5,w),h))continue;
        size_t count;V flux=tree.query(h.p,h.id,.075,count);
        density[y*w+x]=display(scene.surfaces[h.id].rho*flux/(pi*pi*.075*.075)*.18);
        points[y*w+x]=V(.055);
    }
    for(const auto& p:map.photons){
        V d=p.p-camera.o;double z=glm::dot(d,camera.f);if(z<=0)continue;
        int x=int((glm::dot(d,camera.r)/(z*camera.half)+1)*w*.5),y=int((1-glm::dot(d,camera.u)/(z*camera.half))*w*.5);
        if(x<0||x>=w||y<0||y>=w)continue;
        Hit h;if(!scene.hit(camera.o,glm::normalize(d),h)||h.id!=p.surface||glm::length(h.p-p.p)>.003)continue;
        // Each visible record is a point. Hue uses incoming RGB and receiving rho;
        // point brightness is fixed for visibility and is not an energy estimator.
        V c=p.power*scene.surfaces[p.surface].rho;double m=std::max({c.x,c.y,c.z});
        if(m>0)points[y*w+x]=glm::max(points[y*w+x],V(.18)+.82*c/m);
    }
    ppm(dir/("density_"+std::to_string(n)+".ppm"),density,w);
    ppm(dir/("points_"+std::to_string(n)+".ppm"),points,w);
    std::ofstream f(dir/("photons_"+std::to_string(n)+".csv"));f<<"x,y,z,dx,dy,dz,power_r,power_g,power_b,surface,bounce\n"<<std::setprecision(15);
    for(const auto& p:map.photons)f<<p.p.x<<','<<p.p.y<<','<<p.p.z<<','<<p.incoming.x<<','<<p.incoming.y<<','<<p.incoming.z<<','<<p.power.x<<','<<p.power.y<<','<<p.power.z<<','<<p.surface<<','<<p.bounce<<'\n';
}
void require(bool test,const char* message){if(!test)throw std::runtime_error(message);}
void selftest(const Scene& scene){
    RNG rng(991);double z=0;V sum(0);const int samples=200000;
    V rho(.75,.15,.4);V survived(0);
    for(int i=0;i<samples;++i){V d=rng.cosine(V(0,1,0));require(std::abs(glm::length(d)-1)<1e-12&&d.y>=0,"Invalid cosine sample");z+=d.y;double u=rng.uniform();for(int c=0;c<3;++c)survived[c]+=u<rho[c]?1:0;}
    require(std::abs(z/samples-2./3)<.003,"Cosine distribution mean failed");
    for(int c=0;c<3;++c)require(std::abs(survived[c]/samples-rho[c])<.004,"Roulette expectation failed");
    Map map;map.trace(scene,5000,77);PhotonTree tree(map.photons);
    double maxError=0;
    for(int i=0;i<300;++i){const auto& p=map.photons[rng.engine()%map.photons.size()];double radius=.02+.25*rng.uniform();size_t n=0,bn=0;V a=tree.query(p.p,p.surface,radius,n),b(0);
        for(const auto& q:map.photons){V d=q.p-p.p;if(q.surface==p.surface&&glm::dot(d,d)<=radius*radius){b+=q.power;++bn;}}
        require(n==bn,"KD query count differs from brute force");maxError=std::max(maxError,glm::length(a-b));require(glm::length(a-b)<1e-9,"KD flux differs from brute force");
    }
    Map cut;cut.trace(scene,1000,77,1);
    require(glm::length(cut.budget.residual)>0,"Depth limit not exercised");
    require(glm::length(cut.budget.emitted-cut.budget.absorbed-cut.budget.escaped-cut.budget.residual)<1e-9,"Residual bookkeeping failed");
    Hit h;require(scene.hit(V(0,1,1.8),V(0,-1,0),h)&&std::abs(h.p.y)<1e-5,"Floor intersection failed");
    require(!scene.hit(V(0,1,1.8),V(0,0,1),h),"Front aperture must be open");
    Scene black=scene;for(auto& surface:black.surfaces)surface.rho=V(0);
    Map blackMap;blackMap.trace(black,1000,99);
    require(blackMap.photons.size()==blackMap.budget.firstCount,"Black scene must stop at first surface");
    require(glm::length(blackMap.budget.absorbed-blackMap.budget.first)<1e-10,"Black surface must absorb incident flux");
    Scene white=scene;for(auto& surface:white.surfaces)surface.rho=V(1);
    Map whiteMap;whiteMap.trace(white,1000,99,3);
    require(glm::length(whiteMap.budget.absorbed)==0,"Unit albedo must not absorb");
    require(glm::length(whiteMap.budget.emitted-whiteMap.budget.escaped-whiteMap.budget.residual)<1e-9,"White scene budget failed");
    std::vector<Photon> empty;PhotonTree emptyTree(empty);size_t emptyCount=1;
    require(glm::length(emptyTree.query(V(0),0,1,emptyCount))==0&&emptyCount==0,"Empty KD tree failed");
    std::cout<<std::setprecision(12)<<"PASS cosine_mean="<<z/samples<<" roulette_rates="<<survived.x/samples<<','<<survived.y/samples<<','<<survived.z/samples<<" kd_queries=300 kd_max_flux_error="<<maxError<<" depth_budget=PASS geometry=PASS\n";
}
int main(int argc,char** argv){try{
    Scene scene;if(argc==2&&std::string(argv[1])=="--test"){selftest(scene);return 0;}
    if(argc<2){std::cerr<<"Usage: Lab4PhotonMap output-directory [seed=20261113] [images=1]\n";return 2;}
    const std::filesystem::path output(argv[1]);std::filesystem::create_directories(output);
    unsigned seed=argc>2?unsigned(std::stoul(argv[2])):20261113;bool images=argc<4||std::stoi(argv[3])!=0;
    std::ofstream csv(output/"metrics.csv");csv<<"N,seed,stored,channel,emitted,first_hit,absorbed,escaped,residual,balance_relative,stored_flux,trace_ms,kd_build_ms\n"<<std::setprecision(15);
    for(size_t n:{10000,30000,50000,100000}){
        auto a=std::chrono::steady_clock::now();Map map;map.trace(scene,n,seed);auto b=std::chrono::steady_clock::now();PhotonTree tree(map.photons);auto c=std::chrono::steady_clock::now();
        double trace=std::chrono::duration<double,std::milli>(b-a).count(),build=std::chrono::duration<double,std::milli>(c-b).count();const auto& e=map.budget;
        for(int k=0;k<3;++k){double error=std::abs(e.emitted[k]-e.absorbed[k]-e.escaped[k]-e.residual[k])/e.emitted[k];require(error<1e-9,"Energy conservation failed");
            csv<<n<<','<<seed<<','<<map.photons.size()<<','<<"RGB"[k]<<','<<e.emitted[k]<<','<<e.first[k]<<','<<e.absorbed[k]<<','<<e.escaped[k]<<','<<e.residual[k]<<','<<error<<','<<e.stored[k]<<','<<trace<<','<<build<<'\n';}
        if(images)visualize(scene,map,tree,output,n);
        std::cout<<"N="<<n<<" stored="<<map.photons.size()<<" trace_ms="<<trace<<" kd_ms="<<build<<'\n';
    }
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
