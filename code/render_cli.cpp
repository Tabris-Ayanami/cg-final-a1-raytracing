// Reproducible batch runner using the same importers and plugin API as the GUI.
#include "glad/glad.h"
#include "glfw3.h"
#include <Windows.h>
#include "asset/SceneBuilder.hpp"
#include "importer/ScnImporter.hpp"
#include "importer/ObjImporter.hpp"
#include "component/RenderComponent.hpp"
#include "server/Server.hpp"
#include <filesystem>
#include <fstream>
#include <chrono>
#include <cmath>
#include <cstring>
#include <vector>

using namespace NRenderer;
int main(int argc,char** argv) {
    try {
        if (!glfwInit()) throw std::runtime_error("GLFW initialization failed");
        glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
        glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
        auto window=glfwCreateWindow(64,64,"Experiment 1 verification",nullptr,nullptr);
        if(!window) throw std::runtime_error("OpenGL 3.3 context unavailable");
        glfwMakeContextCurrent(window);
        if(!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) throw std::runtime_error("GLAD initialization failed");
        std::cout<<"OpenGL: "<<glGetString(GL_VERSION)<<"\nGPU: "<<glGetString(GL_RENDERER)<<"\n";
        for(const auto& entry:std::filesystem::directory_iterator("components"))
            if(entry.path().extension()==".dll" && !LoadLibraryW(entry.path().c_str()))
                throw std::runtime_error("Cannot load renderer DLL");
        for(const auto& info:getServer().componentFactory.getComponentsInfo("Render"))
            std::cout<<"Plugin: "<<info.name<<"\n";
        if(argc==2 && std::string(argv[1])=="--probe") return 0;
        if(argc<7) {
            std::cerr<<"Usage: RenderCLI scene.scn Renderer output.ppm width samples depth [red|zoom] [--obj model.obj] [--material name] [--eye x y z] [--look x y z] [--fov degrees] [--ambient r g b] [--linear output.pfm] [--repeat count]\n";
            return 2;
        }
        Asset asset;
        ScnImporter importer;
        if(!importer.import(asset,argv[1])) throw std::runtime_error(importer.getErrorInfo());
        RenderSettings options;
        options.width=options.height=std::stoul(argv[4]);
        options.samplesPerPixel=std::stoul(argv[5]);
        options.depth=std::stoul(argv[6]);
        if(!options.width || !options.samplesPerPixel || !options.depth) throw std::runtime_error("Parameters must be positive");
        Camera camera;
        AmbientSettings ambient;
        std::string meshMaterial,linearPath;
        Vec3 meshScale{1},meshTranslation{0};
        bool transformMeshes=false;
        unsigned repeats=1;
        auto number=[&](int& i) { if(++i>=argc) throw std::runtime_error("Missing option value"); return std::stof(argv[i]); };
        auto vectorValue=[&](int& i) { const float x=number(i),y=number(i),z=number(i); return Vec3{x,y,z}; };
        for(int i=7;i<argc;++i) {
            const std::string flag=argv[i];
            if(flag=="red" || flag=="zoom") continue;
            if(flag=="--obj") {
                if(++i>=argc) throw std::runtime_error("Missing OBJ path");
                ObjImporter obj;
                if(!obj.import(asset,argv[i])) throw std::runtime_error(obj.getErrorInfo());
            } else if(flag=="--material") {
                if(++i>=argc) throw std::runtime_error("Missing material name"); meshMaterial=argv[i];
            } else if(flag=="--eye") camera.position=vectorValue(i);
            else if(flag=="--mesh-scale") { meshScale=vectorValue(i); transformMeshes=true; }
            else if(flag=="--mesh-translate") { meshTranslation=vectorValue(i); transformMeshes=true; }
            else if(flag=="--look") camera.lookAt=vectorValue(i);
            else if(flag=="--up") camera.up=vectorValue(i);
            else if(flag=="--fov") camera.fov=number(i);
            else if(flag=="--ambient") ambient.ambient=vectorValue(i);
            else if(flag=="--linear") {
                if(++i>=argc) throw std::runtime_error("Missing PFM path"); linearPath=argv[i];
            } else if(flag=="--repeat") {
                const float r=number(i);
                if(r<1 || r>10 || std::floor(r)!=r) throw std::runtime_error("Repeat count must be 1..10"); repeats=unsigned(r);
            } else throw std::runtime_error("Unknown option: "+flag);
        }
        if(!meshMaterial.empty()) {
            Handle selected;
            for(size_t i=0;i<asset.materialItems.size();++i) if(asset.materialItems[i].name==meshMaterial) selected.setIndex(unsigned(i));
            if(!selected.valid()) throw std::runtime_error("Material not found: "+meshMaterial);
            for(auto& mesh:asset.meshes) mesh->material=selected;
        }
        if(transformMeshes) for(const auto& node:asset.nodeItems) if(node.node->type==Node::Type::MESH) {
            auto& model=*asset.modelItems.at(node.node->model).model;
            model.scale=meshScale;model.translation=meshTranslation;
        }
        if(argc>7 && std::string(argv[7])=="red") {
            Handle red;
            for(size_t i=0;i<asset.materialItems.size();++i)
                if(asset.materialItems[i].name=="Red") red.setIndex(unsigned(i));
            if(!red.valid() || asset.spheres.empty() || asset.pointLights.empty()) throw std::runtime_error("Red variant requires sphere, Red material and point light");
            asset.spheres[0]->material=red;
            asset.pointLights[0]->intensity={2.48f,2.48f,2.48f};
        }
        if(argc>7 && std::string(argv[7])=="zoom") {
            camera.position={0,-100,500}; camera.lookAt={-100,-228,1100}; camera.fov=25;
        }
        SceneBuilder builder(asset,options,ambient,camera);
        auto scene=builder.build();
        if(!scene) throw std::runtime_error("Scene build failed");
        scene->renderOption.linearOutputPath=linearPath;
        auto renderer=getServer().componentFactory.createComponent<RenderComponent>("Render",argv[2]);
        if(!renderer) throw std::runtime_error("Unknown renderer");
        const auto start=std::chrono::steady_clock::now();
        renderer->exec([]{},[]{},scene);
        if(repeats>1) {
            const auto* first=getServer().screen.getPixels();
            const std::vector<RGBA> reference(first,first+size_t(options.width)*options.height);
            const auto positions=scene->meshBuffer.empty()?std::vector<Vec3>{}:scene->meshBuffer[0].positions;
            for(unsigned r=1;r<repeats;++r) {
                renderer->exec([]{},[]{},scene);
                if(std::memcmp(reference.data(),getServer().screen.getPixels(),reference.size()*sizeof(RGBA)))
                    throw std::runtime_error("Repeated render changed pixels");
                if(!positions.empty() && std::memcmp(positions.data(),scene->meshBuffer[0].positions.data(),positions.size()*sizeof(Vec3)))
                    throw std::runtime_error("Renderer mutated source mesh");
            }
            std::cout<<"REPEAT identical_pixels_and_source_mesh count="<<repeats<<"\n";
        }
        const double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        auto& screen=getServer().screen;
        const unsigned w=screen.getWidth(),h=screen.getHeight();
        if(w!=options.width || h!=options.height) throw std::runtime_error("Unexpected image dimensions");
        std::ofstream out(argv[3],std::ios::binary);
        if(!out) throw std::runtime_error("Cannot open output image");
        out<<"P6\n"<<w<<" "<<h<<"\n255\n";
        const auto* pixels=screen.getPixels();
        size_t nonblack=0;
        for(size_t i=0;i<size_t(w)*h;++i) {
            if(!std::isfinite(pixels[i].r)||!std::isfinite(pixels[i].g)||!std::isfinite(pixels[i].b)) throw std::runtime_error("Nonfinite pixel");
            if(pixels[i].r+pixels[i].g+pixels[i].b>0.001f) ++nonblack;
            const auto c=RGB2RGBi(Vec3(pixels[i]));
            out.write(reinterpret_cast<const char*>(&c),3);
        }
        out.close();
        std::cout<<"RESULT renderer="<<argv[2]<<" width="<<w<<" height="<<h<<" samples="<<options.samplesPerPixel<<" depth="<<options.depth
                 <<" seconds="<<seconds<<" nonblack="<<nonblack<<" output="<<argv[3]<<"\n";
        if(!nonblack) throw std::runtime_error("Image is entirely black");
        renderer.reset();
        asset.clearModel();
        glfwDestroyWindow(window); glfwTerminate();
        // Keep plugin modules loaded until process exit: the factory owns their callbacks.
        return 0;
    } catch(const std::exception& e) { std::cerr<<"ERROR: "<<e.what()<<"\n"; return 1; }
}
