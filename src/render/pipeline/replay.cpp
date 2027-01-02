#include "capture.hpp"
#include <string>
#include <fstream>
#include <iostream>

using namespace SimulatorSandbox;

namespace SimulatorSandbox::render {
void replayImage(const PanelCapture&,const GlobeCapture*,const char* shaders,const char* reference,uint32_t adapter);
}

int main(int argc,char** argv) try {
    if((argc==5 || argc==6) && (std::string(argv[1])=="--interface" || std::string(argv[1])=="--globe")) {
        std::ifstream in(argv[2],std::ios::binary);
        if(!in) throw std::runtime_error("Cannot open capture");
        const auto adapter=argc==6 ? uint32_t(std::stoul(argv[5])) : UINT32_MAX;
        if(std::string(argv[1])=="--globe") {
            const auto globe=render::readGlobe(in);
            render::replayImage(globe.panel,&globe,argv[3],argv[4],adapter);
        } else render::replayImage(render::readPanel(in),nullptr,argv[3],argv[4],adapter);
        return 0;
    }
    if(argc!=2) {std::cerr<<"Usage: render_replay FILE | (--interface | --globe) CAPTURE SHADERS LIVE_BGRA [GPU]\n";return 2;}
    std::ifstream input(argv[1]);
    if(!input) throw std::runtime_error("Cannot open render capture");
    while(auto frame=render::readFrame(input)) {
        std::cout<<"frame "<<frame->id<<" draws "<<frame->draws.size()<<" lights "<<frame->lights.size()
                 <<" mask-bytes "<<frame->camera.clusters.grid.bytes()<<'\n';
        for(const auto& d:frame->draws)
            std::cout<<"mesh "<<d.mesh.id.slot<<' '<<d.mesh.id.generation<<' '<<d.mesh.version.revision
                     <<" material "<<d.material.id.slot<<' '<<d.material.id.generation<<' '
                     <<d.material.version.revision<<'\n';
    }
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
