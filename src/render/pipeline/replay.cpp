#include "frame.hpp"
#include <fstream>
#include <iostream>

using namespace SimulatorSandbox;

int main(int argc,char** argv) try {
    if(argc!=2) {std::cerr<<"Usage: render_replay FILE\n";return 2;}
    std::ifstream input(argv[1]);
    if(!input) throw std::runtime_error("Cannot open render capture");
    while(auto frame=render::readFrame(input)) {
        std::cout<<"frame "<<frame->id<<" draws "<<frame->draws.size()<<" lights "<<frame->lights.size()
                 <<" mask-bytes "<<frame->camera.grid.bytes()<<'\n';
        for(const auto& d:frame->draws)
            std::cout<<"mesh "<<d.mesh.id.slot<<' '<<d.mesh.id.generation<<' '<<d.mesh.version.revision
                     <<" material "<<d.material.id.slot<<' '<<d.material.id.generation<<' '
                     <<d.material.version.revision<<'\n';
    }
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
