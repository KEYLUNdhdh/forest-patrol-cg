#include "prediction_line.hpp"
#include <iostream>
#include <stdexcept>

using namespace fl;
namespace {
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
constexpr Color pink{.96f,.47f,.70f};
Mesh straight(float speed,int frequency) {
    std::vector<Vec3> samples;
    for(int i=1;i<=4*frequency;++i)samples.push_back({0,0,speed*i/frequency});
    return predictionLine({},samples.data(),samples.size(),pink);
}
float farthest(const Mesh& mesh) {
    float z=0;
    for(const auto& vertex:mesh.vertices)z=std::max(z,vertex.pos.z);
    return z;
}
bool paintedAt(const Mesh& mesh,float z) {
    for(std::size_t i=0;i<mesh.vertices.size();i+=3) {
        float low=mesh.vertices[i].pos.z,high=low;
        for(int j=1;j<3;++j) {
            low=std::min(low,mesh.vertices[i+j].pos.z);
            high=std::max(high,mesh.vertices[i+j].pos.z);
        }
        if(low<z&&z<high)return true;
    }
    return false;
}
void verify() {
    for(float speed:{.28f,1.12f,2.75f,5.5f}) {
        const auto mesh=straight(speed,120);
        check(farthest(mesh)>4*speed-.34f,"normal 120 Hz forecast was truncated as a loop");
        check(paintedAt(mesh,.25f)&&!paintedAt(mesh,.68f),"forecast lost its first dash or gap");
    }
    const auto lowRate=straight(1.12f,30),highRate=straight(1.12f,120);
    check(std::abs(farthest(lowRate)-farthest(highRate))<.001f,"sample rate changed forecast coverage");
    for(float z:{.25f,.68f,1.1f,1.5f,2.f,2.4f,3.f,3.8f})
        check(paintedAt(lowRate,z)==paintedAt(highRate,z),"sample rate changed dash spacing");
    const std::vector<Vec3> stopped(480,Vec3{});
    check(predictionLine({},stopped.data(),stopped.size(),pink).vertices.empty(),
          "stationary/captured rabbit has a fictitious forecast");
    std::vector<Vec3> loop;
    for(int i=1;i<=480;++i) {
        float a=2*pi*i/360;
        loop.push_back({std::sin(a),0,1-std::cos(a)});
    }
    const auto cut=predictionLine({},loop.data(),loop.size(),pink);
    const auto oneLoop=predictionLine({},loop.data(),360,pink);
    check(farthest(cut)>1.95f&&cut.vertices.size()==oneLoop.vertices.size(),
          "a genuine closed loop was not stopped");
}
}
int main(){try{verify();std::cout<<"PASS: slow/fast forecasts, full horizon, dash gaps, sample rates and stopped rabbit\n";}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
