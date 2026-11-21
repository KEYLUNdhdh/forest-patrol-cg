#include "composition.hpp"
#include <cstdlib>
#include <iostream>
#include <stdexcept>
using namespace fl;
namespace {
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
float ndcExtent(Vec3 center,Vec3 half,const Framing& f,float aspect) {
    const auto v=lookAt(f.eye,f.look,{0,1,0});
    float result=0,tanY=halfFovTangent(aspect);
    for (int i=0;i<8;++i) {
        auto q=transformPoint(v,center+Vec3{i&1?half.x:-half.x,i&2?half.y:-half.y,i&4?half.z:-half.z});
        if(q.z>=-.04f)return 100;
        result=std::max(result,std::max(std::abs(q.x)/(aspect*tanY),std::abs(q.y)/tanY)/-q.z);
    }
    return result;
}
void drive(const Mesh& terrain,const std::vector<TreeRange>& trees,float aspect,Mode mode,int ticks,bool shoulder=false){
    Motion m;m.setMode(mode);Composition camera;OrbitInput orbit{7.35f,.23f,.86f,false};
    orbit.shoulder=shoulder;if(shoulder)orbit.elevation=.34f;
    float worst=0,step=0;int blocked=0,run=0,longest=0;Framing prev{};
    for(int i=0;i<ticks;++i){
        if(i)m.update(1.f/60,{});
        camera.update(m,1,orbit,aspect,1.f/60,terrain,trees);
        const auto& f=camera.frame();
        if(i)step=std::max(step,length(f.eye-prev.eye));
        for(int actor=0;actor<2;++actor){
            Vec3 center=actor?m.rabbit.position+Vec3{0,.40f,0}:m.robot.position+Vec3{0,1,0};
            Vec3 half=actor?Vec3{.55f,.45f,.55f}:Vec3{.69f,1.07f,.69f};
            worst=std::max(worst,ndcExtent(center,half,f,aspect));
        }
        bool isBlocked=false;
        for(Vec3 center:{m.rabbit.position+Vec3{0,.4f,0},m.robot.position+Vec3{0,1,0}})
            isBlocked|=length(clearCamera(terrain,trees,center,f.eye)-f.eye)>.1f;
        blocked+=isBlocked;run=isBlocked?run+1:0;longest=std::max(longest,run);
        prev=f;
    }
    std::cout<<(mode==Mode::Chase?"chase":"patrol")<<(shoulder?" shoulder":" side")<<" aspect="<<aspect<<" frames="<<ticks
             <<" maxNDC="<<worst<<" maxEyeStep="<<step<<" blocked="<<blocked<<" longest="<<longest<<std::endl;
    require(worst<=1,"a character's bounding box leaves the viewport");
    require(step<.8f,"camera jumped in one 60 Hz frame");
    require(longest<20,"sustained tree occlusion");
}

void forcedObstruction() {
    Motion m;m.setMode(Mode::Chase);
    Mesh mesh;std::vector<TreeRange> ranges;
    Composition base;OrbitInput orbit{7.35f,.23f,.86f,false};
    base.update(m,1,orbit,1.6f,0,mesh,ranges);
    const auto start=base.frame();
    // Plant a trunk exactly across the original rabbit sightline.
    const Vec3 bunny=m.rabbit.position+Vec3{0,.4f,0}, robot=m.robot.position+Vec3{0,1,0};
    const Vec3 center=bunny+(start.eye-bunny)*.60f;
    const Vec3 half={.39f,3.f,.39f};
    addBox(mesh,center,half*2,{.3f,.2f,.1f});
    ranges.push_back({0,mesh.vertices.size(),center-half,center+half});
    require(length(clearCamera(mesh,ranges,bunny,start.eye)-start.eye)>1.f,"obstruction fixture missed the bunny");
    float largestStep=0;auto last=start;int clearTail=0;
    for(int i=0;i<120;++i){
        base.update(m,1,orbit,1.6f,1.f/60,mesh,ranges);
        const auto f=base.frame();
        bool clear=true;
        for(Vec3 target:{bunny,robot})clear&=length(clearCamera(mesh,ranges,target,f.eye)-f.eye)<.1f;
        clearTail=clear?clearTail+1:0;
        largestStep=std::max(largestStep,length(f.eye-last.eye));last=f;
    }
    require(clearTail>=60&&largestStep<.5f,"camera failed to settle smoothly around a trunk");
    const auto autoHeading=base.heading();
    orbit.userHeading=true;orbit.heading=autoHeading+.55f;
    for(int i=0;i<120;++i)base.update(m,1,orbit,1.6f,1.f/60,mesh,{});
    require(std::abs(std::remainder(base.heading()-orbit.heading,2*pi))<.01f,"mouse heading was overridden");
    std::cout<<"forced obstruction: clear for last "<<clearTail<<" frames, maxEyeStep="<<largestStep<<std::endl;
}
}
int main() {
    try {
        Motion initial;std::vector<TreeRange> trees;auto terrain=buildForest(initial.path.samples(),3,2026,&trees);
        for(float aspect:{1.6f,.60f,3.125f}) {
            drive(terrain,trees,aspect,Mode::Chase,420);
            drive(terrain,trees,aspect,Mode::Patrol,1950);
            drive(terrain,trees,aspect,Mode::Chase,420,true);
        }
        forcedObstruction();
        return 0;
    } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
