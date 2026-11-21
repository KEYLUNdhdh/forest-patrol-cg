#include "composition.hpp"
#include "motion.hpp"
#include "lens_controls.hpp"
#include <cstdlib>
#include <iostream>
#include <stdexcept>
using namespace fl;
namespace {
CameraSubjects poses(const Motion& m,float turn=0){return {m.robot.position,m.rabbit.position,m.robot.yaw+turn,1};}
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
        camera.update(poses(m),orbit,aspect,1.f/60,terrain,trees);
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
    base.update(poses(m),orbit,1.6f,0,mesh,ranges);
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
        base.update(poses(m),orbit,1.6f,1.f/60,mesh,ranges);
        const auto f=base.frame();
        bool clear=true;
        for(Vec3 target:{bunny,robot})clear&=length(clearCamera(mesh,ranges,target,f.eye)-f.eye)<.1f;
        clearTail=clear?clearTail+1:0;
        largestStep=std::max(largestStep,length(f.eye-last.eye));last=f;
    }
    require(clearTail>=60&&largestStep<.5f,"camera failed to settle smoothly around a trunk");
    const auto autoHeading=base.heading();
    orbit.userHeading=true;orbit.heading=autoHeading+.55f;
    for(int i=0;i<120;++i)base.update(poses(m),orbit,1.6f,1.f/60,mesh,{});
    require(std::abs(std::remainder(base.heading()-orbit.heading,2*pi))<.01f,"mouse heading was overridden");
    std::cout<<"forced obstruction: clear for last "<<clearTail<<" frames, maxEyeStep="<<largestStep<<std::endl;
}

void motionModeMustNotSelectSubjects(){
    Motion m;
    m.robot.position={0,0,0};m.rabbit.position={16,0,2};m.robot.yaw=.9f;
    for(bool shoulder:{false,true}){
        OrbitInput o;o.shoulder=shoulder;
        Composition reference;
        m.mode=Mode::Patrol;reference.update(poses(m),o,1.6f,0,{},{});
        for(Mode mode:{Mode::Manual,Mode::Chase}){
            m.mode=mode;Composition actual;actual.update(poses(m),o,1.6f,0,{},{});
            require(length(actual.frame().look-reference.frame().look)<.001f &&
                    length(actual.frame().eye-reference.frame().eye)<.001f,
                    "same actors and same lens produce different framing in manual mode");
        }
    }
}

void checkPair(const CameraSubjects& s,const Framing& f,float aspect){
    const float d=compositionFarPlane(f,s);
    for(auto box:{std::pair<Vec3,Vec3>{s.robotFeet+Vec3{0,s.scale,0},Vec3{.69f,1.07f,.69f}*s.scale},
                  std::pair<Vec3,Vec3>{s.rabbitFeet+Vec3{0,.4f,0},{.55f,.45f,.55f}}}){
        require(ndcExtent(box.first,box.second,f,aspect)<=.999f,"actor left viewport under manual input");
        const Vec3 axis=normalize(f.look-f.eye);
        require(dot(box.first-f.eye,axis)+dot(box.second,{std::abs(axis.x),std::abs(axis.y),std::abs(axis.z)})<d,
                "far clip plane cut off an actor");
    }
}
void manualJourney(const Mesh& terrain,const std::vector<TreeRange>& trees,float aspect){
    Motion m;m.setMode(Mode::Manual);LensControls lens(View::Scene);Composition cam;
    float prevGap=length(m.robot.position-m.rabbit.position),maxGap=prevGap,minAfter=100,travel=0;
    for(int i=0;i<1200;++i){
        const auto old=m.robot.position;
        const float s=m.path.nearestDistance(old);
        m.update(1.f/60,i<420?-m.path.tangentAtDistance(s):m.path.tangentAtDistance(s));
        travel+=length(m.robot.position-old);
        const float gap=length(m.rabbit.position-m.robot.position);
        maxGap=std::max(maxGap,gap);if(i>600)minAfter=std::min(minAfter,gap);
        if(i==140)lens.select(View::Follow);
        if(i==160)lens.orbit(1.1f,.14f,cam.heading(),cam.pitch());
        if(i==220)lens.scroll(50);
        if(i==400){
            require(lens.view==View::Follow&&lens.overrideAngle,"RMB changed the selected lens");
            require(std::abs(std::remainder(cam.heading()-lens.heading,2*pi))<.015f,"RMB bearing drifted");
            lens.select(View::Scene);
        }
        if(i==500){
            for(auto v:{View::Front,View::Side,View::Top,View::Free}){
                lens.select(v);lens.orbit(.4f,.2f,0,0);
                require(!lens.dynamic()&&!lens.overrideAngle&&lens.view==v,"independent lens started auto orbiting");
            }
            cam.reset();lens.select(View::Scene);
        }
        auto p=poses(m);
        cam.update(p,lens.input(),aspect,1.f/60,terrain,trees);
        checkPair(p,cam.frame(),aspect);
    }
    require(travel>30&&maxGap>12&&maxGap-minAfter>3,"manual journey did not separate and approach");
    std::cout<<"manual aspect="<<aspect<<" maxGap="<<maxGap<<" laterGap="<<minAfter<<" travel="<<travel<<'\n';
}
void turnAndRecover(){
    CameraSubjects p{{0,0,0},{3,0,1},0,1};LensControls lens(View::Scene);Composition cam;
    float prev=0,unwrapped=0,locked=0;
    for(int i=0;i<720;++i){
        if(i<480)p.robotYaw=i*.012f; // The displayed body turns without translating.
        if(i==220){lens.orbit(.8f,0,cam.heading(),cam.pitch());locked=lens.heading;}
        if(i==400)lens.select(View::Scene);  // Same action as key 1.
        cam.update(p,lens.input(),1.6f,1.f/60,{},{});
        if(i>0){const float delta=std::remainder(cam.heading()-prev,2*pi);
            require(std::abs(delta)<.034f,"heading snapped on turn or restore");
            if(i<220)unwrapped+=delta;}
        if(i==399)require(std::abs(std::remainder(cam.heading()-locked,2*pi))<.01f,"override did not hold");
        prev=cam.heading();checkPair(p,cam.frame(),1.6f);
    }
    Composition fresh;fresh.update(p,lens.input(),1.6f,0,{},{});
    require(unwrapped>1.4f&&std::abs(std::remainder(cam.heading()-fresh.heading(),2*pi))<.01f,
            "key 1 failed to restore heading based on the displayed pose");
}
void extremeSeparation(){
    LensControls lens(View::Follow);Composition cam;CameraSubjects p{{},{},0,1};
    lens.orbit(.6f,.1f,0,.3f);lens.scroll(500);
    float peak=0;
    for(int i=0;i<360;++i){
        p.rabbitFeet={float(i<180?i:359-i)*1.8f,0,0};
        cam.update(p,lens.input(),.6f,1.f/60,{},{});
        checkPair(p,cam.frame(),.6f);
        peak=std::max(peak,length(cam.frame().eye-cam.frame().look));
    }
    require(peak>100&&length(cam.frame().eye-cam.frame().look)<peak*.25f,"fit is capped or never settles back in");
}
}
int main() {
    try {
        motionModeMustNotSelectSubjects();
        Motion initial;std::vector<TreeRange> trees;auto terrain=buildForest(initial.path.samples(),3,2026,&trees);
        for(float aspect:{1.6f,.60f,3.125f}) {
            drive(terrain,trees,aspect,Mode::Chase,420);
            drive(terrain,trees,aspect,Mode::Patrol,1950);
            drive(terrain,trees,aspect,Mode::Chase,420,true);
            manualJourney(terrain,trees,aspect);
        }
        forcedObstruction();turnAndRecover();extremeSeparation();
        return 0;
    } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
