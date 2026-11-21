#include "composition.hpp"
#include "motion.hpp"
#include "tree_fade.hpp"
#include "lens_controls.hpp"
#include "daylight.hpp"
#include <cstdlib>
#include <iostream>
#include <stdexcept>
using namespace fl;
namespace {
const WorldMap world;const CollisionWorld solids(world);
CameraSubjects poses(const Motion& m,float turn=0){return {m.robot.position,m.rabbit.feet(),m.robot.yaw+turn,1,m.rabbit.yaw,m.rabbit.hop};}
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
    Motion m(world,solids);m.setMode(mode);Composition camera;OrbitInput orbit{7.35f,.23f,.86f,false};
    orbit.shoulder=shoulder;if(shoulder)orbit.elevation=.34f;
    float worst=0,step=0;int blockedFrames=0;Framing prev{};TreeFade fade;std::vector<int> streak(trees.size());
    for(int i=0;i<ticks;++i){
        if(i)m.update(1.f/60,{});
        camera.update(poses(m),orbit,aspect,1.f/60);
        const auto& f=camera.frame();
        if(i)step=std::max(step,length(f.eye-prev.eye));
        const auto center=shoulder?m.robot.position+Vec3{0,1,0}:m.rabbit.position+Vec3{0,.40f,0};
        const auto half=shoulder?Vec3{.69f,1.07f,.69f}:Vec3{.55f,.45f,.55f};
        const Vec3 ahead{std::sin(m.robot.yaw),0,std::cos(m.robot.yaw)};
        if(shoulder||dot(normalize(m.rabbit.position-m.robot.position),ahead)>.92f)
            worst=std::max(worst,ndcExtent(center,half,f,aspect));
        if(!shoulder){
            const Vec3 torso=m.robot.position+Vec3{0,1.32f,0};
            require(ndcExtent(torso,{},f,aspect)<1,"automatic tracker lost the foreground shoulder");
        }
        fade.update(terrain,trees,f,poses(m),1.f/60,shoulder?SightTargets::Robot:SightTargets::Both);
        bool any=false;
        for(std::size_t k=0;k<trees.size();++k){
            const auto& state=fade.states[k];any|=state.blocked;
            streak[k]=state.blocked?streak[k]+1:0;
            if(streak[k]>=13)require(state.opacity<=.251f,"persistent blocker remained opaque");
        }
        blockedFrames+=any;
        prev=f;
    }
    std::cout<<(mode==Mode::Chase?"chase":"patrol")<<(shoulder?" shoulder":" side")<<" aspect="<<aspect<<" frames="<<ticks
             <<" maxNDC="<<worst<<" maxEyeStep="<<step<<" framesWithBlocker="<<blockedFrames<<std::endl;
    require(worst<=1,"a character's bounding box leaves the viewport");
    require(step<.8f,"camera jumped in one 60 Hz frame");
}

void motionModeMustNotSelectSubjects(){
    Motion m(world,solids);
    m.robot.position={0,0,0};m.rabbit.position={16,0,2};m.robot.yaw=.9f;
    for(bool shoulder:{false,true}){
        OrbitInput o;o.shoulder=shoulder;
        Composition reference;
        m.mode=Mode::Patrol;reference.update(poses(m),o,1.6f,0);
        for(Mode mode:{Mode::Manual,Mode::Chase}){
            m.mode=mode;Composition actual;actual.update(poses(m),o,1.6f,0);
            require(length(actual.frame().look-reference.frame().look)<.001f &&
                    length(actual.frame().eye-reference.frame().eye)<.001f,
                    "same actors and same lens produce different framing in manual mode");
        }
    }
}

void checkRabbit(const CameraSubjects& s,const Framing& f,float aspect){
    auto extent=ndcExtent(s.rabbitFeet+Vec3{0,.4f,0},{.55f,.45f,.55f},f,aspect);
    if(extent>=1)std::cerr<<"rabbit NDC "<<extent<<" aspect "<<aspect<<" robot "<<s.robotFeet.x<<","<<s.robotFeet.z
        <<" yaw "<<s.robotYaw<<" rabbit "<<s.rabbitFeet.x<<","<<s.rabbitFeet.z<<" eye "<<f.eye.x<<","<<f.eye.z
        <<" look "<<f.look.x<<","<<f.look.z<<"\n";
    require(extent<1.f,"rabbit left viewport");
}
void checkRabbitIfAhead(const CameraSubjects& p,const Framing& f,float aspect){
    const Vec3 ahead{std::sin(p.robotYaw),0,std::cos(p.robotYaw)};
    const Vec3 target=normalize(p.rabbitFeet-p.robotFeet);
    // The physical boom takes time to get behind a player who reverses.
    Vec3 mountedAhead=normalize(xz(p.robotFeet-f.eye));
    if(dot(target,ahead)>.96f&&dot(mountedAhead,ahead)>.91f)checkRabbit(p,f,aspect);
}
void manualJourney(float aspect){
    Motion m(world,solids);m.setMode(Mode::Manual);LensControls lens(View::Rabbit);Composition cam;
    float prevGap=length(m.robot.position-m.rabbit.position),maxGap=prevGap,minAfter=100,travel=0;
    for(int i=0;i<1200;++i){
        const auto old=m.robot.position;
        m.update(1.f/60,i<420?point(1,0):normalize(xz(m.rabbit.position-old)));
        travel+=length(m.robot.position-old);
        const float gap=length(m.rabbit.position-m.robot.position);
        maxGap=std::max(maxGap,gap);if(i>600)minAfter=std::min(minAfter,gap);
        if(i==140)lens.select(View::Follow);
        if(i==160)lens.orbit(1.1f,.14f,cam.heading(),cam.pitch());
        if(i==220)lens.scroll(50);
        if(i==400){
            require(lens.view==View::Follow&&lens.overrideAngle,"RMB changed the selected lens");
            require(std::abs(std::remainder(cam.heading()-lens.heading,2*pi))<.015f,"RMB bearing drifted");
            lens.select(View::Rabbit);
        }
        if(i==500){
            for(auto v:{View::Front,View::Side,View::Top,View::Free,View::Overview}){
                lens.select(v);lens.orbit(.4f,.2f,0,0);
                require(!lens.dynamic()&&!lens.overrideAngle&&lens.view==v,"independent lens started auto orbiting");
            }
            cam.reset();lens.select(View::Rabbit);
        }
        auto p=poses(m);
        cam.update(p,lens.input(),aspect,1.f/60);
        if(lens.view==View::Follow)
            require(ndcExtent(p.robotFeet+Vec3{0,1,0},{.69f,1.07f,.69f},cam.frame(),aspect)<1.f,"follow cropped robot");
        else {
            const auto f=cam.frame();checkRabbitIfAhead(p,f,aspect);
        }
    }
    require(travel>30&&maxGap>12&&maxGap-minAfter>3,"manual journey did not separate and approach");
    std::cout<<"manual aspect="<<aspect<<" maxGap="<<maxGap<<" laterGap="<<minAfter<<" travel="<<travel<<'\n';
}
void reacquireAfterReversal(){
    LensControls lens(View::Rabbit);Composition cam;
    CameraSubjects s{{0,3,0},{0,3,8},0,1};
    cam.update(s,lens.input(),1.6f,0);
    s.robotYaw=pi;s.rabbitFeet={0,3,-9};
    auto before=cam.frame();
    for(int i=0;i<180;++i){
        cam.update(s,lens.input(),1.6f,1.f/60);auto f=cam.frame();
        require(length(f.eye-before.eye)<.24f,"reversal snapped boom");
        require(ndcExtent(s.robotFeet+Vec3{0,1.32f,0},{},f,1.6f)<1,"lost shoulder in reversal");before=f;
    }
    checkRabbit(s,cam.frame(),1.6f);
    Composition uphill;CameraSubjects up=s;up.robotFeet.y+=8;up.rabbitFeet.y+=8;
    uphill.update(up,lens.input(),1.6f,0);Composition level;level.update(s,lens.input(),1.6f,0);
    require(length((uphill.frame().look-level.frame().look)-Vec3{0,8,0})<.001f,"hill height treated as hop");
}
void turnAndRecover(){
    CameraSubjects p{{0,0,0},{3,0,1},0,1};LensControls lens(View::Rabbit);Composition cam;
    float prev=0,unwrapped=0,locked=0;
    for(int i=0;i<720;++i){
        if(i<480){float a=i*.012f;p.robotYaw=a;p.rabbitFeet={4.f*std::sin(a),0,4.f*std::cos(a)};} // Rabbit runs around a stationary player.
        if(i==220){lens.orbit(.8f,0,cam.heading(),cam.pitch());locked=lens.heading;}
        if(i==400)lens.select(View::Rabbit);  // Same action as key 1.
        cam.update(p,lens.input(),1.6f,1.f/60);
        if(i>0){const float delta=std::remainder(cam.heading()-prev,2*pi);
            require(std::abs(delta)<.034f,"heading snapped on turn or restore");
            if(i<220)unwrapped+=delta;}
        if(i==399)require(std::abs(std::remainder(cam.heading()-locked,2*pi))<.01f,"override did not hold");
        prev=cam.heading();checkRabbit(p,cam.frame(),1.6f);
    }
    Composition fresh;fresh.update(p,lens.input(),1.6f,0);
    require(unwrapped>1.4f&&std::abs(std::remainder(cam.heading()-fresh.heading(),2*pi))<.01f,
            "key 1 failed to restore heading based on the displayed pose");
}
void tracksFromRobotShoulder(){
    for(float aspect:{.6f,1.6f,3.125f}){
        CameraSubjects p{{0,0,0},{0,0,5},0,1,0};
        LensControls lens(View::Rabbit);Composition cam;
        cam.update(p,lens.input(),aspect,0);const auto start=cam.frame();
        for(int i=0;i<300;++i){
            p.rabbitFeet.z+=1.f;p.rabbitFeet.y=.25f*std::abs(std::sin(i*.15f));
            p.rabbitYaw+=.09f;cam.update(p,lens.input(),aspect,1.f/60);
            require(length(cam.frame().eye-start.eye)<.001f,"rabbit distance, hop or yaw moved the shoulder mount");
            checkRabbit(p,cam.frame(),aspect);
        }
        for(int i=0;i<480;++i){
            float a=i*.015f;p.robotFeet.x+=.012f;p.robotYaw+=.004f;
            p.rabbitFeet=p.robotFeet+Vec3{10.f*std::sin(a),.2f*std::abs(std::sin(4*a)),10.f*std::cos(a)};
            cam.update(p,lens.input(),aspect,1.f/60);
            auto f=cam.frame();float offset=length(f.eye-p.robotFeet);
            require(offset>1.8f&&offset<4.6f,"camera left the player");
            Vec3 ahead{std::sin(p.robotYaw),0,std::cos(p.robotYaw)};
            require(dot(f.eye-p.robotFeet,ahead)<-1.f,"rabbit pulled camera in front of the player");
            if(dot(normalize(p.rabbitFeet-p.robotFeet),ahead)>.96f)checkRabbit(p,f,aspect);
            const auto v=lookAt(f.eye,f.look,{0,1,0});
            auto torso=transformPoint(v,p.robotFeet+Vec3{0,1.4f,0});
            require(torso.z<-.04f&&std::abs(torso.x)<-torso.z*halfFovTangent(aspect)*aspect,
                    "player shoulder no longer in foreground");
        }
        Composition shifted;
        p.robotFeet+=Vec3{1,0,0};shifted.update(p,lens.input(),aspect,0);
        p.robotFeet+=Vec3{6,0,0};Composition moved;moved.update(p,lens.input(),aspect,0);
        require(length(moved.frame().eye-shifted.frame().eye)>3,"rig ignores the player");
    }
}
void daylightAndOverview(){
    for(int fps:{30,60,120}){
        Daylight light;light.toggle();float last=0;
        for(int i=0;i<fps/2;++i){light.advance(1./fps);require(light.blend()>=last,"night blend reversed");last=light.blend();}
        light.toggle();require(light.blend()==last,"toggle snapped colour");
        for(int i=0;i<fps*4;++i){float before=light.blend();light.advance(1./fps);require(std::abs(before-light.blend())<.051f,"night step too large");}
        require(light.blend()==0,"daylight failed to settle");
        light.toggle();light.advance(4);require(light.blend()==1,"night failed to settle");
    }
    LensControls map(View::Overview);
    const float pitch=map.overviewPitch,yaw=map.overviewYaw,span=map.overviewSpan;
    map.orbit(.35f,-.1f,0,0);map.scroll(2);
    require(!map.dynamic()&&map.view==View::Overview&&map.overviewPitch<pitch&&map.overviewYaw>yaw&&map.overviewSpan<span,"overview controls");
}
void shoulderIgnoresRabbit(){
    for(float aspect:{1.6f,.6f,3.125f}){
        Composition near,far;LensControls lens(View::Follow);bool offscreen=false;
        for(int i=0;i<240;++i){
            float t=i/60.f;
            CameraSubjects a{{t,0,std::sin(t)},{t+2,0,1},t,1},b=a;
            b.rabbitFeet={t*90.f,0,50.f*std::cos(t)};
            if(i==60){lens.orbit(.4f,-.1f,near.heading(),near.pitch());lens.scroll(3);}
            near.update(a,lens.input(),aspect,1.f/60);
            if(i==239){
                const auto& n=near.frame();
                b.rabbitFeet=a.robotFeet+normalize(cross(n.look-n.eye,{0,1,0}))*400.f;
            }
            far.update(b,lens.input(),aspect,1.f/60);
            const auto& n=near.frame();const auto& f=far.frame();
            require(length(n.eye-f.eye)<1e-5f&&length(n.look-f.look)<1e-5f,"rabbit influenced shoulder framing");
            require(compositionFarPlane(n,a,true)==compositionFarPlane(f,b,true),"rabbit influenced shoulder depth");
            offscreen|=ndcExtent(b.rabbitFeet+Vec3{0,.4f,0},{.55f,.45f,.55f},f,aspect)>1.f;
            require(ndcExtent(b.robotFeet+Vec3{0,1,0},{.69f,1.07f,.69f},f,aspect)<1.f,"robot cropped");
        }
        require(offscreen,"remote rabbit never left shoulder frame");
    }
}

void fadeSequence(){
    const CameraSubjects actors{{-2,0,0},{2,0,0},0,1};
    Composition cam;OrbitInput orbit;
    cam.update(actors,orbit,1.6f,0);
    const Framing view{{0,2,6},{0,.6f,0}};
    const auto stable=cam.frame();
    Mesh mesh;std::vector<TreeRange> trees;
    auto box=[&](Vec3 c, Vec3 half){
        auto start=mesh.vertices.size();addBox(mesh,c,half*2,{.4f,.5f,.3f});
        trees.push_back({start,mesh.vertices.size(),c-half,c+half});
    };
    auto at=[&](Vec3 p,float t){return view.eye+(p-view.eye)*t;};
    const Vec3 rabbit=actors.rabbitFeet+Vec3{0,.4f,0},robot=actors.robotFeet+Vec3{0,1,0};
    box(at(rabbit,.52f),{.21f,.5f,.21f}); // two blockers on the same segment
    box(at(rabbit,.77f),{.22f,.5f,.22f});
    box(at(robot,.66f),{.3f,.7f,.3f});
    box(at(rabbit,1.8f),{.2f,.3f,.2f});   // beyond subject
    box(view.eye+Vec3{18,0,0},{1,2,1});   // off-axis
    for(int hz:{30,60,120}){
        TreeFade fade;fade.reset(trees.size());
        const float dt=1.f/hz;
        for(int i=1;i<=hz/5;++i){
            cam.update(actors,orbit,1.6f,dt);
            fade.update(mesh,trees,view,actors,dt,SightTargets::Both);
            require(length(cam.frame().eye-stable.eye)<.001f&&length(cam.frame().look-stable.look)<.001f,"stationary camera moved");
            for(int k=0;k<5;++k){
                const auto& st=fade.states[k];
                require(st.blocked==(k<3),"incorrect tree identity or segment bounds");
                const auto expected=k<3?1.f-.75f*(i*dt/.2f):1.f;
                require(std::abs(st.opacity-expected)<.0001f,"incorrect independent fade-out");
            }
        }
        const Framing away{view.eye,view.eye+(view.eye-view.look)};
        for(int i=1;i<=hz/2;++i){
            fade.update(mesh,trees,away,actors,dt,SightTargets::Both);
            const float expected=std::min(1.f,.25f+.75f*std::max(0.f,i*dt-.035f)/.4f);
            require(!fade.states[0].blocked&&std::abs(fade.states[0].opacity-expected)<.0001f,"incorrect recovery");
        }
        fade.update(mesh,trees,view,actors,dt,SightTargets::Rabbit);
        require(fade.states[0].blocked&&fade.states[1].blocked&&!fade.states[2].blocked,"wrong rabbit follow blockers");
        fade.update(mesh,trees,view,actors,dt,SightTargets::Robot);
        require(!fade.states[0].blocked&&!fade.states[1].blocked&&fade.states[2].blocked,"follow faded a rabbit-only blocker or missed robot");
    }
}
}
int main() {
    try {
        motionModeMustNotSelectSubjects();
        auto chunks=buildCountryside(world,3);
        auto& near=chunks[WorldMap::chunk(world.robotSpawn)];const auto& terrain=near.mesh;const auto& trees=near.trees;
        for(float aspect:{1.6f,.60f,3.125f}) {
            drive(terrain,trees,aspect,Mode::Chase,420);
            drive(terrain,trees,aspect,Mode::Patrol,1950);
            drive(terrain,trees,aspect,Mode::Chase,420,true);
            manualJourney(aspect);
        }
        fadeSequence();reacquireAfterReversal();turnAndRecover();tracksFromRobotShoulder();daylightAndOverview();shoulderIgnoresRabbit();
        return 0;
    } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
