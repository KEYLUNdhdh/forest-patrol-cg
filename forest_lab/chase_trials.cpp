#include "motion.hpp"
#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>
using namespace fl;
namespace {
struct Site {const char* name; Vec3 robot,rabbit;};
struct Result {int steps=0,plans=0,searches=0,still=0;bool caught=false;};
Result trial(const Site& s,unsigned seed){
    WorldMap map;
    map.robotSpawn=s.robot;map.rabbitSpawn=s.rabbit;
    CollisionWorld c(map);Motion m(map,c,seed);
    auto valid=[&](Vec3 p,float r){return std::isfinite(p.x)&&std::isfinite(p.z)&&c.canSweep(p,p,r);};
    if(!valid(m.robot.position,.5f)||!valid(m.rabbit.position,.24f))throw std::runtime_error("invalid spawn");
    constexpr float dt=1.f/120;
    // Free wander before pursuit: fixed initial landmarks, no scripted escape point.
    for(int i=0;i<720;++i)m.update(dt,{});
    m.setMode(Mode::Chase);Result out;float travel=0;int idle=0;
    for(int i=1;i<=90*120;++i){
        Vec3 p=m.robot.position;auto plans=m.follower.plans;m.update(dt,{});
        if(m.farmRun()||!valid(m.robot.position,.5f)||!valid(m.rabbit.position,.24f))throw std::runtime_error("invalid motion");
        if(m.follower.plans!=plans&&m.follower.expanded>0)++out.searches;
        travel+=gap(p,m.robot.position);
        if(i%120==0){idle=(travel<.15f&&m.chaseState!=ChaseState::WaitingForAccess)?idle+1:0;
            out.still=std::max(out.still,idle);travel=0;}
        out.steps=i;out.plans=m.follower.plans;
        if(m.chaseState==ChaseState::Caught){
            if(!c.segmentClear(m.robot.position,m.rabbit.position))throw std::runtime_error("capture through obstacle");
            out.caught=true;break;
        }
    }
    return out;
}
// Deliberately segregated goal: the smaller rabbit fits the opening. Check
// the actual route follower, including the wait and recovery, separately
// from the ordinary seeded captures (not counted as a successful trial).
void narrowAccess(){
    WorldMap map;map.instances.clear();
    map.place(Prop::Fence,point(0,-30.2f),.15f,29.8f);
    map.place(Prop::Fence,point(0,30.2f),.15f,29.8f);
    CollisionWorld c(map);Navigator nav(c);RouteFollower f;
    Vec3 robot=point(-4,0),target=point(3,0);
    if(!c.canSweep(robot,target,.24f)||c.canSweep(robot,target,.5f))throw std::runtime_error("invalid narrow passage");
    constexpr float dt=1.f/120;
    auto advance=[&]{
        Vec3 v=f.steer(dt,robot,target,.5f,c,nav);
        robot=c.moveAndSlide(robot,normalize(v)*std::min(3*dt,length(v)),.5f);
    };
    for(int i=0;i<120*12;++i)advance();
    if(!f.waiting()||f.plans>3||robot.x>=0)throw std::runtime_error("unreachable target: no wait or repeated replans");
    // The rabbit returns through the slit. The controller should leave its
    // waiting state without clearing its history or resetting the robot.
    target=point(-3,0);
    for(int i=0;i<120*3;++i)advance();
    if(!f.route.complete()||f.waiting()||gap(robot,target)>.16f)throw std::runtime_error("pursuit did not resume");

    // Second fence creates a blind corner on the robot's side. The rabbit
    // crosses the gap by only 1.32 units: neither direct sight nor the normal
    // 1.5 unit moving-goal threshold can tell the follower access changed.
    map.place(Prop::Fence,point(-1.9f,0),.06f,1.45f);
    CollisionWorld corner(map);Navigator around(corner);RouteFollower watcher;
    robot=point(-4,0);target=point(.66f,0);
    auto tickCorner=[&]{
        auto v=watcher.steer(dt,robot,target,.5f,corner,around);
        robot=corner.moveAndSlide(robot,normalize(v)*std::min(3*dt,length(v)),.5f);
    };
    for(int i=0;i<12*120;++i)tickCorner();
    target=point(-.66f,0);
    if(!watcher.waiting()||corner.canSweep(robot,target,.5f)||!around.plan(robot,target,.5f).complete())
        throw std::runtime_error("invalid blind-corner fixture");
    for(int i=0;i<12*120;++i)tickCorner();
    if(!watcher.route.complete()||gap(robot,target)>.16f)throw std::runtime_error("stuck waiting after small target move behind corner");
}
void longSessions(){
    int attempts=0,catches=0,maxIdle=0;unsigned mostPlans=0;
    WorldMap map;CollisionWorld c(map);
    for(unsigned seed=101;seed<=108;++seed){
        Motion m(map,c,seed);float travel=0;int idle=0;
        // Five minutes per seed, reusing the actors and RNG throughout. A
        // stationary player lets the rabbit wander before every free chase.
        for(int i=0;i<300*120;++i){
            int step=i%(60*120);
            if(step==0){m.setMode(Mode::Manual);idle=0;travel=0;}
            if(step==25*120){m.setMode(Mode::Chase);++attempts;}
            auto prev=m.robot.position;auto state=m.chaseState;m.update(1.f/120,{});
            if(!c.canSweep(m.robot.position,m.robot.position,.5f)||!c.canSweep(m.rabbit.position,m.rabbit.position,.24f))
                throw std::runtime_error("soak: penetrated obstacle");
            if(m.chaseState==ChaseState::Caught&&state!=ChaseState::Caught)++catches;
            if(m.mode!=Mode::Chase)continue;
            mostPlans=std::max(mostPlans,m.follower.plans);travel+=gap(prev,m.robot.position);
            if(step%120==119){
                idle=(m.chaseState==ChaseState::Pursuing&&travel<.15f)?idle+1:0;
                maxIdle=std::max(maxIdle,idle);travel=0;
            }
        }
    }
    std::cout<<"Soak: 8 x 300 s, "<<catches<<"/"<<attempts<<" caught in 35 s windows; max idle="<<maxIdle
             <<" s; max plans/window="<<mostPlans<<"\n";
    if(catches!=attempts||maxIdle>=5||mostPlans>142)throw std::runtime_error("soak: missed capture, stalled or excessive replans");
}
}
int main(){try{
    narrowAccess();
    longSessions();
    const Site sites[]={{"clearing",{},point(-3.1f,-3.7f)},{"farm",point(-29,-24),point(-22,-10)},
        {"east",point(32,-13),point(42,-22)},{"meadow",point(12,32),point(9,21)},
        {"rim",point(-55,7),point(-56,15)}};
    int caught=0,searched=0;bool ok=true;
    for(const auto& s:sites){
        int count=0,search=0,still=0;float seconds=0,rate=0;
        for(unsigned seed=1;seed<=16;++seed){
            auto r=trial(s,seed);float time=r.steps/120.f;
            count+=r.caught;search+=r.searches>0;seconds=std::max(seconds,time);still=std::max(still,r.still);
            rate=std::max(rate,r.plans/time);
            if(!r.caught||r.still>=5||r.plans>2+4*time){
                std::cerr<<s.name<<" seed="<<seed<<" caught="<<r.caught<<" still="<<r.still<<" plans="<<r.plans<<" t="<<time<<"\n";ok=false;}
        }
        std::cout<<s.name<<": "<<count<<"/16 captured; used grid search="<<search<<"; max seconds="<<seconds
                 <<"; max stalled seconds="<<still<<"; peak run-average plans/s="<<rate<<"\n";
        caught+=count;searched+=search;
    }
    std::cout<<"Total "<<caught<<"/80; used A*: "<<searched<<"\n";return ok&&searched>0?0:1;
}catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
