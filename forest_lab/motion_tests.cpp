#include "motion.hpp"
#include <stdexcept>
#include <iostream>
using namespace fl;
void ck(bool q,const char* s){if(!q)throw std::runtime_error(s);}
int main(){try{
    WorldMap world;CollisionWorld solid(world);
    Motion farm(world,solid);farm.reset(true);farm.setMode(Mode::Patrol);
    bool chasing=false,gate=false,offroad=false,meadow=false;
    int tick=0;
    for(;tick<120*150;++tick){
        Vec3 before=farm.robot.position;auto oldMode=farm.mode;farm.update(1.f/120,{});
        auto p=farm.robot.position;ck(gap(before,p)<.04f,"teleported");
        ck(solid.canSweep(before,p,.5f),"body crossed obstacle");
        if(oldMode==Mode::Patrol&&farm.mode==Mode::Chase){
            chasing=true;ck(gap(p,world.roads.node(Place::Farm).p)<.25f,"missed farmhouse");
            ck(!solid.segmentClear(p,farm.rabbit.position),"farm fixture has direct shortcut");
        }
        if(chasing&&before.x< -19&&p.x>=-19){gate=p.z>=-26.5f&&p.z<=-22.5f;}
        if(gate&&p.z>-15&&tick%24==0&&world.roads.distance(p)>2.2f)offroad=true;
        if(gap(p,world.roads.node(Place::Meadow).p)<6)meadow=true;
        if(farm.chaseState==ChaseState::Caught)break;
    }
    std::cout<<"farm: ticks="<<tick<<" robot="<<farm.robot.position.x<<","<<farm.robot.position.z
             <<" rabbit="<<farm.rabbit.position.x<<","<<farm.rabbit.position.z<<" gate="<<gate
             <<" offroad="<<offroad<<" meadow="<<meadow<<" plans="<<farm.follower.plans<<"\n";
    ck(chasing&&gate&&offroad&&meadow&&farm.chaseState==ChaseState::Caught,"farm sequence incomplete");
    ck(solid.segmentClear(farm.robot.position,farm.rabbit.position)&&farm.follower.plans<120,"invalid capture or planner churn");
    auto caught=farm.robot.position;
    for(int i=0;i<240;++i)farm.update(1.f/120,{});
    ck(gap(caught,farm.robot.position)<.001f&&farm.rabbit.hop<.001f,"catch failed to settle");
    farm.setMode(Mode::Chase);
    for(int i=0;i<120;++i)farm.update(1.f/120,{});
    ck(farm.chaseState!=ChaseState::Caught&&gap(farm.robot.position,farm.rabbit.position)>1,"chase restart immediately recaught");
    Motion a(world,solid),b(world,solid);
    for(int i=0;i<30*12;++i)a.update(1.f/30,point(1,0));
    for(int i=0;i<120*12;++i)b.update(1.f/120,point(1,0));
    ck(world.roads.distance(a.robot.position)>3,"manual road clamp");
    ck(gap(a.rabbit.position,b.rabbit.position)<.001f&&a.bunny.state==b.bunny.state,"frame dependent rabbit");
    ck(gap(a.robot.position,b.robot.position)<.001f&&std::abs(a.robot.gaitPhase-b.robot.gaitPhase)<.001f,"frame dependent robot");
    Vec3 pos=a.robot.position;float phase=a.robot.gaitPhase;
    for(auto mode:{Mode::Chase,Mode::Manual,Mode::Patrol}){a.setMode(mode);ck(gap(pos,a.robot.position)==0&&phase==a.robot.gaitPhase,"mode reset");}
    for(int i=0;i<120*100&&!a.patrol.visits;++i)a.update(1.f/120,{});
    ck(a.patrol.visits>0,"failed to rejoin road");
    // Run an entire ordinary patrol itinerary, independent of the guided scenario.
    Motion tour(world,solid);tour.setMode(Mode::Patrol);bool farmVisited=false,cabinVisited=false,meadowVisited=false;
    for(int i=0;i<320*120&&tour.patrol.visits<8;++i){tour.update(1.f/120,{});
        farmVisited|=tour.patrol.lastPlace==Place::Farm;cabinVisited|=tour.patrol.lastPlace==Place::Cabin;
        meadowVisited|=tour.patrol.lastPlace==Place::Meadow;}
    ck(farmVisited&&cabinVisited&&meadowVisited&&tour.patrol.lastPlace==Place::Center,"patrol circuit stalled");
    RabbitController animal;animal.reset(89);
    auto steps=[&](float separation,int n){for(int i=0;i<n;++i)animal.step(1.f/120,{},point(separation,0),solid,false,{});};
    steps(4,1);ck(animal.state==RabbitState::Alert,"rabbit failed to alert");
    steps(2,1);ck(animal.state==RabbitState::Flee,"rabbit failed to flee");
    steps(9,85);ck(animal.state==RabbitState::Recover,"rabbit failed to recover");
    steps(4,1);ck(animal.state==RabbitState::Alert,"rabbit ignored renewed approach");
    steps(9,200);ck(animal.state==RabbitState::Wander,"rabbit did not resume wandering");
    // The bodies are close enough to catch, but a thin fence separates them.
    Motion fence(world,solid);fence.robot.position=WorldMap::ground(point(-30,-15.64f));
    fence.rabbit.position=WorldMap::ground(point(-30,-14.62f));
    fence.setScale(.55f);fence.robot.position=WorldMap::ground(point(-30,-15.43f));
    fence.robot.position.x-=2;fence.setMode(Mode::Chase);fence.robot.position.x+=2;fence.update(1.f/120,{});
    ck(gap(fence.rabbit.position,fence.robot.position)<Motion::catchRadius&&fence.chaseState!=ChaseState::Caught,"caught through fence");
    ck(!fence.setScale(1.55f),"grew into fence");
    std::cout<<"PASS: free movement, transitions, contact, deterministic motion\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
