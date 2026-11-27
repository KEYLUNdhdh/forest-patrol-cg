#include "motion.hpp"
#include <iostream>
#include <stdexcept>
using namespace fl;
namespace {
constexpr float dt=1.f/120;
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
void matchesWhenInputsMatch(bool moving){
    WorldMap map;map.instances.clear();map.robotSpawn=point(0,-6);map.rabbitSpawn=point(0,3);
    map.place(Prop::Fence,point(-1,-.5f),.09f,2);
    CollisionWorld solids(map);Motion m(map,solids,41);
    Vec3 forward=moving?point(0,1):Vec3{};
    for(int i=0;i<90;++i)m.update(dt,forward);
    auto forecast=m.predictRabbit();
    check(gap(forecast.points.front(),m.rabbit.position)==0,"forecast starts away from rabbit");
    float distance=0;
    for(int i=1;i<=RabbitPrediction::horizon;++i){
        // Match the full four-second constant-velocity assumption in predictRabbit.
        m.update(dt,forward);
        Vec3 p=forecast.points[i];
        check(length(p-m.rabbit.position)<.002f,"incorrect forecast for matching player motion");
        check(solids.canSweep(p,p,.24f)&&std::abs(p.y-WorldMap::heightAt(p.x,p.z))<.0001f,"forecast off ground or inside wall");
        distance+=gap(p,forecast.points[i-1]);
    }
    check(distance>2,"fixture did not move");
}
void matchesDuringPursuit(){
    WorldMap map;map.instances.clear();map.robotSpawn=point(15,-5);map.rabbitSpawn=point(15,0);
    CollisionWorld solid(map);Motion m(map,solid,41);
    m.bunny.state=RabbitState::Flee;m.bunny.heading=0;
    // Establish a straight approach before switching. The forecast holds the
    // player's current velocity, while the live chaser can turn toward the
    // moving rabbit; compare exact positions only over that short horizon.
    for(int i=0;i<240;++i)m.update(dt,point(0,1));
    m.setMode(Mode::Chase);
    for(int i=0;i<60;++i)m.update(dt,{});
    auto forecast=m.predictRabbit();float travelled=0;
    for(int i=1;i<=RabbitPrediction::horizon;++i){
        auto before=m.rabbit.position;m.update(dt,{});travelled+=gap(before,m.rabbit.position);
        check(m.bunny.state==RabbitState::Flee&&m.chaseState!=ChaseState::Caught,"pursuit forecast fixture ended early");
        if(i<=120)check(length(forecast.points[i]-m.rabbit.position)<.01f,
                        "short-horizon pursuit forecast diverged from live motion");
    }
    check(travelled>12,"automatic pursuit prediction used the ordinary flee pace");
}
void immediatePursuitForecast(){
    WorldMap map;map.instances.clear();map.robotSpawn=point(15,-35);map.rabbitSpawn=point(15,0);
    CollisionWorld solid(map);Motion m(map,solid,41);m.bunny.heading=0;
    RabbitForecast view;view.update(m);
    m.setMode(Mode::Chase);
    check(view.update(m)==0,"mode entry did not refresh the paused forecast");
    float travel=0;
    for(int i=1;i<=RabbitPrediction::horizon;++i)travel+=gap(view.saved().points[i-1],view.saved().points[i]);
    check(travel>12,"distant chase forecast still uses ordinary wandering speed");
    check(m.bunny.state==RabbitState::Wander&&m.bunny.speed==0,"prediction changed the live rabbit");
    m.update(dt,{});
    check(m.bunny.speed>0&&gap(m.rabbit.position,view.saved().points[1])<.001f,"first chase step differs from its forecast");
}
void passiveAndGuided(){
    WorldMap map;CollisionWorld solids(map);Motion live(map,solids,77),control(map,solids,77);
    RabbitForecast view;
    for(int i=0;i<1800;++i){
        if(i==300){live.setMode(Mode::Chase);control.setMode(Mode::Chase);}
        if(i==550){live.adjustSpeed(Mover::Rabbit,2);control.adjustSpeed(Mover::Rabbit,2);}
        if(i==750){live.setMode(Mode::Manual);control.setMode(Mode::Manual);}
        auto input=i%600<300?point(1,0):point(0,1);
        live.update(dt,input);control.update(dt,input);
        if(i%200==0)view.invalidate();
        if(i%200<125)view.update(live);
        check(length(live.rabbit.position-control.rabbit.position)==0&&live.bunny.rng==control.bunny.rng&&
            live.bunny.state==control.bunny.state&&length(live.robot.position-control.robot.position)==0&&
            live.rabbitTrail().revision()==control.rabbitTrail().revision()&&live.follower.plans==control.follower.plans,
            "visual forecast changed simulation");
    }
    live.reset(true);view.update(live);
    for(auto p:view.saved().points)check(gap(p,live.rabbit.position)==0,"farm rabbit left before release");
    live.setMode(Mode::Chase);check(view.update(live)==0,"stale on release");
    float fast=gap(view.saved().points[480],live.rabbit.position);
    live.adjustSpeed(Mover::Rabbit,-3);check(view.update(live)==0,"stale on paused speed change");
    float slow=gap(view.saved().points[480],live.rabbit.position);
    check(fast>slow*2&&slow>1,"guided forecast ignored speed");
    for(int i=1;i<=480;++i){
        live.update(dt,{});
        const int sample=view.update(live);
        check(gap(live.rabbit.position,view.saved().points[sample])<.001f,"rolling farm forecast diverged from live motion");
    }
    live.reset();live.robot.position=point(45,30);
    live.bunny.state=RabbitState::Caught;view.update(live);
    for(auto p:view.saved().points)check(gap(p,live.rabbit.position)==0,"fictitious trail after capture");
    live.setMode(Mode::Patrol);live.setMode(Mode::Manual);view.update(live);
    for(int i=1;i<=36;++i){
        live.update(dt,{});check(view.update(live)==i%36,"refresh not on simulation time");
    }
}
void blockedForecast(){
    WorldMap open,wall;open.instances.clear();wall.instances.clear();
    wall.place(Prop::Fence,point(-19,-6.5f),7,.12f);
    CollisionWorld freeSpace(open),obstacles(wall);
    Motion a(open,freeSpace),b(wall,obstacles);
    a.reset(true);b.reset(true);a.setMode(Mode::Chase);b.setMode(Mode::Chase);
    // Release the guided rabbit, then hold the player still in both worlds.
    // A chasing player changes direction and can enter the guide's six-unit
    // flee radius; that is a different input from this stationary forecast.
    a.setMode(Mode::Manual);b.setMode(Mode::Manual);
    auto straight=a.predictRabbit(),detour=b.predictRabbit();bool wouldHit=false;
    for(int i=1;i<=RabbitPrediction::horizon;++i){
        wouldHit|=!obstacles.canSweep(straight.points[i-1],straight.points[i],.24f);
        check(obstacles.canSweep(detour.points[i],detour.points[i],.24f),"predicted penetration");
        b.update(dt,{});check(gap(b.rabbit.position,detour.points[i])<.002f,"predicted detour differs from physical rabbit");
    }
    check(wouldHit&&gap(detour.points[480],straight.points[480])>.5f,"obstacle did not influence forecast");
}
}
int main(){try{matchesWhenInputsMatch(false);matchesWhenInputsMatch(true);matchesDuringPursuit();immediatePursuitForecast();passiveAndGuided();blockedForecast();
    std::cout<<"PASS: future samples, collisions, RNG isolation, cadence and farm guide\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
