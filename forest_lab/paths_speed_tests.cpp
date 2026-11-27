#include "motion.hpp"
#include <iostream>
#include <stdexcept>

using namespace fl;
namespace {
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
constexpr float dt=1.f/120;

// Keep the subjects far apart to avoid capture while measuring each live
// speed setting. Automatic pursuit must keep the rabbit running at any range.
void changeSpeed(const WorldMap& map,const CollisionWorld& solids,Mode mode){
    Motion m(map,solids);
    m.rabbit.position=WorldMap::ground(point(38,20));
    m.setMode(mode);
    auto measure=[&](int ticks){
        float robot=0,rabbit=0;
        for(int i=0;i<ticks;++i){
            auto a=m.robot.position,b=m.rabbit.position;m.update(dt,point(1,0));
            robot+=gap(a,m.robot.position);rabbit+=gap(b,m.rabbit.position);
        }
        return std::pair<float,float>{robot,rabbit};
    };
    measure(180);auto base=measure(48);
    m.adjustSpeed(Mover::Robot,4);measure(150);auto fast=measure(48);
    check(fast.first>1.8f*base.first&&fast.first<2.2f*base.first,"robot speed not applied to active mode");
    check(std::abs(fast.second-base.second)<.015f,"robot speed changed rabbit pace");
    m.adjustSpeed(Mover::Rabbit,-2);measure(90);auto slow=measure(48);
    check(std::abs(slow.second*2-fast.second)<.015f,"rabbit speed did not change independently");
    check(std::abs(slow.first-fast.first)<.08f,"rabbit speed changed robot pace");
    m.setMode(Mode::Manual);m.setMode(Mode::Patrol);
    check(m.speedFactor(Mover::Robot)==2&&m.speedFactor(Mover::Rabbit)==.5f,"mode switch reset speed");
    m.adjustSpeed(Mover::Robot,100);m.adjustSpeed(Mover::Rabbit,-100);
    check(m.speedFactor(Mover::Robot)==2&&m.speedFactor(Mover::Rabbit)==.25f,"speed limit");
    m.reset();check(m.speedFactor(Mover::Robot)==1&&m.speedFactor(Mover::Rabbit)==1,"reset defaults");
}
void immediateChaseEscape(){
    for(auto initial:{RabbitState::Wander,RabbitState::Alert,RabbitState::Recover}){
        for(float separation:{4.f,12.f,40.f}){
            WorldMap map;map.instances.clear();map.robotSpawn=point(15,-separation);map.rabbitSpawn=point(15,0);
            CollisionWorld solid(map);Motion m(map,solid,41);
            m.bunny.state=initial;m.bunny.heading=0;
            m.bunny.speed=initial==RabbitState::Alert?0.f:1.12f;
            m.adjustSpeed(Mover::Robot,-3);
            const float previousSpeed=m.bunny.speed;const auto previousPosition=m.rabbit.position;
            m.setMode(Mode::Chase);m.update(dt,{});
            check(m.bunny.speed>previousSpeed&&m.bunny.speed-previousSpeed<=5*dt+.0001f,"immediate chase did not accelerate smoothly");
            check(gap(previousPosition,m.rabbit.position)>0,"rabbit did not start moving on the first chase tick");
            for(int i=1;i<240;++i){
                m.update(dt,{});
                if(i>=90)check(m.bunny.speed>3.4f,"chase rabbit slowed down outside its proximity radius");
            }
            check(gap(m.robot.position,m.rabbit.position)>7.5f&&m.bunny.speed>3.4f,"far chase did not sustain the running pace");
            check(m.speedFactor(Mover::Rabbit)==1,"immediate chase changed the user's speed multiplier");
            m.setMode(Mode::Manual);
            for(int i=0;i<120;++i)m.update(dt,{});
            check(m.bunny.state!=RabbitState::Flee&&std::abs(m.bunny.speed-1.12f)<.001f,"leaving chase did not restore normal distant behaviour");
        }
    }
}
void chaseEscapePace(){
    WorldMap map;map.instances.clear();map.robotSpawn=point(-4,0);map.rabbitSpawn={};
    CollisionWorld solid(map);
    auto measure=[&](Mode mode,int rabbitSteps){
        Motion m(map,solid,41);m.setMode(mode);m.adjustSpeed(Mover::Robot,-3);
        m.adjustSpeed(Mover::Rabbit,rabbitSteps);
        m.bunny.state=RabbitState::Flee;m.bunny.speed=2.75f;m.bunny.heading=pi*.5f;
        for(int i=0;i<60;++i){m.update(dt,{});check(m.bunny.state==RabbitState::Flee,"escape fixture stopped fleeing");}
        check(m.speedFactor(Mover::Rabbit)==1+.25f*rabbitSteps,"automatic chase changed rabbit speed setting");
        return m.bunny.speed;
    };
    const float normal=measure(Mode::Manual,0),chase=measure(Mode::Chase,0);
    check(chase>normal*1.15f&&chase<normal*1.3f,"rabbit did not get a modest automatic chase boost");
    check(chase<4.1f,"default rabbit escape pace cannot be caught in open ground");
    check(std::abs(measure(Mode::Chase,-2)*2-chase)<.001f,"chase boost ignored independent rabbit multiplier");

    Motion m(map,solid,41);m.setMode(Mode::Chase);m.adjustSpeed(Mover::Robot,-3);
    m.bunny.state=RabbitState::Flee;m.bunny.speed=normal;m.bunny.heading=pi*.5f;
    m.update(dt,{});
    check(m.bunny.speed>normal&&m.bunny.speed-normal<=5*dt+.0001f,"escape boost skipped smooth acceleration");
    for(int i=0;i<59;++i)m.update(dt,{});
    check(std::abs(m.bunny.speed-chase)<.001f,"escape boost did not settle");
    m.setMode(Mode::Manual);
    for(int i=0;i<30;++i)m.update(dt,{});
    check(m.bunny.state==RabbitState::Flee&&std::abs(m.bunny.speed-normal)<.001f,"escape boost persisted after leaving chase");
}
void checkTrail(const WorldMap& map,const CollisionWorld& solid){
    Motion m(map,solid);
    check(m.rabbitTrail().points().size()==1,"missing spawn");
    for(int i=0;i<2400;++i){
        auto rev=m.rabbitTrail().revision();m.update(dt,{});
        auto p=m.rabbitTrail().points().back();
        if(rev!=m.rabbitTrail().revision())check(gap(p,m.rabbit.position)<.0001f,"trail not actual position");
        check(std::abs(p.y-WorldMap::heightAt(p.x,p.z))<.001f,"trace includes hop");
        check(gap(p,m.rabbit.position)<.161f,"missing live end");
    }
    check(m.rabbitTrail().points().size()>20,"missing walking history");
    auto rev=m.rabbitTrail().revision();m.setMode(Mode::Chase);
    check(rev==m.rabbitTrail().revision(),"changing mode cleared trail");
    m.reset(true);rev=m.rabbitTrail().revision();m.update(.2f,{});
    check(m.rabbitTrail().points().size()==1&&rev==m.rabbitTrail().revision(),"stationary samples or stale trail on reset");
    GroundTrail ring;for(size_t i=0;i<GroundTrail::capacity+5;++i)ring.record(point(float(i),0));
    check(ring.points().size()==GroundTrail::capacity&&ring.points().front().x==5,"unbounded trail or bad eviction");

    Place last=Place::Center;bool west=false;
    for(auto leg:PatrolController::trip){const auto& e=map.roads.edges.at(leg.edge);
        check((leg.reverse?e.to:e.from)==last,"broken patrol itinerary");
        last=leg.reverse?e.from:e.to;west|=last==Place::West;}
    check(last==Place::Center&&!west,"non-patrol road in route");
}
}
int main(){try{
    WorldMap map;map.instances.clear();CollisionWorld solids(map);
    for(auto mode:{Mode::Manual,Mode::Patrol,Mode::Chase})changeSpeed(map,solids,mode);
    immediateChaseEscape();chaseEscapePace();checkTrail(map,solids);
    std::cout<<"PASS: two routes, independent live speeds and smooth pursuit escape boost\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
