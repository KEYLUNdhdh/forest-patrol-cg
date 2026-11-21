#include "motion.hpp"
#include <iostream>
#include <stdexcept>

using namespace fl;
namespace {
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
constexpr float dt=1.f/120;

// Keep the two subjects far apart: a real flight response to a faster robot
// must not be mistaken for a change to the rabbit's own speed setting.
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
    checkTrail(map,solids);
    std::cout<<"PASS: two routes and independent live speeds\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
