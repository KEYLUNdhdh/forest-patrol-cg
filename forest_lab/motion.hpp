#pragma once
#include "controllers.hpp"
#include <deque>
namespace fl {
enum class Mover { Robot, Rabbit };
class GroundTrail {
    std::deque<Vec3> points_;
    std::uint64_t revision_=0;
public:
    static constexpr size_t capacity=2048;
    void reset(Vec3 p){points_.assign(1,p);++revision_;}
    void record(Vec3 p){
        if(points_.empty()){reset(p);return;}
        if(gap(p,points_.back())<.16f)return;
        if(points_.size()==capacity)points_.pop_front();
        points_.push_back(p);++revision_;
    }
    const std::deque<Vec3>& points()const{return points_;}
    std::uint64_t revision()const{return revision_;}
};
struct Actor {
    Vec3 position; // grounded; hop affects drawing and camera samples only
    float yaw=0,gaitPhase=0,gaitStrength=0,hop=0;
    Vec3 feet()const{return position+Vec3{0,hop,0};}
};
enum class Mode { Manual, Patrol, Chase };
enum class ChaseState { Seeking, Pursuing, WaitingForAccess, Caught };
class Motion {
    const WorldMap& world_;const CollisionWorld& solid_;Navigator nav_;
    unsigned seed_;double remainder_=0;
    float radius_=.5f,robotSpeed_=0,motionYaw_=0,headStart_=0;
    bool farmRun_=false,guideReleased_=false;
    std::array<int,2> speedSteps_{4,4};
    GroundTrail rabbitTrail_;
    void tick(float,Vec3);
public:
    static constexpr float catchRadius=.92f;
    Actor robot,rabbit;
    Mode mode=Mode::Manual;ChaseState chaseState=ChaseState::Seeking;
    RabbitController bunny;
    PatrolController patrol;
    RouteFollower follower;
    unsigned bumps=0;
    Motion(const WorldMap&,const CollisionWorld&,unsigned seed=2026);
    void reset(bool farmRun=false);
    void setMode(Mode);
    bool setScale(float);
    void adjustSpeed(Mover actor,int steps);
    float speedFactor(Mover actor)const{return .25f*speedSteps_[static_cast<size_t>(actor)];}
    const GroundTrail& rabbitTrail()const{return rabbitTrail_;}
    const char* status()const;
    void update(float dt,Vec3 worldInput);
    bool farmRun()const{return farmRun_;}
};
}
