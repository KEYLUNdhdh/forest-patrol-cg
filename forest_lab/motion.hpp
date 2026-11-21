#pragma once
#include "controllers.hpp"
namespace fl {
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
    const char* status()const;
    void update(float dt,Vec3 worldInput);
    bool farmRun()const{return farmRun_;}
};
}
