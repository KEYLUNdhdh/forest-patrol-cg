#pragma once
#include "navigator.hpp"
#include <random>
namespace fl {
enum class RabbitState { Wander, Alert, Flee, Recover, Caught };
float sampleBcrwHeading(float previousHeading, float biasHeading, float persistence,
                        float concentration, std::mt19937& rng);
struct RabbitController {
    std::mt19937 rng;
    RabbitState state=RabbitState::Wander;
    float heading=0,sampledHeading=0,noiseTime=0,stateTime=0,speed=0;
    float turnAccum=0,turnClock=0;
    Vec3 turnOrigin{};
    bool turnOriginReady=false;
    Vec3 lastAt{},orbitOrigin{};
    float orbitTravel=0,orbitClock=0;
    bool positionReady=false;
    Vec3 fleeAnchor{};
    bool fleeAnchorReady=false;
    Vec3 waypoint{};
    float waypointDistance=0,waypointCheck=0,waypointStall=0;
    RabbitState waypointState=RabbitState::Wander;
    bool waypointReady=false,waypointGuided=false,waypointPursued=false,waypointEscaping=false;
    void reset(unsigned seed);
    Vec3 step(float dt,Vec3 at,Vec3 robot,const CollisionWorld&,bool guided,Vec3 guide,float speedFactor=1.f,bool pursued=false);
};
struct RouteFollower {
    PathResult route;
    size_t next=0;
    Vec3 goal{},lastSample{};
    float age=0,stalled=0,progressTime=0;
    unsigned plans=0,expanded=0;
    const char* reason="none";
    bool initialized=false;
    void clear(){*this={};}
    Vec3 steer(float dt,Vec3 at,Vec3 target,float radius,const CollisionWorld&,Navigator&);
    bool waiting()const{return initialized&&!route.complete()&&next>=route.points.size();}
};
struct PatrolController {
    struct Leg {int edge;bool reverse;};
    // One itinerary drives both movement and the planned-route overlay.
    static constexpr std::array<Leg,8> trip{{{2,false},{3,false},{3,true},{2,true},{1,false},{1,true},{4,false},{4,true}}};
    int leg=0;
    float metres=0;
    bool joining=true;
    Place joinNode=Place::Center,lastPlace=Place::Center;
    int visits=0;
    void enter(Vec3 at,const RoadGraph&,Navigator&,float radius);
    Vec3 steer(float dt,Vec3 at,float r,const WorldMap&,const CollisionWorld&,Navigator&,RouteFollower&);
};
}
