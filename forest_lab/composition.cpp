#include "composition.hpp"
#include <algorithm>

namespace fl {
namespace {
struct ShotAxis {Vec3 back,right,up;};
ShotAxis axes(float yaw,float pitch){
    Vec3 right{std::cos(yaw),0,-std::sin(yaw)};
    Vec3 back{std::sin(yaw)*std::cos(pitch),std::sin(pitch),std::cos(yaw)*std::cos(pitch)};
    return {back,right,cross(back,right)};
}
float stepAngle(float from,float to,float dt,float rate){
    float delta=std::remainder(to-from,2*pi);
    return from+std::clamp(delta*(-std::expm1(-4.5f*dt)),-rate*dt,rate*dt);
}
struct Bounds {Vec3 center,half;};
float extent(Vec3 axis,Vec3 half){
    return std::abs(axis.x)*half.x+std::abs(axis.y)*half.y+std::abs(axis.z)*half.z;
}
// All eight corners must fit a central safe rectangle. The support-function
// form also handles the near corners, which have the largest projected size.
float fit(const Bounds& bounds,Vec3 focus,const ShotAxis& basis,float aspect,float marginX,float marginY){
    const float tanY=halfFovTangent(aspect);
    float need=0;
    for(Vec3 edge:{basis.right/(tanY*aspect*marginX),basis.up/(tanY*marginY)}) {
        for(float sign:{-1.f,1.f}){
            const Vec3 plane=basis.back+edge*sign;
            need=std::max(need,dot(bounds.center-focus,plane)+extent(plane,bounds.half));
        }
    }
    return need;
}

}
float compositionFarPlane(const Framing& frame,const CameraSubjects& subjects,bool shoulder){
    const float far=shoulder?length(subjects.robotFeet-frame.eye)+3.f*subjects.scale:
                             length(subjects.rabbitFeet-frame.eye)+2.f;
    return std::max(95.f,far)+1.f;
}
void Composition::update(const CameraSubjects& subjects,const OrbitInput& user,float aspect,float dt){
    if(aspect<=0)return;
    dt=std::clamp(dt,0.f,.1f);
    const float scale=subjects.scale;
    const Bounds tracked=user.shoulder?
        Bounds{subjects.robotFeet+Vec3{0,scale,0},{.69f*scale,1.07f*scale,.69f*scale}}:
        Bounds{subjects.rabbitFeet+Vec3{0,.40f,0},{.55f,.45f,.55f}};
    const float facing=user.shoulder?subjects.robotYaw:subjects.rabbitYaw;
    const Vec3 forward{std::sin(facing),0,std::cos(facing)};
    const float preferred=user.userHeading?user.heading:facing-(user.shoulder?2.22f:1.76f);
    Vec3 target=tracked.center+forward*(user.shoulder?.85f*scale:.50f);
    // Keep the rabbit's hopping arc visible without bouncing the horizon.
    if(!user.shoulder)target.y=.50f;
    const float alpha=ready_?-std::expm1(-7.f*dt):1.f;
    frame_.look+=(target-frame_.look)*alpha;
    const float baseDistance=std::max(user.shoulder?2.7f:1.9f,user.distance*(user.shoulder?1.f:.58f));
    auto requiredFit=[&](const ShotAxis& axis,float x,float y){
        return fit(tracked,frame_.look,axis,aspect,x,y);
    };
    auto range=[&](const ShotAxis& axis){
        return std::max(baseDistance,requiredFit(axis,.78f,.71f));
    };
    const float yawGoal=preferred, pitchGoal=std::clamp(user.elevation,.05f,1.48f);
    heading_=ready_?stepAngle(heading_,yawGoal,dt,1.9f):yawGoal;
    pitch_=ready_?stepAngle(pitch_,pitchGoal,dt,1.25f):pitchGoal;
    auto basis=axes(heading_,pitch_);
    const float ideal=range(basis);
    const float response=ideal>distance_?7.f:3.f;
    distance_=ready_?distance_+(ideal-distance_)*(-std::expm1(-response*dt)):ideal;
    // Only the viewport fit may override the smoothed distance.
    distance_=std::max(distance_,requiredFit(basis,.95f,.94f));
    frame_.eye=frame_.look+basis.back*distance_;
    ready_=true;
}
}
