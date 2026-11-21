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
    return std::max(220.f,far)+1.f;
}
void Composition::trackOverShoulder(const CameraSubjects& s,const OrbitInput& input,float aspect,float dt){
    // Physical boom and optical target are separate: the boom travels with the
    // player's shoulder; the rabbit can turn the view but cannot lengthen it.
    const Vec3 bodyRight=axes(s.robotYaw+pi,0).right;
    const Vec3 socket=s.robotFeet+Vec3{0,1.33f*s.scale,0}+bodyRight*(.26f*s.scale);
    const float rear=s.robotYaw+pi;
    const float preferred=input.userHeading?input.heading:rear;
    if(ready_&&!wasRabbit_){
        const Vec3 oldView=normalize(frame_.look-frame_.eye);
        sightYaw_=std::atan2(oldView.x,oldView.z);
        sightPitch_=std::asin(std::clamp(oldView.y,-1.f,1.f));
    }
    heading_=ready_?stepAngle(heading_,preferred,dt,1.8f):preferred;
    const float elevation=std::clamp(input.elevation,.05f,1.25f);
    pitch_=ready_?stepAngle(pitch_,elevation,dt,1.2f):elevation;
    const auto rig=axes(heading_,pitch_);
    const float boom=std::max(1.85f*s.scale,input.distance*.40f);
    // Scale the lateral offset for portrait and very tight manual zooms.
    const float offset=std::min(1.12f*s.scale,.60f*boom*halfFovTangent(aspect)*aspect);
    const Vec3 eyeGoal=socket+rig.back*boom+rig.right*offset;
    const float follow=ready_?-std::expm1(-12.f*dt):1.f;
    frame_.eye+=(eyeGoal-frame_.eye)*follow;
    Vec3 aim=s.rabbitFeet+Vec3{0,.40f,0};
    // Suppress the hop cycle, not horizontal turns along the trail.
    aim.y=s.rabbitFeet.y+.42f-.88f*s.rabbitHop;
    Vec3 ray=aim-frame_.eye;
    if(length(ray)<.01f)ray=-rig.back;
    const Vec3 torso=s.robotFeet+Vec3{0,1.32f*s.scale,0}-frame_.eye;
    const float torsoYaw=std::atan2(torso.x,torso.z);
    const float torsoTilt=std::atan2(torso.y,std::hypot(torso.x,torso.z));
    // Pan within the composition that still leaves the player's shoulder in
    // the foreground. Behind the player, gently hold the last side of the pan
    // rather than jumping between +/-pi until the rabbit returns in front.
    const float limit=std::atan(halfFovTangent(aspect)*aspect*.81f);
    float delta=std::remainder(std::atan2(ray.x,ray.z)-torsoYaw,2*pi);
    if(ready_&&std::abs(delta)>2.55f){
        const float old=std::remainder(sightYaw_-torsoYaw,2*pi);
        if(std::abs(old)>.04f)delta=std::copysign(std::abs(delta),old);
    }
    const float yaw=torsoYaw+std::clamp(delta,-limit,limit);
    const float vertical=std::atan(halfFovTangent(aspect)*.67f);
    const float tilt=std::clamp(std::atan2(ray.y,std::max(.001f,std::hypot(ray.x,ray.z))),
                                torsoTilt-vertical,torsoTilt+vertical);
    auto aimAngle=[&](float from,float to){
        const float delta=std::remainder(to-from,2*pi);
        return ready_?from+std::clamp(delta*(-std::expm1(-9.f*dt)),-3.4f*dt,3.4f*dt):to;
    };
    sightYaw_=aimAngle(sightYaw_,yaw);
    sightPitch_=aimAngle(sightPitch_,tilt);
    // The eye and optical axis have separate damping. During a tight turn the
    // moving shoulder can overtake the lagging axis; keep it inside the safe frame.
    sightYaw_=torsoYaw+std::clamp(std::remainder(sightYaw_-torsoYaw,2*pi),-limit,limit);
    sightPitch_=std::clamp(sightPitch_,torsoTilt-vertical,torsoTilt+vertical);
    const Vec3 sight=axes(sightYaw_,std::clamp(sightPitch_,-1.52f,1.52f)).back;
    frame_.look=frame_.eye+sight*boom;
    ready_=wasRabbit_=true;
}
void Composition::update(const CameraSubjects& subjects,const OrbitInput& user,float aspect,float dt){
    if(aspect<=0)return;
    dt=std::clamp(dt,0.f,.1f);
    if(!user.shoulder){trackOverShoulder(subjects,user,aspect,dt);return;}
    if(ready_&&wasRabbit_){
        const Vec3 off=frame_.eye-frame_.look;
        distance_=length(off);heading_=std::atan2(off.x,off.z);
        pitch_=std::asin(std::clamp(off.y/std::max(distance_,.001f),-1.f,1.f));
    }
    wasRabbit_=false;
    const float scale=subjects.scale;
    const Bounds tracked{subjects.robotFeet+Vec3{0,scale,0},{.69f*scale,1.07f*scale,.69f*scale}};
    const float facing=subjects.robotYaw;
    const Vec3 forward{std::sin(facing),0,std::cos(facing)};
    const float preferred=user.userHeading?user.heading:facing-2.22f;
    const Vec3 target=tracked.center+forward*(.85f*scale);
    const float alpha=ready_?-std::expm1(-7.f*dt):1.f;
    frame_.look+=(target-frame_.look)*alpha;
    const float baseDistance=std::max(2.7f,user.distance);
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
