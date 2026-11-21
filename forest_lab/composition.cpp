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
float compositionFarPlane(const Framing& frame,const CameraSubjects& subjects,bool includeRabbit){
    // Bounding spheres beyond the two feet cover the models even at steep pitch.
    const float far=std::max(95.f,length(subjects.robotFeet-frame.eye)+3.f*subjects.scale);
    return (includeRabbit?std::max(far,length(subjects.rabbitFeet-frame.eye)+2.f):far)+1.f;
}
void Composition::update(const CameraSubjects& subjects,const OrbitInput& user,float aspect,float dt){
    if(aspect<=0)return;
    dt=std::clamp(dt,0.f,.1f);
    const Vec3 a=subjects.robotFeet,b=subjects.rabbitFeet;
    const float scale=subjects.scale;
    Vec3 gap=b-a;gap.y=0;
    const float separation=length(gap);
    const Bounds robot{a+Vec3{0,1.0f*scale,0},{.69f*scale,1.07f*scale,.69f*scale}};
    const Bounds rabbit{b+Vec3{0,.40f,0},{.55f,.45f,.55f}};
    const Vec3 forward{std::sin(subjects.robotYaw),0,std::cos(subjects.robotYaw)};
    // The chord sets the composition on a bend; align its sign to the robot's
    // travel direction so passing the rabbit cannot flip the camera by 180 deg.
    Vec3 chord=separation>.05f?gap/separation:forward;
    if(dot(chord,forward)<0)chord=-chord;
    const Vec3 direction=user.shoulder?forward:normalize(forward+chord*(std::clamp(separation/3.f,0.f,1.f)*std::abs(dot(chord,forward))));
    const float preferred=user.userHeading?user.heading:
                          std::atan2(direction.x,direction.z)-(user.shoulder?2.22f:pi*.33f);
    const Vec3 target=user.shoulder?robot.center+forward*(.85f*scale):robot.center+gap*.43f+Vec3{0,-.12f,0};
    const float alpha=ready_?-std::expm1(-7.f*dt):1.f;
    frame_.look+=(target-frame_.look)*alpha;
    const float baseDistance=std::max(2.7f,user.distance+(user.shoulder?0.f:std::min(separation,8.f)*.22f-.75f));
    auto requiredFit=[&](const ShotAxis& axis,float x,float y){
        const float primary=fit(robot,frame_.look,axis,aspect,x,y);
        return user.shoulder?primary:std::max(primary,fit(rabbit,frame_.look,axis,aspect,x,y));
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
