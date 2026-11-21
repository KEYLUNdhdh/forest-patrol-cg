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
float obstruction(const Mesh& mesh,const std::vector<TreeRange>& trees,Vec3 point,Vec3 eye){
    return length(clearCamera(mesh,trees,point,eye)-eye);
}
}
float compositionFarPlane(const Framing& frame,const CameraSubjects& subjects){
    // Bounding spheres beyond the two feet cover the models even at steep pitch.
    return std::max({95.f,length(subjects.robotFeet-frame.eye)+3.f*subjects.scale,
                     length(subjects.rabbitFeet-frame.eye)+2.f})+1.f;
}
void Composition::update(const CameraSubjects& subjects,const OrbitInput& user,float aspect,float dt,
                         const Mesh& mesh,const std::vector<TreeRange>& trees){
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
    const Vec3 direction=normalize(forward+chord*(std::clamp(separation/3.f,0.f,1.f)*std::abs(dot(chord,forward))));
    const float preferred=user.userHeading?user.heading:
                          std::atan2(direction.x,direction.z)-(user.shoulder?2.22f:pi*.33f);
    const Vec3 target=robot.center+gap*.43f+Vec3{0,-.12f,0};
    const float alpha=ready_?-std::expm1(-7.f*dt):1.f;
    frame_.look+=(target-frame_.look)*alpha;
    const float baseDistance=std::max(2.7f,user.distance+std::min(separation,8.f)*.22f-.75f);
    auto bothFit=[&](const ShotAxis& axis,float x,float y){
        return std::max(fit(robot,frame_.look,axis,aspect,x,y),fit(rabbit,frame_.look,axis,aspect,x,y));
    };
    auto range=[&](const ShotAxis& axis){
        return std::max(baseDistance,bothFit(axis,.78f,.71f));
    };
    // Branch searches are bounded and infrequent. Small framing changes or
    // a neighbouring branch brushing the screen edge do not trigger a cut.
    nextPlan_-=dt;
    if(!ready_||nextPlan_<=0){
        nextPlan_=.16f;
        auto cost=[&](float offset,float lift){
            const float pitch=std::clamp(user.elevation+lift,.05f,1.48f);
            const auto axis=axes(preferred+offset,pitch);
            const auto eye=frame_.look+axis.back*range(axis);
            const float rootBlock=obstruction(mesh,trees,robot.center,eye);
            const float bunnyBlock=obstruction(mesh,trees,rabbit.center,eye);
            return 3.f*std::max(rootBlock,bunnyBlock)+.85f*std::abs(offset)+1.8f*lift
                 +.42f*std::abs(offset-bearingOffset_)+.55f*std::abs(lift-lift_);
        };
        float bestOff=user.userHeading?0.f:bearingOffset_,bestLift=lift_,best=cost(bestOff,bestLift);
        const float normal=cost(0,0);
        if(normal<.01f||normal+.10f<best){best=normal;bestOff=bestLift=0;}
        if(best>.18f){
            for(float up:{0.f,.24f,.54f,.85f})for(float side:{0.f,-.45f,.45f,-.90f,.90f}){
                if(user.userHeading && side!=0.f)continue;
                const float s=cost(side,up);
                if(s+.10f<best){best=s;bestOff=side;bestLift=up;}
            }
        }
        bearingOffset_=bestOff;lift_=bestLift;
    }
    const float yawGoal=preferred+bearingOffset_, pitchGoal=std::clamp(user.elevation+lift_,.05f,1.48f);
    heading_=ready_?stepAngle(heading_,yawGoal,dt,1.9f):yawGoal;
    pitch_=ready_?stepAngle(pitch_,pitchGoal,dt,1.25f):pitchGoal;
    auto basis=axes(heading_,pitch_);
    const float ideal=range(basis);
    const float response=ideal>distance_?7.f:3.f;
    distance_=ready_?distance_+(ideal-distance_)*(-std::expm1(-response*dt)):ideal;
    // Smoothing gets the inner safe rectangle. Resizing, zooming and a
    // collision pull-in must still respect the larger hard viewport rectangle.
    float minimum=bothFit(basis,.95f,.94f);
    distance_=std::max(distance_,minimum);
    const Vec3 desired=frame_.look+basis.back*distance_;
    float safe=length(clearCamera(mesh,trees,frame_.look,desired)-frame_.look);
    if(safe<minimum){
        // Pulling straight in would crop a subject. Try a higher clear ray
        // on this same bearing, retaining the user's azimuth when dragging.
        for(float h=pitch_;h<1.48f;){
            h=std::min(1.48f,h+.07f);
            auto alt=axes(heading_,h);
            float floor=bothFit(alt,.95f,.94f), d=std::max(distance_,floor);
            float available=length(clearCamera(mesh,trees,frame_.look,frame_.look+alt.back*d)-frame_.look);
            if(available>=floor-.0001f){
                basis=alt;pitch_=h;minimum=floor;safe=available;break;
            }
        }
    }
    distance_=std::max(minimum,std::min(distance_,safe));
    frame_.eye=frame_.look+basis.back*distance_;
    ready_=true;
}
}
