#pragma once
#include "geometry.hpp"
#include <algorithm>

namespace fl {
struct Framing {Vec3 eye{}, look{};};
// World-space poses as displayed, including any player-applied body rotation.
// Camera composition deliberately has no access to the locomotion state.
struct CameraSubjects {Vec3 robotFeet, rabbitFeet; float robotYaw, scale; float rabbitYaw=0.f, rabbitHop=0.f;};
struct OrbitInput {
    float distance=7.0f, elevation=.23f, heading=.86f;
    bool userHeading=false;
    bool shoulder=false;
};
class Composition {
    bool ready_=false,wasRabbit_=false;
    float heading_=0, pitch_=0, distance_=0;
    float sightYaw_=0,sightPitch_=0;
    Framing frame_;
    void trackOverShoulder(const CameraSubjects&,const OrbitInput&,float aspect,float dt);
public:
    void reset(){ready_=false;}
    float heading() const {return heading_;}
    float pitch() const {return pitch_;}
    const Framing& frame()const{return frame_;}
    void update(const CameraSubjects&,const OrbitInput&,float aspect,float dt);
};
// Shared by the screen-space fit and the actual perspective projection.
inline float halfFovTangent(float aspect){return std::tan(.42f)/std::min(1.f,aspect);}
float compositionFarPlane(const Framing&,const CameraSubjects&,bool shoulder);
}
