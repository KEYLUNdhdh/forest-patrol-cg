#pragma once
#include "forest.hpp"
#include <algorithm>

namespace fl {
struct Framing {Vec3 eye{}, look{};};
// World-space poses as displayed, including any player-applied body rotation.
// Camera composition deliberately has no access to the locomotion state.
struct CameraSubjects {Vec3 robotFeet, rabbitFeet; float robotYaw, scale;};
struct OrbitInput {
    float distance=7.0f, elevation=.23f, heading=.86f;
    bool userHeading=false;
    bool shoulder=false;
};
class Composition {
    bool ready_=false;
    float heading_=0, pitch_=0, distance_=0, nextPlan_=0;
    float bearingOffset_=0, lift_=0;
    Framing frame_;
public:
    void reset(){ready_=false;nextPlan_=bearingOffset_=lift_=0;}
    float heading() const {return heading_;}
    float pitch() const {return pitch_;}
    const Framing& frame()const{return frame_;}
    void update(const CameraSubjects&,const OrbitInput&,float aspect,float dt,
                const Mesh&,const std::vector<TreeRange>&);
};
// Shared by the screen-space fit and the actual perspective projection.
inline float halfFovTangent(float aspect){return std::tan(.42f)/std::min(1.f,aspect);}
float compositionFarPlane(const Framing&,const CameraSubjects&);
}
