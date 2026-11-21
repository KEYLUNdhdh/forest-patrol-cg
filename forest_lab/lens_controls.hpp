#pragma once
#include "composition.hpp"

namespace fl {
enum class View { Rabbit, Front, Side, Top, Free, Follow, Overview };

// Discrete lens selection and pointer ownership. Free flight and orthographic
// inspection have no dynamic orbit input; they own their own view transforms.
struct LensControls {
    View view;
    static constexpr float defaultElevation=.23f, defaultDistance=7.35f;
    float heading=.86f, elevation=defaultElevation, distance=defaultDistance;
    bool overrideAngle=false;
    float overviewYaw=.16f,overviewPitch=1.04f,overviewSpan=25.7f;
    explicit LensControls(View initial):view(initial){}
    bool dynamic() const {return view==View::Rabbit||view==View::Follow;}
    void select(View next) {
        view=next;overrideAngle=false;
        elevation=next==View::Follow?.34f:defaultElevation;
    }
    void orbit(float dx,float dy,float currentYaw,float currentPitch) {
        if(view==View::Overview){
            overviewYaw=std::remainder(overviewYaw+dx,2*pi);
            overviewPitch=std::clamp(overviewPitch+dy,.48f,1.52f);return;
        }
        if(!dynamic()||(!dx&&!dy))return;
        if(!overrideAngle){heading=currentYaw;elevation=currentPitch;}
        overrideAngle=true;
        heading=std::remainder(heading+dx,2*pi);
        elevation=std::clamp(elevation+dy,.05f,1.49f);
    }
    void scroll(float steps){
        if(view==View::Overview)overviewSpan=std::clamp(overviewSpan*std::exp(-steps*.12f),8.f,46.f);
        else if(dynamic())distance=std::max(2.7f,distance-steps*.53f);
    }
    OrbitInput input() const {
        const bool shoulder=view==View::Follow;
        return {distance,shoulder&&!overrideAngle?.34f:elevation,heading,overrideAngle,shoulder};
    }
};
}
