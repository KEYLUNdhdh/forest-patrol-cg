#pragma once
#include "composition.hpp"
#include "forest.hpp"

namespace fl {
struct TreeFade {
    static constexpr float fadedOpacity=.25f, fadeOut=.20f, fadeIn=.40f;
    struct State { float opacity=1.f, hold=0.f; bool blocked=false; };
    std::vector<State> states;
    void reset(std::size_t n){states.assign(n,{});}
    void update(const Mesh&,const std::vector<TreeRange>&,const Framing&,const CameraSubjects&,float dt,bool includeRabbit);
};
}
