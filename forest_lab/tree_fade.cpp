#include "tree_fade.hpp"
#include <array>

namespace fl {
namespace {
struct Sight {Vec3 delta; bool active;};
bool hitsBounds(Vec3 p,Vec3 d,const TreeRange& box){
    float enter=0,leave=1;
    auto slab=[&](float x,float v,float lo,float hi){
        if(std::abs(v)<1e-7f)return x>=lo&&x<=hi;
        float a=(lo-x)/v,b=(hi-x)/v;if(a>b)std::swap(a,b);
        enter=std::max(enter,a);leave=std::min(leave,b);return enter<=leave;
    };
    return slab(p.x,d.x,box.min.x,box.max.x)&&slab(p.y,d.y,box.min.y,box.max.y)&&slab(p.z,d.z,box.min.z,box.max.z);
}
bool blocks(const Mesh& m,const TreeRange& box,Vec3 eye,const std::array<Sight,10>& rays){
    for(const auto& ray:rays){
        if(!ray.active||!hitsBounds(eye,ray.delta,box))continue;
        for(std::size_t i=box.first;i<box.last;i+=3){
            const Vec3 a=m.vertices[i].pos;
            const Vec3 ab=m.vertices[i+1].pos-a,ac=m.vertices[i+2].pos-a;
            const Vec3 h=cross(ray.delta,ac);const float det=dot(ab,h);
            if(std::abs(det)<1e-7f)continue;
            const Vec3 s=eye-a;const float u=dot(s,h)/det;
            if(u<0||u>1)continue;
            const Vec3 q=cross(s,ab);const float v=dot(ray.delta,q)/det;
            if(v<0||u+v>1)continue;
            const float t=dot(ac,q)/det;
            if(t>1e-5f&&t<.99999f)return true;
        }
    }
    return false;
}
}
void TreeFade::update(const Mesh& mesh,const std::vector<TreeRange>& trees,const Framing& f,const CameraSubjects& s,float dt,SightTargets targets){
    if(states.size()!=trees.size())reset(trees.size());
    const Vec3 forward=normalize(f.look-f.eye);
    Vec3 side=normalize(cross(forward,{0,1,0}));
    if(length(side)<.5f)side={1,0,0};
    std::array<Sight,10> rays{};
    auto sample=[&](int i,Vec3 target){
        Vec3 delta=target-f.eye;rays[i]={delta,dot(delta,forward)>.04f};
    };
    auto actor=[&](int k,Vec3 feet,float height,float radius){
        const Vec3 mid=feet+Vec3{0,height*.53f,0};
        sample(k,mid);sample(k+1,feet+Vec3{0,height*.91f,0});
        sample(k+2,feet+Vec3{0,height*.18f,0});
        sample(k+3,mid+side*radius);sample(k+4,mid-side*radius);
    };
    if(targets!=SightTargets::Rabbit)actor(0,s.robotFeet,1.95f*s.scale,.40f*s.scale);
    if(targets!=SightTargets::Robot)actor(5,s.rabbitFeet,.74f,.23f);
    dt=std::max(0.f,dt);
    for(std::size_t i=0;i<trees.size();++i){
        auto& state=states[i];
        state.blocked=blocks(mesh,trees[i],f.eye,rays);
        if(state.blocked) {
            state.opacity=std::max(fadedOpacity,state.opacity-dt*(1-fadedOpacity)/fadeOut);
            state.hold=.035f; // Don't flash opaque between two neighbouring twigs.
        } else {
            const float elapsed=std::max(0.f,dt-state.hold);
            state.hold=std::max(0.f,state.hold-dt);
            state.opacity=std::min(1.f,state.opacity+elapsed*(1-fadedOpacity)/fadeIn);
        }
    }
}
}
