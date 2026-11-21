#include <algorithm>
#include "collision.hpp"
namespace fl {
namespace {
int bin(float v){return std::clamp(int(std::floor((v+64)/8)),0,15);}
}
CollisionWorld::CollisionWorld(const WorldMap& m):map_(m){
    for(const auto& o:m.instances)
        for(int z=bin(o.p.z-o.hz);z<=bin(o.p.z+o.hz);++z)
            for(int x=bin(o.p.x-o.hx);x<=bin(o.p.x+o.hx);++x)buckets_[16*z+x].push_back(o.id);
}
SweepHit CollisionWorld::sweep(Vec3 a,Vec3 b,float r) const {
    SweepHit hit;const Vec3 d=b-a;const float d2=dot(d,d);
    auto record=[&](float t,Vec3 n){if(t>=0&&t<=hit.t){hit={t,n,true};}};
    // Interior triangles have grade below .20. The outer ramp starts at walkHalf.
    const float limit=WorldMap::walkHalf-r;
    for(Vec3 n:{point(1,0),point(-1,0),point(0,1),point(0,-1)}){
        float start=dot(a,n),speed=dot(d,n);
        if(start>limit)record(0,-n);
        else if(speed>0&&start+speed>limit)record((limit-start)/speed,-n);
    }
    auto circle=[&](Vec3 c,float radius){
        Vec3 q=a-c;float k=dot(q,q)-radius*radius,qd=dot(q,d);
        if(k<0){record(0,normalize(q));return;}
        if(d2<1e-14f||qd>=0)return;
        float det=qd*qd-d2*k;
        if(det<0)return;
        float t=k/(-qd+std::sqrt(det)); // stable near first contact
        record(t,normalize(q+d*t));
    };
    for(int z=bin(std::min(a.z,b.z)-r);z<=bin(std::max(a.z,b.z)+r);++z)
     for(int x=bin(std::min(a.x,b.x)-r);x<=bin(std::max(a.x,b.x)+r);++x)
      for(int id:buckets_[16*z+x]){
        const auto& o=map_.instances[id];const Vec3 c=xz(o.p);
        if(o.round()){circle(c,o.hx+r);continue;}
        Vec3 q=a-c;
        float ex=std::max(0.f,std::abs(q.x)-o.hx),ez=std::max(0.f,std::abs(q.z)-o.hz);
        if((std::abs(q.x)<o.hx&&std::abs(q.z)<o.hz)||ex*ex+ez*ez<r*r){record(0,{});continue;}
        // Minkowski sum of a box and a disc: four straight faces and round corners.
        for(float sign:{-1.f,1.f}){
            if(sign*d.x<0){
                float t=(sign*(o.hx+r)-q.x)/d.x;
                if(std::abs(q.z+t*d.z)<=o.hz)record(t,point(sign,0));
            }
            if(sign*d.z<0){
                float t=(sign*(o.hz+r)-q.z)/d.z;
                if(std::abs(q.x+t*d.x)<=o.hx)record(t,point(0,sign));
            }
            if(r>0)for(float side:{-1.f,1.f})circle(c+point(sign*o.hx,side*o.hz),r);
        }
      }
    return hit;
}
Vec3 CollisionWorld::moveAndSlide(Vec3 p,Vec3 v,float r) const {
    p=xz(p);v=xz(v);
    for(int i=0;i<3&&dot(v,v)>1e-12f;++i){
        auto h=sweep(p,p+v,r);if(!h.hit){p+=v;break;}
        float t=std::max(0.f,h.t-.001f/length(v));p+=v*t;v=v*(1-t);
        if(length(h.normal)<.5f)break;
        v=v-h.normal*std::min(0.f,dot(v,h.normal));
    }
    return WorldMap::ground(p);
}
}
