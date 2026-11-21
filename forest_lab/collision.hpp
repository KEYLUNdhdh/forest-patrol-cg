#pragma once
#include "world.hpp"
namespace fl {
struct SweepHit {float t=1; Vec3 normal{}; bool hit=false;};
class CollisionWorld {
    const WorldMap& map_;
    std::array<std::vector<int>,256> buckets_;
    SweepHit sweep(Vec3 a,Vec3 b,float r) const;
public:
    explicit CollisionWorld(const WorldMap&);
    bool canSweep(Vec3 a,Vec3 b,float r) const {return !sweep(xz(a),xz(b),r).hit;}
    bool segmentClear(Vec3 a,Vec3 b) const {return canSweep(a,b,0);}
    Vec3 moveAndSlide(Vec3 p,Vec3 displacement,float r) const;
};
}
