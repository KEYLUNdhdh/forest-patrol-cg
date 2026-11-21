#pragma once
#include "collision.hpp"
namespace fl {
enum class Reach { Success, AlreadyThere, BlockedGoal, Unreachable };
struct PathResult {
    Reach status=Reach::Unreachable;
    std::vector<Vec3> points; // may end at a reachable fallback on failure
    int expanded=0;
    bool complete()const{return status==Reach::Success||status==Reach::AlreadyThere;}
};
class Navigator {
    const CollisionWorld& solids_;
    float gridRadius_=-1;
    std::vector<unsigned char> walk_,links_;
    void prepare(float radius);
public:
    explicit Navigator(const CollisionWorld& c):solids_(c){}
    PathResult plan(Vec3 start,Vec3 goal,float radius);
};
}
