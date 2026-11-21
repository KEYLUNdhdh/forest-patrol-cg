#include "navigator.hpp"
#include <stdexcept>
#include <iostream>
using namespace fl;
void check(bool b,const char* m){if(!b)throw std::runtime_error(m);}
int main(){try{
    WorldMap map;CollisionWorld solid(map);Navigator nav(solid);
    WorldMap bare;bare.instances.clear();CollisionWorld edge(bare);
    for(auto& f:WorldMap::rim()){
        for(float radius:{.24f,.50f,.775f}){
            Vec3 foot=f.outward*f.distance,inside=foot-f.outward*4;
            auto stop=edge.moveAndSlide(inside,f.outward*8,radius);
            check(std::abs(WorldMap::rimDistance(stop)+radius)<.015f,"contact does not match visible rim");
            check(WorldMap::ground(foot+f.outward*2).y-WorldMap::ground(foot).y>1,"no visible steep face");
            check(edge.canSweep(inside,foot-f.outward*(radius+.04f),radius),"invisible obstacle before rim");
        }
    }
    for(auto& e:map.roads.edges){
        check(gap(e.at(-1),map.roads.node(e.from).p)<.0001f&&gap(e.at(e.length()+1),map.roads.node(e.to).p)<.0001f,"open endpoints");
        for(float s=0;s+.2f<e.length();s+=.2f)check(std::abs(gap(e.at(s),e.at(s+.2f))-.2f)<.004f,"arc-length speed");
        for(size_t i=1;i<e.samples.size();++i)check(solid.canSweep(e.samples[i-1],e.samples[i],.775f),"road intersects obstacle");
    }
    Vec3 a=point(-29,-24),b=point(-22,-10);
    check(!solid.canSweep(a,b,.5f)&&!solid.segmentClear(a,b),"south fence blocks shortcut");
    check(solid.canSweep(a,point(-16,-24),.775f),"gate obstructed");
    auto slide=solid.moveAndSlide(point(-30,-17),point(5,7),.5f);
    check(slide.x>-26&&slide.z<-15.5&&solid.canSweep(slide,slide,.5f),"swept sliding");
    auto run=nav.plan(a,b,.5f);check(run.complete()&&run.expanded>0,"farm A*");
    for(auto p:run.points){check(solid.canSweep(a,p,.5f),"smoothing cuts wall");a=p;}
    check(gap(a,b)<.001f,"wrong goal");
    auto blocked=nav.plan(b,point(-35,-30),.5f);
    check(blocked.status==Reach::BlockedGoal&&!blocked.points.empty(),"blocked goal fallback");
    // Two aligned fences leave only 0.8 units clear. The world rim seals either end.
    WorldMap split;split.instances.clear();
    split.place(Prop::Fence,point(0,-30.2f),.15f,29.8f);split.place(Prop::Fence,point(0,30.2f),.15f,29.8f);
    CollisionWorld narrow(split);Navigator other(narrow);
    check(narrow.canSweep(point(-2,0),point(2,0),.24f)&&!narrow.canSweep(point(-2,0),point(2,0),.5f),"footprint width");
    auto no=other.plan(point(-2,0),point(2,0),.5f);
    check(no.status==Reach::Unreachable&&!no.points.empty()&&no.points.back().x<0,"isolated goal");
    WorldMap corner;corner.instances.clear();
    corner.place(Prop::Crate,point(.5f,-.5f),.49f,.49f);
    corner.place(Prop::Crate,point(-.5f,.5f),.49f,.49f);
    CollisionWorld elbow(corner);Navigator corners(elbow);
    auto from=point(-.5f,-.5f),to=point(.5f,.5f);auto around=corners.plan(from,to,.16f);
    check(!elbow.canSweep(from,to,.16f)&&around.complete()&&around.expanded>0,"diagonal corner cut");
    float travelled=0;for(auto p:around.points){check(elbow.canSweep(from,p,.16f),"smoothed across corner");travelled+=gap(from,p);from=p;}
    check(travelled>2,"path skipped both corner obstacles");
    std::cout<<"PASS: road network, gate, continuous collision and reachable fallbacks\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
