#include "navigator.hpp"
#include <stdexcept>
#include <iostream>
using namespace fl;
void check(bool b,const char* m){if(!b)throw std::runtime_error(m);}
int main(){try{
    WorldMap map;CollisionWorld solid(map);Navigator nav(solid);
    for(auto& e:map.roads.edges){
        check(gap(e.at(-1),map.roads.node(e.from).p)<.0001f&&gap(e.at(e.length()+1),map.roads.node(e.to).p)<.0001f,"open endpoints");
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
    std::cout<<"PASS: road network, gate, continuous collision and reachable fallbacks\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
