#include "controllers.hpp"
#include <algorithm>
namespace fl {
namespace {
float yaw(Vec3 v){return std::atan2(v.x,v.z);}
Vec3 dir(float a){return point(std::sin(a),std::cos(a));}
float turn(float a,float b,float max){return a+std::clamp(std::remainder(b-a,2*pi),-max,max);}
}
void RabbitController::reset(unsigned seed){
    *this=RabbitController{};
    rng.seed(seed);
    auto unit=[&](){return float(rng()>>8)/16777216.f;};
    // Do not make every run leave the spawn with the same heading. Explicit
    // seeds remain reproducible; the interactive CLI supplies a fresh seed.
    heading=(unit()*2.f-1.f)*pi;
    intent=(unit()-.5f)*1.6f;
    noiseTime=.25f+.55f*unit();
}
Vec3 RabbitController::step(float dt,Vec3 at,Vec3 robot,const CollisionWorld& solid,bool guided,Vec3 guide,float speedFactor,bool pursued){
    auto set=[&](RabbitState s){if(state!=s){state=s;stateTime=0;}};
    stateTime+=dt;float d=gap(at,robot);
    switch(state){
        case RabbitState::Wander:if(d<5)set(RabbitState::Alert);break;
        case RabbitState::Alert:if(d<3||(d<6.5f&&stateTime>.48f))set(RabbitState::Flee);else if(d>6.5f)set(RabbitState::Recover);break;
        case RabbitState::Flee:if(d>7.5f&&stateTime>.65f)set(RabbitState::Recover);break;
        case RabbitState::Recover:if(d<5)set(RabbitState::Alert);else if(stateTime>1.4f)set(RabbitState::Wander);break;
        case RabbitState::Caught:return {};
    }
    noiseTime-=dt;
    auto unit=[&](){return float(rng()>>8)/16777216.f;};
    if(!positionReady){lastAt=at;orbitOrigin=at;positionReady=true;}
    else {orbitTravel+=gap(at,lastAt);lastAt=at;}
    orbitClock+=dt;
    // Detect a genuine orbit by path length versus net displacement. The
    // previous angular-only guard missed larger circles around the robot.
    if(orbitClock>=2.5f&&orbitTravel>=4.0f&&gap(at,orbitOrigin)<3.2f){
        Vec3 escape=xz(at-robot);
        if(length(escape)<.2f)escape=dir(heading+pi*.5f);
        heading=yaw(escape);omega=0;intent=0;noiseTime=.25f+.4f*unit();
        orbitOrigin=at;orbitTravel=0;orbitClock=0;turnAccum=0;turnClock=0;
    }
    if(noiseTime<=0){noiseTime=.28f+.42f*unit();intent=(unit()-.5f)*1.25f;}
    omega+=(intent-omega)*(-std::expm1(-dt/.42f));
    Vec3 meadow=point(15,32)-xz(at);
    Vec3 desired=dir(heading+omega*dt);
    // Small angular change per simulation step, not a fresh heading every frame.
    desired+=normalize(meadow)*(dt*std::clamp((length(meadow)-9)*.028f,0.f,1.7f));
    // Start running as soon as pursuit is enabled, at every distance and
    // through the alert/recovery phases. Proximity still controls steering.
    const float fleePace=pursued?3.45f:2.75f;
    float pace=pursued||state==RabbitState::Flee?fleePace:state==RabbitState::Alert?0.f:1.12f;
    if(state==RabbitState::Flee){
        // Escape must dominate the old heading. Blending a large amount of
        // tangential inertia made the rabbit orbit a nearby robot instead of
        // increasing its separation from it.
        const Vec3 away=normalize(xz(at-robot));
        desired=normalize(away*1.25f+normalize(meadow)*.35f+dir(heading)*.08f);
    }
    if(guided){
        // Farm showcase guidance used to overwrite Flee completely. When the
        // robot was close, the rabbit then followed a tangent around fences
        // instead of increasing separation, producing the visible loop.
        const Vec3 toMeadow=normalize(xz(guide-at));
        const Vec3 away=normalize(xz(at-robot));
        const float separation=gap(at,robot);
        if(separation<6.f) desired=normalize(away*2.5f+toMeadow*.15f);
        else desired=toMeadow;
        pace=gap(at,guide)>.45f?3.85f:0;
        set(RabbitState::Flee);
    }
    pace*=speedFactor;
    for(Vec3 axis:{point(1,0),point(-1,0),point(0,1),point(0,-1)})
        desired=desired-axis*std::clamp((dot(at,axis)-50.f)*.23f,0.f,2.f);
    const float aim=yaw(desired);float selected=aim,best=-1e10f;
    for(float offset:{0.f,.38f,-.38f,.76f,-.76f,1.24f,-1.24f,1.8f,-1.8f,2.55f,-2.55f,pi}){
        Vec3 v=dir(aim+offset);
        if(!solid.canSweep(at,at+v*(.75f+.32f*pace),.24f))continue;
        float score=dot(v,normalize(desired))+.17f*dot(v,dir(heading));
        if(score>best){best=score;selected=aim+offset;}
    }
    const float oldHeading=heading;
    heading=turn(heading,selected,dt*(state==RabbitState::Flee?4.6f:2.7f));
    if(!turnOriginReady){turnOrigin=at;turnOriginReady=true;}
    turnAccum+=std::abs(std::remainder(heading-oldHeading,2*pi));
    turnClock+=dt;
    // A local obstacle can make the short-horizon candidate scorer choose
    // the same tangent direction repeatedly. Break that orbit instead of
    // letting the rabbit draw circles around one point forever.
    if(turnClock>2.4f){
        if(turnAccum>4.6f&&gap(at,turnOrigin)<1.6f){
            heading=(unit()*2.f-1.f)*pi;
            omega=0;intent=0;noiseTime=.2f+.4f*unit();
            turnOrigin=at;turnAccum=0;turnClock=0;
        }else{
            turnOrigin=at;turnAccum=0;turnClock=0;
        }
    }
    speed+=std::clamp(pace-speed,-dt*7,dt*5);
    return dir(heading)*(best<-1e8f?0:speed);
}
Vec3 RouteFollower::steer(float dt,Vec3 at,Vec3 target,float r,const CollisionWorld& c,Navigator& nav){
    age+=dt;progressTime+=dt;
    if(progressTime>=.40f){stalled=(initialized&&next<route.points.size()&&gap(at,lastSample)<.10f)?stalled+progressTime:0;
        lastSample=at;progressTime=0;}
    bool blocked=initialized&&next<route.points.size()&&!c.canSweep(at,route.points[next],r);
    float moved=gap(goal,target);
    const char* why=!initialized?"new goal":nullptr;
    if(age>=.22f&&(blocked||stalled>=.8f))why=blocked?"segment blocked":"no progress";
    if(age>=.75f&&moved>=1.5f)why="target moved";
    if(age>=.75f&&route.complete()&&next>=route.points.size()&&gap(at,target)>.15f&&!c.canSweep(at,target,r))why="endpoint obstructed";
    if(initialized&&!route.complete()&&age>=.75f&&moved>.20f&&c.canSweep(at,target,r))why="access opened";
    // Losing line of sight is not proof that the target remains disconnected:
    // a short step out of a rabbit-only gap can open a detour behind a wall.
    // Only retry a changed, standable goal; do not poll A* for a stationary one.
    if(!why&&waiting()&&age>=1.5f&&moved>.002f&&c.canSweep(target,target,r))why="access recheck";
    if(why){route=nav.plan(at,target,r);next=0;goal=target;age=stalled=0;initialized=true;
        ++plans;expanded=route.expanded;reason=why;}
    // The rabbit may move a little every tick: compare to the last planned goal,
    // and repair the final segment only when its full width still fits.
    if(route.complete()&&!route.points.empty()){
        auto k=route.points.size()-1;Vec3 from=k<=next?at:route.points[k-1];
        if(c.canSweep(from,target,r)){route.points[k]=xz(target);if(next>k&&gap(at,target)>.15f)next=k;}
    }
    while(next<route.points.size()&&gap(at,route.points[next])<.12f&&
          (next+1==route.points.size()||c.canSweep(at,route.points[next+1],r)))++next;
    while(next+1<route.points.size()&&c.canSweep(at,route.points[next+1],r))++next;
    return next<route.points.size()?xz(route.points[next]-at):Vec3{};
}
void PatrolController::enter(Vec3 at,const RoadGraph& roads,Navigator& nav,float radius){
    joining=true;metres=0;
    std::vector<const RoadNode*> nodes;
    for(auto& n:roads.nodes)if(n.id!=Place::West)nodes.push_back(&n);
    std::stable_sort(nodes.begin(),nodes.end(),[&](auto a,auto b){return gap(at,a->p)<gap(at,b->p);});
    for(auto n:nodes)if(nav.plan(at,n->p,radius).complete()){joinNode=n->id;break;}
    for(int i=0;i<static_cast<int>(trip.size());++i){auto l=trip[i];auto& e=roads.edges[l.edge];
        if((l.reverse?e.to:e.from)==joinNode){leg=i;break;}}
}
Vec3 PatrolController::steer(float dt,Vec3 at,float r,const WorldMap& w,const CollisionWorld& c,Navigator& nav,RouteFollower& f){
    if(joining){
        Vec3 p=w.roads.node(joinNode).p;
        if(gap(at,p)>.13f)return f.steer(dt,at,p,r,c,nav);
        joining=false;f.clear();
    }
    auto l=trip[leg];auto& e=w.roads.edges[l.edge];
    auto sample=[&](float m){return e.at(l.reverse?e.length()-m:m);};
    // Advance arc length only as the body reaches its current lookahead.
    while(metres<e.length()&&gap(at,sample(metres))<.72f)metres=std::min(e.length(),metres+.15f);
    if(metres>=e.length()&&gap(at,sample(metres))<.15f){
        lastPlace=l.reverse?e.from:e.to;++visits;leg=(leg+1)%trip.size();metres=0;return {};
    }
    return xz(sample(metres>=e.length()?e.length():metres)-at);
}
}
