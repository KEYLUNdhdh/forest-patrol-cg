#include "controllers.hpp"
#include <algorithm>
#include <limits>
namespace fl {
namespace {
float yaw(Vec3 v){return std::atan2(v.x,v.z);}
Vec3 dir(float a){return point(std::sin(a),std::cos(a));}
float turn(float a,float b,float max){return a+std::clamp(std::remainder(b-a,2*pi),-max,max);}
float unit(std::mt19937& rng){return float(rng()>>8)/16777216.f;}
float vonMisesNoise(float concentration,std::mt19937& rng){
    if(concentration<.05f)return (2.f*unit(rng)-1.f)*pi;
    const float a=1.f+std::sqrt(1.f+4.f*concentration*concentration);
    const float b=(a-std::sqrt(2.f*a))/(2.f*concentration);
    const float r=(1.f+b*b)/(2.f*b);
    for(;;){
        const float z=std::cos(pi*unit(rng));
        const float f=(1.f+r*z)/(r+z);
        const float c=concentration*(r-f);
        const float u=std::max(unit(rng),std::numeric_limits<float>::min());
        if(u<c*(2.f-c)||std::log(c/u)+1.f-c>=0.f){
            const float sign=unit(rng)<.5f?-1.f:1.f;
            return sign*std::acos(std::clamp(f,-1.f,1.f));
        }
    }
}
}
float sampleBcrwHeading(float previousHeading,float biasHeading,float persistence,
                        float concentration,std::mt19937& rng){
    persistence=std::clamp(persistence,0.f,1.f);
    concentration=std::max(0.f,concentration);
    const Vec3 mean=dir(previousHeading)*persistence+dir(biasHeading)*(1.f-persistence);
    const float center=length(mean)>.0001f?yaw(mean):previousHeading;
    return std::remainder(center+vonMisesNoise(concentration,rng),2.f*pi);
}
void RabbitController::reset(unsigned seed){
    *this=RabbitController{};
    rng.seed(seed);
    // Do not make every run leave the spawn with the same heading. Explicit
    // seeds remain reproducible; the interactive CLI supplies a fresh seed.
    heading=(unit(rng)*2.f-1.f)*pi;
    sampledHeading=heading;
    noiseTime=.25f+.55f*unit(rng);
}
Vec3 RabbitController::step(float dt,Vec3 at,Vec3 robot,const CollisionWorld& solid,bool guided,Vec3 guide,float speedFactor,bool pursued){
    auto set=[&](RabbitState s){if(state!=s){
        state=s;stateTime=0;waypointReady=false;waypointStall=waypointCheck=0;
        if(s==RabbitState::Flee){fleeAnchor=robot;fleeAnchorReady=true;}
    }};
    stateTime+=dt;float d=gap(at,robot);
    if(guided)set(RabbitState::Flee);
    else switch(state){
        case RabbitState::Wander:if(d<5)set(RabbitState::Alert);break;
        case RabbitState::Alert:if(d<3||(d<6.5f&&stateTime>.48f))set(RabbitState::Flee);else if(d>6.5f)set(RabbitState::Recover);break;
        case RabbitState::Flee:if(d>7.5f&&stateTime>.65f)set(RabbitState::Recover);break;
        case RabbitState::Recover:if(d<5)set(RabbitState::Alert);else if(stateTime>1.4f)set(RabbitState::Wander);break;
        case RabbitState::Caught:return {};
    }
    if(state==RabbitState::Flee&&!fleeAnchorReady){fleeAnchor=robot;fleeAnchorReady=true;}
    if(fleeAnchorReady&&gap(at,fleeAnchor)>12.f)fleeAnchorReady=false;
    if(!positionReady){lastAt=at;orbitOrigin=at;positionReady=true;}
    else {orbitTravel+=gap(at,lastAt);lastAt=at;}
    orbitClock+=dt;
    // Detect a genuine orbit by path length versus net displacement. The
    // previous angular-only guard missed larger circles around the robot.
    if(orbitClock>=2.5f&&orbitTravel>=4.0f&&gap(at,orbitOrigin)<3.2f){
        Vec3 escape=xz(at-robot);
        if(length(escape)<.2f)escape=dir(heading+pi*.5f);
        heading=yaw(escape);sampledHeading=heading;noiseTime=.25f+.4f*unit(rng);
        orbitOrigin=at;orbitTravel=0;orbitClock=0;turnAccum=0;turnClock=0;
        waypointReady=false;waypointStall=waypointCheck=0;
    }
    const Vec3 meadow=xz(point(15,32)-xz(at));
    const Vec3 away=xz(at-(fleeAnchorReady?fleeAnchor:robot));
    const float meadowDistance=length(meadow);
    Vec3 bias=meadowDistance>9.f?normalize(dir(heading)*.28f+normalize(meadow)*.72f)
                                 :normalize(dir(heading)*.72f+normalize(meadow)*.28f);
    // Start running as soon as pursuit is enabled, at every distance and
    // through the alert/recovery phases. Proximity still controls steering.
    const float fleePace=pursued?3.45f:2.75f;
    float pace=pursued||state==RabbitState::Flee?fleePace:state==RabbitState::Alert?0.f:1.12f;
    if(guided){
        const Vec3 toMeadow=normalize(xz(guide-at));
        if(d<6.f)bias=normalize(away*2.5f+toMeadow*.15f);
        else bias=toMeadow;
        pace=gap(at,guide)>.45f?3.85f:0;
    }else if(state==RabbitState::Flee){
        bias=normalize(away*1.25f+normalize(meadow)*.35f);
    }else if(fleeAnchorReady&&(state==RabbitState::Recover||d<10.f)){
        bias=normalize(away*.65f+normalize(meadow)*.55f+dir(heading)*.08f);
    }
    pace*=speedFactor;
    if(guided&&gap(at,guide)<=.45f){
        speed=0;waypointReady=false;return {};
    }

    auto chooseWaypoint=[&](Vec3 preferred){
        waypointReady=false;
        const float center=yaw(normalize(preferred));
        float bestProgress=-1e10f;
        const float remainingToGuide=guided?gap(at,guide):0.f;
        const bool guidedEscape=guided&&d<6.f;
        if(guided&&!guidedEscape&&solid.canSweep(at,guide,.24f)){
            waypoint=xz(guide);waypointReady=true;
            waypointDistance=remainingToGuide;waypointCheck=waypointStall=0;
            waypointState=state;waypointGuided=true;waypointPursued=pursued;waypointEscaping=false;
            return;
        }
        for(int attempt=0;attempt<24;++attempt){
            const float angle=sampleBcrwHeading(heading,center,.10f,4.5f,rng);
            const float distance=6.f+9.f*unit(rng);
            Vec3 candidate=xz(at+dir(angle)*distance);
            candidate.x=std::clamp(candidate.x,-48.f,48.f);
            candidate.z=std::clamp(candidate.z,-48.f,48.f);
            const bool advancesGuide=!guided||gap(candidate,guide)+.35f<gap(at,guide);
            const bool followsMeadow=guided||pursued||state==RabbitState::Flee||meadowDistance<=9.f||
                                     dot(normalize(xz(candidate-at)),normalize(meadow))>-.05f;
            const bool maintainsSeparation=guided||!fleeAnchorReady||state==RabbitState::Flee||
                                           gap(candidate,fleeAnchor)>=7.5f;
            if(gap(at,candidate)>3.f&&advancesGuide&&followsMeadow&&maintainsSeparation&&solid.canSweep(at,candidate,.24f)){
                const float progress=guided?remainingToGuide-gap(candidate,guide)+
                    .12f*dot(normalize(xz(candidate-at)),normalize(preferred)):0.f;
                if(!waypointReady||progress>bestProgress){
                    waypoint=candidate;waypointReady=true;bestProgress=progress;
                }
                if(!guided)break;
            }
        }
        if(!waypointReady){
            bestProgress=-1e10f;
            for(float offset:{0.f,.38f,-.38f,.76f,-.76f,1.24f,-1.24f,1.8f,-1.8f,pi}){
                Vec3 candidate=xz(at+dir(center+offset)*4.f);
                const bool advancesGuide=!guided||gap(candidate,guide)+.15f<gap(at,guide);
                const bool followsMeadow=guided||pursued||state==RabbitState::Flee||meadowDistance<=9.f||
                                         dot(normalize(xz(candidate-at)),normalize(meadow))>-.05f;
                const bool maintainsSeparation=guided||!fleeAnchorReady||state==RabbitState::Flee||
                                               gap(candidate,fleeAnchor)>=7.5f;
                if(advancesGuide&&followsMeadow&&maintainsSeparation&&solid.canSweep(at,candidate,.24f)){
                    const float progress=guided?remainingToGuide-gap(candidate,guide)+
                        .12f*dot(normalize(xz(candidate-at)),normalize(preferred)):0.f;
                    if(!waypointReady||progress>bestProgress){
                        waypoint=candidate;waypointReady=true;bestProgress=progress;
                    }
                    if(!guided)break;
                }
            }
        }
        if(waypointReady){
            waypointDistance=gap(at,waypoint);waypointCheck=waypointStall=0;
            waypointState=state;waypointGuided=guided;waypointPursued=pursued;
            waypointEscaping=guided&&d<6.f;
        }
    };

    const bool useRandomWaypoint=!guided&&!pursued&&state!=RabbitState::Flee;
    if(!guided&&!useRandomWaypoint)waypointReady=false;
    bool replaceWaypoint=(guided||useRandomWaypoint)&&
        (!waypointReady||waypointState!=state||waypointGuided!=guided||waypointPursued!=pursued||gap(at,waypoint)<1.15f);
    if(waypointReady&&gap(at,waypoint)>1.5f&&!solid.canSweep(at,waypoint,.24f))replaceWaypoint=true;
    if(waypointReady&&guided)replaceWaypoint=replaceWaypoint||(d<6.f)!=waypointEscaping;
    if(waypointReady&&!replaceWaypoint){
        waypointCheck+=dt;
        if(waypointCheck>=.5f){
            const float remaining=gap(at,waypoint);
            if(waypointDistance-remaining>.16f)waypointStall=0;
            else waypointStall+=waypointCheck;
            waypointDistance=remaining;waypointCheck=0;
            if(waypointStall>=1.75f)replaceWaypoint=true;
        }
    }
    if(replaceWaypoint)chooseWaypoint(bias);
    Vec3 target=waypointReady?normalize(xz(waypoint-at)):normalize(bias);
    for(Vec3 axis:{point(1,0),point(-1,0),point(0,1),point(0,-1)})
        target=normalize(target-axis*std::clamp((dot(at,axis)-50.f)*.23f,0.f,2.f));

    noiseTime-=dt;
    if(noiseTime<=0||replaceWaypoint){
        if(guided||state==RabbitState::Flee)sampledHeading=yaw(target);
        else if(pursued)sampledHeading=sampleBcrwHeading(heading,yaw(target),.78f,14.f,rng);
        else sampledHeading=sampleBcrwHeading(heading,yaw(target),.62f,3.8f,rng);
        noiseTime=.34f+.38f*unit(rng);
    }
    float selected=sampledHeading,best=-1e10f;
    for(float offset:{0.f,.38f,-.38f,.76f,-.76f,1.24f,-1.24f,1.8f,-1.8f,2.55f,-2.55f,pi}){
        Vec3 v=dir(sampledHeading+offset);
        if(!solid.canSweep(at,at+v*(.75f+.32f*pace),.24f))continue;
        const float score=.52f*dot(v,target)+.36f*dot(v,dir(sampledHeading))+.12f*dot(v,dir(heading));
        if(score>best){best=score;selected=sampledHeading+offset;}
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
            heading=(unit(rng)*2.f-1.f)*pi;
            sampledHeading=heading;noiseTime=.2f+.4f*unit(rng);
            turnOrigin=at;turnAccum=0;turnClock=0;
            waypointReady=false;waypointStall=waypointCheck=0;
        }else{
            turnOrigin=at;turnAccum=0;turnClock=0;
        }
    }
    speed+=std::clamp(pace-speed,-dt*7,dt*5);
    return best<-1e8f?Vec3{}:dir(heading)*speed;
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
