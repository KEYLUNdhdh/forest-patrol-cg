#include "motion.hpp"
#include <algorithm>
namespace fl {
Motion::Motion(const WorldMap& w,const CollisionWorld& c,unsigned seed):world_(w),solid_(c),nav_(c),seed_(seed){reset();}
void Motion::reset(bool farmRun){
    ++forecastEpoch_;robotVelocity_={};
    mode=Mode::Manual;chaseState=ChaseState::Seeking;
    radius_=.5f;robotSpeed_=headStart_=0;remainder_=0;bumps=0;farmRun_=farmRun;guideReleased_=false;
    bunny.reset(seed_);patrol={};follower.clear();
    robot={WorldMap::ground(world_.robotSpawn),-2.49f};
    rabbit={WorldMap::ground(farmRun?point(-22,-10):world_.rabbitSpawn),bunny.heading};
    speedSteps_={4,4};
    rabbitTrail_.reset(rabbit.position);
    motionYaw_=robot.yaw;
}
void Motion::setMode(Mode next){
    if(next==mode&&!(mode==Mode::Chase&&chaseState==ChaseState::Caught))return;
    if(bunny.state==RabbitState::Caught){bunny.state=RabbitState::Recover;bunny.stateTime=0;bunny.speed=0;farmRun_=false;}
    headStart_=next==Mode::Chase&&gap(robot.position,rabbit.position)<1.15f?1.35f:0;
    mode=next;chaseState=ChaseState::Seeking;follower.clear();++forecastEpoch_;
    if(mode==Mode::Patrol)patrol.enter(robot.position,world_.roads,nav_,radius_);
    if(mode==Mode::Chase&&farmRun_)guideReleased_=true;
}
void Motion::adjustSpeed(Mover actor,int steps){
    auto& value=speedSteps_[static_cast<size_t>(actor)];
    int updated=std::clamp(value+std::clamp(steps,-8,8),1,8);
    if(updated!=value){value=updated;++forecastEpoch_;}
}
bool Motion::setScale(float s){
    float r=s*.5f;if(std::abs(radius_-r)<1e-6f)return true;
    if(!solid_.canSweep(robot.position,robot.position,r))return false;
    if(std::ceil(r*16)!=std::ceil(radius_*16))follower.clear();
    radius_=r;++forecastEpoch_;return true;
}
const char* Motion::status() const {
    if(mode==Mode::Manual)return "MANUAL";
    if(mode==Mode::Patrol)return "PATROL";
    return chaseState==ChaseState::Caught?"CHASE: CAUGHT":chaseState==ChaseState::WaitingForAccess?"CHASE: WAITING":"CHASE: PURSUING";
}
void Motion::update(float dt,Vec3 input){
    if(!std::isfinite(dt)||dt<=0)return;
    constexpr double step=1./120;remainder_+=std::min(double(dt),.25);
    while(remainder_>=step){tick(float(step),input);remainder_-=step;}
}
Vec3 Motion::advanceRabbit(RabbitController& controller,Vec3 at,Vec3 player,float dt)const{
    if((farmRun_&&!guideReleased_)||controller.state==RabbitState::Caught)return at;
    Vec3 v=controller.step(dt,at,player,solid_,farmRun_,world_.roads.node(Place::Meadow).p,speedFactor(Mover::Rabbit),mode==Mode::Chase);
    return solid_.moveAndSlide(at,v*dt,.24f);
}
bool Motion::withinCapture(Vec3 player,Vec3 target)const{
    return gap(player,target)<=catchRadius&&std::abs(player.y-target.y)<.48f&&solid_.segmentClear(player,target);
}
RabbitPrediction Motion::predictRabbit()const{
    RabbitPrediction out;
    auto shadow=bunny; // includes the PRNG, noise clock, angular inertia and alert timers
    Vec3 player=robot.position;
    out.points[0]=rabbit.position;
    constexpr float dt=1.f/120;
    for(size_t i=1;i<out.points.size();++i){
        out.points[i]=advanceRabbit(shadow,out.points[i-1],player,dt);
        // Same ordering as tick(): the rabbit observes the start-of-step player.
        // Keep the robot's short-term velocity extrapolation for the whole
        // four-second forecast. Freezing the robot after one second leaves
        // the rabbit fleeing from a stale point and creates a false loop in
        // the displayed prediction line.
        if(dot(robotVelocity_,robotVelocity_)>0)
            player=solid_.moveAndSlide(player,robotVelocity_*dt,radius_);
        if(mode==Mode::Chase&&chaseState==ChaseState::Pursuing&&follower.route.complete()&&
           withinCapture(player,out.points[i]))shadow.state=RabbitState::Caught;
    }
    return out;
}
int RabbitForecast::update(const Motion& m){
    auto age=m.ticks()-tick_;
    const Vec3 now=m.robotVelocity();
    bool moving=length(now)>.12f,wasMoving=length(velocity_)>.12f;
    bool turned=moving&&wasMoving&&dot(now,velocity_)<.86f*length(now)*length(velocity_);
    if(!valid_||epoch_!=m.forecastEpoch()||state_!=m.bunny.state||age>=RabbitPrediction::refresh||
       moving!=wasMoving||turned||length(now-velocity_)>1.f||
       gap(m.rabbit.position,saved_.points[age])>.08f||
       !m.canJoinPrediction(saved_.points[age+1])){
        saved_=m.predictRabbit();valid_=true;tick_=m.ticks();epoch_=m.forecastEpoch();
        state_=m.bunny.state;velocity_=m.robotVelocity();return 0;
    }
    return static_cast<int>(age);
}
void Motion::tick(float dt,Vec3 input){
    ++ticks_;
    auto ease=[&](float& a,float b,float rate){a+=std::clamp(b-a,-rate*dt,rate*dt);};
    auto rotate=[&](float& a,float b,float rate){a=std::remainder(a+std::clamp(std::remainder(b-a,2*pi),-rate*dt,rate*dt),2*pi);};
    headStart_=std::max(0.f,headStart_-dt);
    const Vec3 old=rabbit.position;
    rabbit.position=advanceRabbit(bunny,old,robot.position,dt);
    rabbitTrail_.record(rabbit.position);
    Vec3 rv=xz(rabbit.position-old);float ds=length(rv);
    if(ds>.00001f)rotate(rabbit.yaw,std::atan2(rv.x,rv.z),6);
    rabbit.gaitPhase=std::fmod(rabbit.gaitPhase+ds*2*pi/1.08f,2*pi);
    ease(rabbit.gaitStrength,std::min(1.f,ds/(dt*1.25f)),7);
    rabbit.hop=.27f*std::sin(rabbit.gaitPhase*.5f)*rabbit.gaitStrength;

    Vec3 p=robot.position,wish{};float maxSpeed=0;
    if(mode==Mode::Manual){wish=xz(input);maxSpeed=2.8f*std::min(1.f,length(wish));}
    if(mode==Mode::Patrol){wish=patrol.steer(dt,p,radius_,world_,solid_,nav_,follower);maxSpeed=1.75f;}
    if(mode==Mode::Chase&&chaseState!=ChaseState::Caught&&headStart_==0){
        wish=follower.steer(dt,p,rabbit.position,radius_,solid_,nav_);
        chaseState=follower.waiting()?ChaseState::WaitingForAccess:ChaseState::Pursuing;
        maxSpeed=4.1f;
    }
    maxSpeed*=speedFactor(Mover::Robot);
    float distance=length(wish);if(distance<.001f)maxSpeed=0;
    ease(robotSpeed_,maxSpeed, maxSpeed<robotSpeed_?9.f:5.5f);
    if(distance>.001f){
        Vec3 aim=wish/distance;
        if(mode!=Mode::Manual){
            rotate(motionYaw_,std::atan2(aim.x,aim.z),4.4f);
            Vec3 nose=point(std::sin(motionYaw_),std::cos(motionYaw_));
            // Rotate at tight corners before advancing. Keep inside the swept corridor.
            if(dot(nose,aim)<.68f)nose={};
            else if(!solid_.canSweep(p,p+nose*.27f,radius_))nose=aim;
            aim=nose;
        }else motionYaw_=std::atan2(aim.x,aim.z);
        Vec3 delta=aim*std::min(robotSpeed_*dt,mode==Mode::Manual?100.f:distance);
        robot.position=solid_.moveAndSlide(p,delta,radius_);if(gap(robot.position,p+delta)>.0005f)++bumps;
    }
    Vec3 v=xz(robot.position-p);ds=length(v);
    robotVelocity_=v/dt;
    if(ds>.00002f)rotate(robot.yaw,std::atan2(v.x,v.z),5.7f);
    robot.gaitPhase=std::fmod(robot.gaitPhase+ds*2*pi/1.24f,2*pi);
    ease(robot.gaitStrength,std::min(1.f,ds/(2.9f*dt)),6);
    if(mode==Mode::Chase&&chaseState==ChaseState::Pursuing&&follower.route.complete()&&
       withinCapture(robot.position,rabbit.position)){chaseState=ChaseState::Caught;bunny.state=RabbitState::Caught;}
    if(farmRun_&&!guideReleased_&&mode==Mode::Patrol&&patrol.visits&&patrol.lastPlace==Place::Farm)setMode(Mode::Chase);
}
}
