#pragma once
#include <algorithm>
#include <cmath>

namespace fl {
// Exact step of a critically damped spring. A toggle changes the destination
// only: both the current colour blend and its velocity survive a reversal.
class Daylight {
    double amount_,velocity_=0;
    bool night_;
public:
    explicit Daylight(bool night=false):amount_(night?1.:0.),night_(night){}
    void toggle(){night_=!night_;}
    bool nightTarget()const{return night_;}
    float blend()const{return static_cast<float>(amount_);}
    void advance(double dt){
        if(dt<=0)return;
        const double dest=night_?1.:0.,omega=3.7,x=amount_-dest,b=velocity_+omega*x,e=std::exp(-omega*dt);
        amount_=std::clamp(dest+(x+b*dt)*e,0.,1.);
        velocity_=(velocity_-omega*b*dt)*e;
        if(std::abs(amount_-dest)<.0001&&std::abs(velocity_)<.0003){amount_=dest;velocity_=0;}
    }
};
}
