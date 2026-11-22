#include "motion.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace fl;

int main(){
    WorldMap world; CollisionWorld solid(world);
    for(auto farmRun:{false,true}) for(auto mode:{Mode::Manual,Mode::Patrol}) for(unsigned seed=1;seed<=256;++seed){
        Motion m(world,solid,seed); m.reset(farmRun); m.setMode(mode);
        const Vec3 start=m.rabbit.position; Vec3 prev=start; float travelled=0;
        for(int i=0;i<120*30;++i){
            m.update(1.f/120,{});
            travelled+=gap(prev,m.rabbit.position); prev=m.rabbit.position;
        }
        const float net=gap(start,m.rabbit.position);
        if(travelled>18.f&&net<2.5f){
            std::cerr<<"ORBIT farm="<<farmRun<<" mode="<<(mode==Mode::Manual?"manual":"patrol")<<" seed="<<seed<<" travel="<<travelled<<" net="<<net<<"\n";
            return 1;
        }
        const auto forecast=m.predictRabbit();
        float forecastTravel=0;
        for(size_t i=1;i<forecast.points.size();++i)forecastTravel+=gap(forecast.points[i-1],forecast.points[i]);
        const float forecastNet=gap(forecast.points.front(),forecast.points.back());
        if(forecastTravel>12.f&&forecastNet<2.f){
            std::cerr<<"FORECAST_ORBIT farm="<<farmRun<<" mode="<<(mode==Mode::Manual?"manual":"patrol")<<" seed="<<seed<<" travel="<<forecastTravel<<" net="<<forecastNet<<"\n";
            return 1;
        }
    }
    std::cout<<"PASS: no stationary orbit across 256 seeds\n";
}
