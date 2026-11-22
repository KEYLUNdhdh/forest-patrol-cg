#include "motion.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace fl;

int main(){
    WorldMap world; CollisionWorld solid(world);
    const unsigned farmSeeds[]={1,17,42,89,145,256,512,971};
    for(unsigned seed:farmSeeds){
        Motion m(world,solid,seed); m.reset(true); m.setMode(Mode::Patrol);
        bool chasing=false; Vec3 start{},prev{}; float travelled=0;
        for(int i=0;i<120*300;++i){
            m.update(1.f/120,{});
            if(!chasing&&m.mode==Mode::Chase){chasing=true;start=m.rabbit.position;prev=start;travelled=0;}
            if(chasing){travelled+=gap(prev,m.rabbit.position);prev=m.rabbit.position;}
            if(chasing&&i%1200==0){
                const auto forecast=m.predictRabbit();
                float forecastTravel=0;
                for(size_t k=1;k<forecast.points.size();++k)forecastTravel+=gap(forecast.points[k-1],forecast.points[k]);
                const float forecastNet=gap(forecast.points.front(),forecast.points.back());
                if(forecastTravel>12.f&&forecastNet<2.f){
                    std::cerr<<"FARM_FORECAST_ORBIT seed="<<seed<<" at="<<i/120.f<<" travel="<<forecastTravel<<" net="<<forecastNet<<"\n";
                    return 1;
                }
            }
        }
        if(chasing&&travelled>25.f&&gap(start,m.rabbit.position)<3.f){
            std::cerr<<"FARM_ORBIT seed="<<seed<<" travel="<<travelled<<" net="<<gap(start,m.rabbit.position)<<"\n";
            return 1;
        }
        if(chasing){
            const auto forecast=m.predictRabbit();
            float forecastTravel=0;
            for(size_t i=1;i<forecast.points.size();++i)forecastTravel+=gap(forecast.points[i-1],forecast.points[i]);
            const float forecastNet=gap(forecast.points.front(),forecast.points.back());
            if(forecastTravel>12.f&&forecastNet<2.f){
                std::cerr<<"FARM_FORECAST_ORBIT seed="<<seed<<" travel="<<forecastTravel<<" net="<<forecastNet<<"\n";
                return 1;
            }
        }
    }
    for(auto farmRun:{false,true}) for(auto mode:{Mode::Manual,Mode::Patrol}) for(unsigned seed=1;seed<=1024;++seed){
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
    std::cout<<"PASS: no stationary orbit across 1024 seeds plus farm cases\n";
}
