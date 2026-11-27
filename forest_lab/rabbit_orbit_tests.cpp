#include "motion.hpp"
#include <deque>
#include <iostream>
#include <stdexcept>
using namespace fl;

namespace {
struct OrbitWindow {
    std::deque<Vec3> points;
    float travelled=0;

    bool add(Vec3 p){
        if(!points.empty())travelled+=gap(points.back(),p);
        points.push_back(p);
        if(points.size()>481){
            travelled-=gap(points[0],points[1]);
            points.pop_front();
        }
        return points.size()==481&&travelled>=10.f&&gap(points.front(),points.back())<2.f;
    }
};

bool forecastOrbit(const RabbitPrediction& forecast){
    OrbitWindow window;
    for(const auto p:forecast.points)if(window.add(p))return true;
    return false;
}
}

int main(){
    WorldMap world; CollisionWorld solid(world);
    const unsigned farmSeeds[]={1,17,42,89,145,256,512,971};
    for(unsigned seed:farmSeeds){
        Motion m(world,solid,seed); m.reset(true); m.setMode(Mode::Patrol);
        bool chasing=false; OrbitWindow liveWindow;
        for(int i=0;i<120*300;++i){
            m.update(1.f/120,{});
            if(!chasing&&m.mode==Mode::Chase)chasing=true;
            if(chasing&&liveWindow.add(m.rabbit.position)){
                std::cerr<<"FARM_ORBIT seed="<<seed<<" at="<<i/120.f<<" travel="<<liveWindow.travelled
                         <<" net="<<gap(liveWindow.points.front(),liveWindow.points.back())<<"\n";
                return 1;
            }
            if(chasing&&i%1200==0&&forecastOrbit(m.predictRabbit())){
                std::cerr<<"FARM_FORECAST_ORBIT seed="<<seed<<" at="<<i/120.f<<"\n";
                return 1;
            }
        }
    }
    for(auto farmRun:{false,true}) for(auto mode:{Mode::Manual,Mode::Patrol}) for(unsigned seed=1;seed<=1024;++seed){
        Motion m(world,solid,seed); m.reset(farmRun); m.setMode(mode);
        OrbitWindow liveWindow;
        for(int i=0;i<120*30;++i){
            m.update(1.f/120,{});
            if(liveWindow.add(m.rabbit.position)){
                std::cerr<<"ORBIT farm="<<farmRun<<" mode="<<(mode==Mode::Manual?"manual":"patrol")
                         <<" seed="<<seed<<" travel="<<liveWindow.travelled
                         <<" net="<<gap(liveWindow.points.front(),liveWindow.points.back())<<"\n";
                return 1;
            }
        }
        if(forecastOrbit(m.predictRabbit())){
            std::cerr<<"FORECAST_ORBIT farm="<<farmRun<<" mode="<<(mode==Mode::Manual?"manual":"patrol")
                     <<" seed="<<seed<<"\n";
            return 1;
        }
    }
    std::cout<<"PASS: no tight actual or forecast orbit in sliding 4-second windows across 1024 seeds plus farm cases\n";
}
