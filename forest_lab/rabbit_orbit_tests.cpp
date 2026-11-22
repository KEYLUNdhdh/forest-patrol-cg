#include "motion.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace fl;

int main(){
    WorldMap world; CollisionWorld solid(world);
    for(unsigned seed=1;seed<=256;++seed){
        Motion m(world,solid,seed); m.reset(false); m.setMode(Mode::Manual);
        const Vec3 start=m.rabbit.position; Vec3 prev=start; float travelled=0;
        for(int i=0;i<120*30;++i){
            m.update(1.f/120,{});
            travelled+=gap(prev,m.rabbit.position); prev=m.rabbit.position;
        }
        const float net=gap(start,m.rabbit.position);
        if(travelled>18.f&&net<2.5f){
            std::cerr<<"ORBIT seed="<<seed<<" travel="<<travelled<<" net="<<net<<"\n";
            return 1;
        }
    }
    std::cout<<"PASS: no stationary orbit across 256 seeds\n";
}
