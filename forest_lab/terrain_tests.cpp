#include "forest.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
using namespace fl;
void ck(bool b,const char* msg){if(!b)throw std::runtime_error(msg);}
int main(){try{
    WorldMap w;auto low=buildCountryside(w,1),high=buildCountryside(w,4);
    auto log=std::find_if(w.instances.begin(),w.instances.end(),[](const Instance& o){return o.kind==Prop::FallenLog;});
    ck(log!=w.instances.end(),"no woodland timber clearing");
    std::cout<<"Woodland log: "<<log->p.x<<","<<log->p.z<<"\n";
    int richer=0;
    for(int i=0;i<64;++i){
        auto& a=low[i];auto& b=high[i];
        ck(a.trees.size()==b.trees.size(),"changing depth relocated trees");
        for(size_t j=0;j<a.trees.size();++j){
            auto& t=b.trees[j];
            ck(t.id==a.trees[j].id&&WorldMap::chunk(w.instances[t.id].p)==i,"unstable tree ID");
            ck(t.last<=b.mesh.vertices.size()&&t.first<t.last,"invalid local draw range");
            richer+=t.last-t.first>a.trees[j].last-a.trees[j].first;
        }
        // Test actual rendered triangles against physical height away from integer vertices.
        for(size_t j=0;j<16*16*6;j+=3){
            Vec3 p=(a.mesh.vertices[j].pos+a.mesh.vertices[j+1].pos+a.mesh.vertices[j+2].pos)/3;
            ck(std::abs(p.y-WorldMap::heightAt(p.x,p.z))<.0001f,"visible ground and collision height disagree");
        }
    }
    ck(richer>0,"fractal levels have no effect");
    auto atlas=bakeGround(w,low);
    auto sample=[&](Vec3 p,int channel){return atlas.rg[2*(int((p.z+64)*16)*GroundShade::side+int((p.x+64)*16))+channel];};
    for(auto& e:w.roads.edges)for(Vec3 p:e.samples)ck(sample(p,1)>245,"road material discontinuity");
    ck(sample(point(-3,18),1)==0,"grass painted as road");
    // A shadow cast by a tree on the west side must appear on both sides of x=0.
    Chunks synthetic;WorldMap tree;tree.instances.clear();tree.place(Prop::Pine,point(-.3f,3),.24f,.24f);
    auto& c=synthetic[WorldMap::chunk(tree.instances[0].p)];Vec3 p=tree.instances[0].p+Vec3{0,1,0};
    addBox(c.mesh,p,{2,1,2},{1,1,1});c.trees.push_back({0,c.mesh.vertices.size(),p-Vec3{1,.5f,1},p+Vec3{1,.5f,1},0});
    atlas=bakeGround(tree,synthetic);ck(sample(point(-.09f,3.3f),0)>245&&sample(point(.09f,3.3f),0)>245,"shadow seam at block boundary");
    std::cout<<"PASS: 64 terrain chunks, projection seam, stable trees and open road materials\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
