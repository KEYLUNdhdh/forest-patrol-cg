#include "forest.hpp"
#include <algorithm>
namespace fl {
GroundShade bakeGround(const WorldMap& world,const Chunks& chunks){
    constexpr int tile=GroundShade::tile,n=GroundShade::side,halo=2,w=tile+2*halo;
    constexpr float pixels=tile/16.f;
    GroundShade out;out.rg.resize(2*n*n);
    struct P{float x,z;};
    auto edge=[](P a,P b,P q){return (b.x-a.x)*(q.z-a.z)-(b.z-a.z)*(q.x-a.x);};
    for(int id=0;id<64;++id){
        int ox=(id%8)*tile,oz=(id/8)*tile;
        float left=ox/pixels-64,top=oz/pixels-64;
        std::vector<unsigned char> shadow(w*w),blur(w*w);
        for(auto& chunk:chunks)for(auto ranges:{&chunk.trees,&chunk.propCasters})for(auto& tree:*ranges){
            float ground=world.instances[tree.id].p.y;
            float height=tree.max.y-ground;
            if(tree.max.x+height*.74f<left-.2f||tree.min.x>left+16.2f||
               tree.max.z+height*.55f<top-.2f||tree.min.z>top+16.2f)continue;
            auto project=[&](Vec3 v)->P{return {halo+(v.x-left+(v.y-ground)*(.54f/.74f))*pixels,
                                                      halo+(v.z-top+(v.y-ground)*(.40f/.74f))*pixels};};
            for(size_t i=tree.first;i<tree.last;i+=3){
                P a=project(chunk.mesh.vertices[i].pos),b=project(chunk.mesh.vertices[i+1].pos),c=project(chunk.mesh.vertices[i+2].pos);
                float area=edge(a,b,c);if(std::abs(area)<.001f)continue;float sign=area>0?1.f:-1.f;
                int x0=std::max(0,int(std::floor(std::min({a.x,b.x,c.x})))),x1=std::min(w-1,int(std::ceil(std::max({a.x,b.x,c.x}))));
                int z0=std::max(0,int(std::floor(std::min({a.z,b.z,c.z})))),z1=std::min(w-1,int(std::ceil(std::max({a.z,b.z,c.z}))));
                for(int z=z0;z<=z1;++z)for(int x=x0;x<=x1;++x){
                    P q{x+.5f,z+.5f};if(sign*edge(a,b,q)>=0&&sign*edge(b,c,q)>=0&&sign*edge(c,a,q)>=0)shadow[z*w+x]=255;}
            }
        }
        for(int z=0;z<w;++z)for(int x=2;x<w-2;++x){auto p=&shadow[z*w+x];blur[z*w+x]=(p[-2]+4*p[-1]+6*p[0]+4*p[1]+p[2]+8)/16;}
        for(int z=0;z<tile;++z)for(int x=0;x<tile;++x){auto p=&blur[(z+halo)*w+x+halo];
            out.rg[2*((oz+z)*n+ox+x)]=(p[-2*w]+4*p[-w]+6*p[0]+4*p[w]+p[2*w]+8)/16;}
    }
    // Paint a union of open curve strokes onto the terrain itself: a shared
    // shoulder at junctions, no crossing strips, clipping or depth bias.
    for(const auto& e:world.roads.edges)for(size_t i=1;i<e.samples.size();++i){
        auto a=e.samples[i-1],b=e.samples[i],v=b-a;float vv=dot(v,v),pad=e.halfWidth+.65f;
        auto px=[=](float x){return std::clamp(int((x+64)*pixels),0,n-1);};
        int xl=px(std::min(a.x,b.x)-pad),xr=px(std::max(a.x,b.x)+pad);
        int zl=px(std::min(a.z,b.z)-pad),zr=px(std::max(a.z,b.z)+pad);
        for(int z=zl;z<=zr;++z)for(int x=xl;x<=xr;++x){auto p=point((x+.5f)/pixels-64,(z+.5f)/pixels-64);
            float d=gap(p,a+v*std::clamp(dot(p-a,v)/vv,0.f,1.f));
            float shoulder=e.halfWidth+.12f*std::sin(p.x*1.33f+.45f*p.z)+.05f*std::cos(p.z*3.9f);
            float t=std::clamp((shoulder+.26f-d)/.39f,0.f,1.f);
            auto& road=out.rg[2*(z*n+x)+1];road=std::max(road,static_cast<unsigned char>(255*t*t*(3-2*t)));
        }
    }
    return out;
}
}
